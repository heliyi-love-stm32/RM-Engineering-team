#include "connect_motion.h"

/**
 * @file connect_motion.c
 * @brief 连接机构（丝杆+齿轮）运动控制实现
 * 
 * @details
 * - 通过 Connect_Step() 周期调用实现状态机
 * - 读取4个电机的编码器反馈数据
 * - 计算多圈位置（依赖连续反馈）
 * - PI控制跟踪目标转速
 * - 检测并保护各类故障（堵转、过速、超程等）
 */

/* 拨杆位置定义 */
#define SW_UP 1U        /* 上档正转展开 */
#define SW_DOWN 2U      /* 下档反转收回 */
#define SW_MIDDLE 3U    /* 中档初始化或停止 */

/* 编码器分辨率：8192个计数对应360度 */
#define ENCODER 8192

/* 四个电机都在线的掩码 */
#define ALL_ONLINE 0x0FU

/* 各类保护和控制参数 */
#define MAX_GAP_MS 20U           /* CAN反馈最大间隔 */
#define STALL_MS 1500U            /* 堵转检测时间 */
#define ARM_MS 100U              /* 初始化稳定时间 */
#define SWITCH_MS 20U            /* 拨杆切换滤波时间 */
#define TRAVEL_TIMEOUT_MS 30000U /* 运动最大超时时间 30秒 */

/**
 * @struct 电机方向配置
 * @brief 机械正向定义（±1），如果是镜像装配需同时反转测量和输出
 */
static const int8_t direction[CONNECT_AXES] = {1, 1, -1, 1};

/**
 * @struct profile_t
 * @brief 电机控制参数配置
 * 
 * @details 两个profile分别对应：
 * - [0] 丝杆（3508）：ratio=P19, 行程见 CONNECT_SCREW_TURNS, 高速配置
 * - [1] 齿轮（2006）：ratio=P36, 行程见 CONNECT_GEAR_DEGREES, 低速高力矩配置
 */
typedef struct {
    float ratio;          /* 减速比 */
    float travel;         /* 完整行程（圈数）*/
    float speed_kp;       /* 转速环P系数 */
    float speed_ki;       /* 转速环I系数 */
    float max_current;    /* 最大电流限制 */
    float max_rpm;        /* 最大转速限制 */
} profile_t;

static const profile_t profile[2] = {
    /* 丝杆参数 */
    {CONNECT_P19, CONNECT_SCREW_TURNS, 5.0f, 20.0f, 3000.0f, 1500.0f},
    /* 齿轮参数 */
    {CONNECT_P36, CONNECT_GEAR_DEGREES / 360.0f, 6.0f, 48.0f, 2500.0f, 1000.0f}
};

/**
 * @struct axis_t
 * @brief 单轴运动控制状态
 */
typedef struct {
    uint32_t last_rx;              /* 上次收到反馈的时间戳 */
    int32_t counts;                /* 累积编码器计数（多圈） */
    uint16_t last_angle;           /* 上次读取的转子角度 */
    uint8_t count;                 /* CAN报文计数 */
    uint8_t valid;                 /* 反馈数据有效标志 */
    float integral;                /* 转速环积分项 */
    int32_t last_motion_counts;    /* 上次开始运动时的编码器计数 */
    uint32_t last_motion_ms;       /* 上次有运动的时间戳 */
} axis_t;

/* 四个电机的状态 */
static axis_t axes[CONNECT_AXES];

/* 全局运动控制状态 */
static uint32_t last_step;        /* 上次 Step 调用的时间戳 */
static uint32_t switch_since;     /* 拨杆切换的时间戳（用于消抖） */
static uint32_t motion_since;     /* 开始运动的时间戳 */
static uint32_t settled_ms;       /* 电机稳定持续时间 */
static uint8_t candidate;         /* 拨杆状态候选值（消抖用） */
static uint8_t homed;             /* 已完成初始化标志 */
static uint8_t holding_rack;      /* 中档保持目标是否已采集 */
static uint8_t rack_neutral_seen; /* 2006 保护停机后已稳定回中 */
static float rack_hold_turns;     /* 两个齿轮输出轴的平均保持位置 */
static float rate;                /* 当前行程速率（0.0-1.0/秒）*/

/* 全局调试数据 */
volatile connect_debug_t Connect_Debug;

/**
 * @brief 计算浮点数的绝对值
 */
static float magnitude(float x) { return x < 0.0f ? -x : x; }

/**
 * @brief 对浮点数进行限幅（±bound之间）
 */
static float limit(float x, float bound)
{
    return x > bound ? bound : (x < -bound ? -bound : x);
}

/**
 * @brief 停止所有电机输出
 * 
 * @details
 * - 清除运动速率
 * - 重置积分项（防止积分饱和）
 * - 记录当前位置作为运动参考点
 * - 设置目标电流为0
 */
static void stop_outputs(void)
{
    rate = 0.0f;
    holding_rack = 0U;
    settled_ms = 0U;
    for (unsigned i = 0; i < CONNECT_AXES; ++i) {
        axes[i].integral = 0.0f;
        axes[i].last_motion_counts = axes[i].counts;
        axes[i].last_motion_ms = last_step;
        Connect_Debug.current[i] = 0;
        Connect_Debug.target_rpm[i] = 0.0f;
    }
}

/**
 * @brief 重置连接机构控制器到初始状态
 * 
 * @details
 * - 清除所有电机的状态、计数、积分项
 * - 重置状态机到 CONNECT_WAIT_MIDDLE（等待初始化）
 * - 停止所有电机输出
 */
void Connect_Reset(void)
{
    for (unsigned i = 0; i < CONNECT_AXES; ++i) axes[i] = (axis_t){0};
    Connect_Debug = (connect_debug_t){.state = CONNECT_WAIT_MIDDLE};
    candidate = homed = rack_neutral_seen = 0U;
    last_step = switch_since = motion_since = 0U;
    stop_outputs();
}

/**
 * @brief 触发故障并停机
 * 
 * @param fault 故障码
 * 
 * @details
 * - 故障只锁存一次（第一个故障最优先）
 * - 防止重连时把当前位置自动当作原点
 * - 立即停止所有电机输出
 */
void Connect_Fail(connect_fault_t fault)
{
    if (Connect_Debug.fault == CONNECT_OK) {
        Connect_Debug.fault_state = Connect_Debug.state;
        Connect_Debug.fault_sw2 = Connect_Debug.sw2;
        for (unsigned i = 0; i < CONNECT_AXES; ++i)
            Connect_Debug.fault_command[i] = Connect_Debug.current[i];
        Connect_Debug.fault = fault;
    }
    Connect_Debug.state = CONNECT_FAULT;
    stop_outputs();
}

/**
 * @brief 单电机故障触发（记录故障电机ID）
 * 
 * @param i      电机索引（0-3）
 * @param reason 故障原因
 */
static void trip(unsigned i, connect_fault_t reason)
{
    Connect_Debug.fault_id = (uint8_t)(i + 1U);  /* 1-based ID */
    Connect_Fail(reason);
}

static void stop_for_rack(unsigned i, connect_fault_t reason)
{
    Connect_Debug.rack_stop_id = (uint8_t)(i + 1U);
    Connect_Debug.rack_stop_sw2 = Connect_Debug.sw2;
    Connect_Debug.rack_stop_reason = reason;
    Connect_Debug.rack_alignment_required = 0U;
    rack_neutral_seen = 0U;
    stop_outputs();
    Connect_Debug.state = CONNECT_RACK_STOPPED;
}

static uint8_t check_motion_limits(const connect_sample_t sample[CONNECT_AXES])
{
    for (unsigned i = 0; i < CONNECT_AXES; ++i) {
        const profile_t *cfg = &profile[i / 2];
        float pos = Connect_Debug.turns[i];
        if (magnitude(sample[i].rpm) > 1.5f * cfg->max_rpm) {
            trip(i, CONNECT_OVERSPEED);
            return 0;
        }
        if (magnitude(pos - Connect_Debug.turns[i ^ 1U]) > (i < 2 ? 0.06f : 0.02f)) {
            trip(i, CONNECT_PAIR_ERROR);
            return 0;
        }
        if (Connect_Debug.first_sw2 != 0U) {
            float lower = Connect_Debug.first_sw2 == SW_DOWN ? -1.0f : 0.0f;
            float margin = i < 2 ? 0.025f : 0.010f;
            if (pos < lower * cfg->travel - margin ||
                pos > (lower + 1.0f) * cfg->travel + margin) {
                trip(i, CONNECT_TRAVEL_LIMIT);
                return 0;
            }
        }
    }
    return 1;
}

static float measured_progress(float lower, float upper)
{
    float progress = 0.0f;
    for (unsigned i = 0; i < CONNECT_AXES; ++i)
        progress += Connect_Debug.turns[i] / profile[i / 2].travel;
    progress /= CONNECT_AXES;
    if (progress < lower) progress = lower;
    if (progress > upper) progress = upper;
    return progress;
}

static uint8_t progress_is_aligned(float progress)
{
    for (unsigned i = 0; i < CONNECT_AXES; ++i) {
        float lag = magnitude(Connect_Debug.turns[i] - progress * profile[i / 2].travel);
        if (lag > (i < 2 ? 0.12f : 0.035f)) return 0U;
    }
    return 1U;
}

/**
 * @brief 检测电机是否堵转
 * 
 * @param i   电机索引
 * @param lag 位置跟踪误差（圈数）
 * @param now 当前时间戳
 * 
 * @return 1 表示堵转，0 表示正常
 * 
 * @details
 * - 单纯检查报文计数不足（反馈可能卡住但报文持续更新）
 * - 需要同时满足：有位置偏差 + 在观察时间内转子移动不足32个编码器计数
 * - 按减速箱输出轴圈数判定偏差，丝杆 0.010 圈，齿轮 0.003 圈
 */
static uint8_t stalled(unsigned i, float lag, uint32_t now)
{
    axis_t *a = &axes[i];
    int32_t delta = a->counts - a->last_motion_counts;
    
    /* 跟踪误差小或转子已经移动足够时重置计时 */
    if (lag < (i < 2 ? 0.010f : 0.003f) || delta >= 32 || delta <= -32) {
        a->last_motion_counts = a->counts;
        a->last_motion_ms = now;
    }
    
    /* 堵转：在指定时间内转子没有实质性运动 */
    return now - a->last_motion_ms >= STALL_MS;
}

/**
 * @brief 读取单个电机的反馈数据并更新位置
 * 
 * @param i   电机索引
 * @param now 当前时间戳
 * @param s   采样数据指针
 * 
 * @return 1 表示反馈有效，0 表示反馈无效
 * 
 * @details
 * - 检测CAN反馈是否超时（MAX_GAP_MS）
 * - 通过报文计数（count）检测新数据
 * - 计算多圈位置（将编码器角度差值累积到 counts）
 * - 处理编码器回绕（±180度翻转）
 */
static uint8_t read_axis(unsigned i, uint32_t now, const connect_sample_t *s)
{
    axis_t *a = &axes[i];
    
    /* 检测反馈超时 */
    if (a->valid && now - a->last_rx >= MAX_GAP_MS) {
        a->valid = 0;
        if (homed) return 0;  /* 初始化完成后超时才算故障 */
    }
    
    /* 检测新的CAN报文（报文计数改变） */
    if (s->count != a->count) {
        a->count = s->count;
        
        /* 验证数据长度和编码器范围 */
        if (s->length != 8U || s->angle >= ENCODER) {
            a->valid = 0;
            return 0;
        }
        
        /* 如果已初始化，计算位置增量（处理编码器回绕） */
        if (a->valid && homed) {
            int32_t delta = (int32_t)s->angle - a->last_angle;
            
            /* 处理±180度回绕 */
            if (delta > ENCODER / 2) delta -= ENCODER;
            if (delta < -ENCODER / 2) delta += ENCODER;
            
            /* 累积多圈计数（方向可能反向） */
            a->counts += direction[i] * delta;
        }
        
        /* 更新当前角度 */
        a->last_angle = s->angle;
        a->valid = 1;
        a->last_rx = now;
    }
    
    /* 计算当前的多圈转数（相对原点） */
    Connect_Debug.turns[i] = (float)a->counts / (ENCODER * profile[i / 2].ratio);
    
    return a->valid;
}

/**
 * @brief 计算归一化的行程规划曲线
 * 
 * @param goal 相对上电起点的目标行程，首次上拨为 [0,1]，首次下拨为 [-1,0]
 * @param dt   时间增量（秒）
 * 
 * @details
 * - 使用梯形加减速曲线（恒定加速度）
 * - 计算制动距离，然后反算期望速度
 * - 换向时从当前轨迹平滑减速再反向
 * - Connect_Debug.progress 累积更新
 */
static void advance(float goal, float dt)
{
    /* 由丝杆转子巡航转速计算公共轨迹的归一化速度。 */
    const float cruise = CONNECT_SCREW_ROTOR_RPM / (60.0f * CONNECT_P19 * CONNECT_SCREW_TURNS);
    
    /* 加速度：从0加到巡航速度需要0.5秒 */
    const float accel = cruise / 0.50f;
    
    float p = Connect_Debug.progress;  /* 当前行程 */
    float distance = goal - p;          /* 距离目标的位移 */
    
    /* 根据剩余距离和加速度计算所需的制动速度 */
    float brake = __builtin_sqrtf(2.0f * accel * magnitude(distance));
    
    /* 期望速度：在制动速度和巡航速度之间选择 */
    float demand = limit(distance < 0.0f ? -brake : brake, cruise);
    
    /* 速度平滑变化（不超过加速度限制） */
    rate += limit(demand - rate, accel * dt);
    
    /* 位置积分 */
    p += rate * dt;
    
    /* 到达目标时停止 */
    if ((distance >= 0.0f && p >= goal) || (distance <= 0.0f && p <= goal)) {
        p = goal;
        rate = 0.0f;
    }
    
    Connect_Debug.progress = p;
}

/* 转速 PI。两根丝杆各有积分，两台 2006 共用滑架的一个积分。 */
static float speed_pi(unsigned i, float rpm_error, float dt)
{
    const profile_t *cfg = &profile[i / 2];
    float integral = limit(axes[i].integral + cfg->speed_ki * dt * rpm_error,
                           cfg->max_current);
    float raw = cfg->speed_kp * rpm_error + integral;
    if (magnitude(raw) <= cfg->max_current || raw * rpm_error < 0.0f)
        axes[i].integral = integral;
    return limit(raw, cfg->max_current);
}

static float reference_rpm(const profile_t *cfg, float turns, float target, float target_rate)
{
    float error = (target - turns) * cfg->ratio;
    return 60.0f * target_rate * cfg->travel * cfg->ratio + 420.0f * error;
}

static void drive_screw(unsigned i, float dt)
{
    const profile_t *cfg = &profile[0];
    float turns = Connect_Debug.turns[i];
    float skew = (Connect_Debug.turns[i ^ 1U] - turns) * cfg->ratio;
    float rpm = limit(reference_rpm(cfg, turns, Connect_Debug.progress * cfg->travel, rate)
                      + 100.0f * skew, cfg->max_rpm);
    float current = speed_pi(i, rpm - direction[i] * Connect_Debug.actual_rpm[i], dt);
    Connect_Debug.target_rpm[i] = rpm;
    Connect_Debug.current[i] = (int16_t)(direction[i] * current);
}

/* 3、4 号齿条共用一个滑架。按机械方向取平均做位置和速度闭环。
 * 齿隙带来的左右位置差只做有限比例修正，不积分，不允许修正使两侧互顶。
 * 每台的堵转、偏差和超程检查仍使用各自的编码器。 */
static void drive_rack(float dt, float target, float target_rate)
{
    const profile_t *cfg = &profile[1];
    float p3 = Connect_Debug.turns[2], p4 = Connect_Debug.turns[3];
    float v3 = direction[2] * Connect_Debug.actual_rpm[2];
    float v4 = direction[3] * Connect_Debug.actual_rpm[3];
    float rpm = limit(reference_rpm(cfg, 0.5f * (p3 + p4), target, target_rate), cfg->max_rpm);
    float common = speed_pi(2, rpm - 0.5f * (v3 + v4), dt);

    /* 单侧卡滞时，平均位置可能仍在目标上。按位置差和速度差单独纠偏，
     * 只分配同向驱动力，允许超前侧降到零，保留各自的电流上限。 */
    float trim = cfg->speed_kp * (420.0f * (p4 - p3) * cfg->ratio +
                                  0.5f * (v4 - v3));
    float bound = magnitude(common);
    float headroom = cfg->max_current - bound;
    if (headroom < bound) bound = headroom;
    trim = limit(trim, bound);
    float u3 = common + trim;
    float u4 = common - trim;
    Connect_Debug.target_rpm[2] = Connect_Debug.target_rpm[3] = rpm;
    Connect_Debug.current[2] = (int16_t)(direction[2] * u3);
    Connect_Debug.current[3] = (int16_t)(direction[3] * u4);
}

void Connect_Step(uint32_t now, uint8_t sw2, uint8_t bus_ok,
                  const connect_sample_t sample[CONNECT_AXES])
{
    uint32_t elapsed = now - last_step;
    last_step = now;
    Connect_Debug.sw2 = sw2;
    if (Connect_Debug.fault != CONNECT_OK) return;

    uint8_t mask = 0, stationary = 1;
    for (unsigned i = 0; i < CONNECT_AXES; ++i) {
        Connect_Debug.actual_rpm[i] = sample[i].rpm;
        Connect_Debug.feedback_current[i] = sample[i].feedback_current;
        if (read_axis(i, now, &sample[i])) mask |= (uint8_t)(1U << i);
        if (magnitude(sample[i].rpm) > 5.0f) stationary = 0;
    }
    Connect_Debug.online_mask = mask;
    uint8_t linked = sw2 == SW_UP || sw2 == SW_MIDDLE || sw2 == SW_DOWN;
    if (!homed) {
        /* 只在四轴在线、静止、拨杆稳定居中时采集一次公共起点。 */
        if (mask != ALL_ONLINE || !bus_ok || !stationary || sw2 != SW_MIDDLE) {
            candidate = 0U;
            return;
        }
        if (candidate != SW_MIDDLE) {
            candidate = SW_MIDDLE;
            switch_since = now;
        }
        if (now - switch_since >= ARM_MS) {
            homed = 1U;
            Connect_Debug.state = CONNECT_STOPPED;
        }
        return;
    }

    if (!linked) { Connect_Fail(CONNECT_RC_LOST); return; }
    if (!bus_ok) { Connect_Fail(CONNECT_BUS_FAULT); return; }
    if (mask != ALL_ONLINE || elapsed >= MAX_GAP_MS) {
        for (unsigned i = 0; i < CONNECT_AXES; ++i) {
            if (!(mask & (1U << i))) {
                Connect_Debug.fault_id = (uint8_t)(i + 1U);
                break;
            }
        }
        Connect_Fail(CONNECT_FEEDBACK_LOST);
        return;
    }
    if (candidate != sw2) {
        candidate = sw2;
        switch_since = now;
    }
    if (!check_motion_limits(sample)) return;

    if (Connect_Debug.state == CONNECT_RACK_STOPPED) {
        if (sw2 == SW_MIDDLE && now - switch_since >= SWITCH_MS)
            rack_neutral_seen = 1U;
        if (!rack_neutral_seen || sw2 == SW_MIDDLE || now - switch_since < SWITCH_MS) {
            stop_outputs();
            return;
        }
        uint8_t first_sw2 = Connect_Debug.first_sw2 ? Connect_Debug.first_sw2 : sw2;
        float lower = first_sw2 == SW_DOWN ? -1.0f : 0.0f;
        if (!progress_is_aligned(measured_progress(lower, lower + 1.0f))) {
            Connect_Debug.rack_alignment_required = 1U;
            rack_neutral_seen = 0U;
            stop_outputs();
            return;
        }
        Connect_Debug.rack_alignment_required = 0U;
        Connect_Debug.state = CONNECT_STOPPED;
        rack_neutral_seen = 0U;
    }

    if (sw2 == SW_MIDDLE) {
        if (!holding_rack) {
            stop_outputs();
            rack_hold_turns = 0.5f * (Connect_Debug.turns[2] + Connect_Debug.turns[3]);
            holding_rack = 1U;
        }
        Connect_Debug.state = CONNECT_STOPPED;
        for (unsigned i = 2; i < CONNECT_AXES; ++i) {
            float pos = Connect_Debug.turns[i];
            float lag = magnitude(pos - rack_hold_turns);
            if (stalled(i, lag, now)) {
                stop_for_rack(i, CONNECT_STALL);
                return;
            }
            if (lag > 0.035f) {
                stop_for_rack(i, CONNECT_TRACKING_ERROR);
                return;
            }
        }
        drive_rack(0.001f * (float)elapsed, rack_hold_turns, 0.0f);
        return;
    }

    /* 换档消抖期间撤流，不继续执行之前的方向。 */
    if (now - switch_since < SWITCH_MS) {
        stop_outputs();
        Connect_Debug.state = CONNECT_STOPPED;
        return;
    }

    /* 首次有效方向决定上电起点是哪一端。中档、换向都不重置这个范围。 */
    if (Connect_Debug.first_sw2 == 0U)
        Connect_Debug.first_sw2 = sw2;
    const float lower = Connect_Debug.first_sw2 == SW_DOWN ? -1.0f : 0.0f;
    const float upper = lower + 1.0f;
    const float goal = sw2 == SW_UP ? upper : lower;
    connect_state_t state = Connect_Debug.state;
    if (state == CONNECT_STOPPED) {
        /* 撤流后机构可能滑行。按实测进度重新起步，保留上电时的原点。 */
        Connect_Debug.progress = measured_progress(lower, upper);
        motion_since = now;
        state = sw2 == SW_UP ? CONNECT_EXTENDING : CONNECT_RETURNING;
        Connect_Debug.state = state;
    }

    float dt = 0.001f * (float)elapsed;
    advance(goal, dt);
    uint8_t settled = stationary && Connect_Debug.progress == goal;
    for (unsigned i = 0; i < CONNECT_AXES; ++i) {
        const profile_t *cfg = &profile[i / 2];
        float pos = Connect_Debug.turns[i];
        float lag = magnitude(pos - Connect_Debug.progress * cfg->travel);
        if (stalled(i, lag, now)) {
            if (i >= 2) stop_for_rack(i, CONNECT_STALL);
            else trip(i, CONNECT_STALL);
            return;
        }
        if (lag > (i < 2 ? 0.12f : 0.035f)) {
            if (i >= 2) stop_for_rack(i, CONNECT_TRACKING_ERROR);
            else trip(i, CONNECT_TRACKING_ERROR);
            return;
        }
        if (magnitude(pos - goal * cfg->travel) > 0.0025f) settled = 0;
    }
    /* 四轴全部通过保护检查后再更新指令，防止故障快照混入本周期的部分指令。 */
    drive_screw(0, dt);
    drive_screw(1, dt);
    drive_rack(dt, Connect_Debug.progress * profile[1].travel, rate);
    if (state == CONNECT_EXTENDING || state == CONNECT_RETURNING) {
        settled_ms = settled ? settled_ms + elapsed : 0U;
        if (settled_ms >= 100U)
            Connect_Debug.state = sw2 == SW_UP ? CONNECT_EXTENDED : CONNECT_HOME;
        else if (now - motion_since >= TRAVEL_TIMEOUT_MS)
            Connect_Fail(CONNECT_TIMEOUT);
    }
}
