/** 左右腿共用俯仰外环，独立位置 PD、速度 PI 和力矩前馈。 */
#include "chassis_rising.h"
#include "motor_DM.h"
#include "LPF.h"
#include "tool.h"
#include "task.h"
#include <math.h>

static DM_motor_t leg[2];
static Rising_Feedback_s feedback[2];
static pid_type_def pos_pid[2], spd_pid[2], pitch_pid;
static LowPassFilter rate_filter, torque_filter[2];
static float pitch_target;

static void ResetPitch(void)
{
    PID_Init(&pitch_pid, Rising_DM_PID_kp, Rising_DM_PID_ki, Rising_DM_PID_kd,
             Rising_DM_PID_Maxout, Rising_DM_PID_Maxiout);
    initializeFilter(&rate_filter, Rising_DM_Imu_PitchRate_LPF_Alpha);
    pitch_target = Rising_DM_ZeroPoint;
}

static void LoadRegularPid(void)
{
    PID_Init(&pos_pid[0],
             Rising_DM_Pos_PID_kp_Left,
             Rising_DM_Pos_PID_ki_Left,
             Rising_DM_Pos_PID_kd_Left,
             Rising_DM_Pos_PID_Maxout_Left,
             Rising_DM_Pos_PID_Maxiout_Left);
    PID_Init(&pos_pid[1],
             Rising_DM_Pos_PID_kp_Right,
             Rising_DM_Pos_PID_ki_Right,
             Rising_DM_Pos_PID_kd_Right,
             Rising_DM_Pos_PID_Maxout_Right,
             Rising_DM_Pos_PID_Maxiout_Right);
    PID_Init(&spd_pid[0],
             Rising_DM_Spd_PID_kp_Left,
             Rising_DM_Spd_PID_ki_Left,
             Rising_DM_Spd_PID_kd_Left,
             Rising_DM_Spd_PID_Maxout_Left,
             Rising_DM_Spd_PID_Maxiout_Left);
    PID_Init(&spd_pid[1],
             Rising_DM_Spd_PID_kp_Right,
             Rising_DM_Spd_PID_ki_Right,
             Rising_DM_Spd_PID_kd_Right,
             Rising_DM_Spd_PID_Maxout_Right,
             Rising_DM_Spd_PID_Maxiout_Right);
}

static void LoadExtensionPid(void)
{
    PID_Init(&pos_pid[0],
             Rising_DM_DbusDown_Pos_PID_kp_Left,
             Rising_DM_DbusDown_Pos_PID_ki_Left,
             Rising_DM_DbusDown_Pos_PID_kd_Left,
             Rising_DM_DbusDown_Pos_PID_Maxout_Left,
             Rising_DM_DbusDown_Pos_PID_Maxiout_Left);
    PID_Init(&pos_pid[1],
             Rising_DM_DbusDown_Pos_PID_kp_Right,
             Rising_DM_DbusDown_Pos_PID_ki_Right,
             Rising_DM_DbusDown_Pos_PID_kd_Right,
             Rising_DM_DbusDown_Pos_PID_Maxout_Right,
             Rising_DM_DbusDown_Pos_PID_Maxiout_Right);
    PID_Init(&spd_pid[0],
             Rising_DM_DbusDown_Spd_PID_kp_Left,
             Rising_DM_DbusDown_Spd_PID_ki_Left,
             Rising_DM_DbusDown_Spd_PID_kd_Left,
             Rising_DM_DbusDown_Spd_PID_Maxout_Left,
             Rising_DM_DbusDown_Spd_PID_Maxiout_Left);
    PID_Init(&spd_pid[1],
             Rising_DM_DbusDown_Spd_PID_kp_Right,
             Rising_DM_DbusDown_Spd_PID_ki_Right,
             Rising_DM_DbusDown_Spd_PID_kd_Right,
             Rising_DM_DbusDown_Spd_PID_Maxout_Right,
             Rising_DM_DbusDown_Spd_PID_Maxiout_Right);
}

static void ResetControl(bool extend)
{
    ResetPitch();
    if (extend) {
        LoadExtensionPid();
    } else {
        LoadRegularPid();
    }
    for (unsigned i = 0; i < 2; ++i) {
        initializeFilter(&torque_filter[i], Rising_DM_Tor_LPF_Alpha);
    }
}

void LegInit(void)
{
    ResetControl(false);
    for (unsigned i = 0; i < 2; ++i) {
        leg[i].can_cfg.port = CAN3_PORT;
        leg[i].can_cfg.id = i == 0 ? DM_l0010l_CAN_ID_Left : DM_l0010l_CAN_ID_Right;
        leg[i].motor_msg.can_msg.id = i == 0 ? DM_l0010l_Master_ID_Left : DM_l0010l_Master_ID_Right;
        leg[i].tmp.PMAX = RISING_LEG_PMAX;
        leg[i].tmp.VMAX = RISING_LEG_VMAX;
        leg[i].tmp.TMAX = RISING_LEG_TMAX;
        Motor_DM_Init(&leg[i]);
    }
}

// 仅用于采样时定位疑似接触区间。阈值为未标定的反馈值，不代表足端力。
static void ObserveLegContact(unsigned i, uint32_t now, bool fresh, bool new_frame)
{
    static uint32_t since[2];
    static bool pending[2];
    const DM_motor_t *motor = &leg[i];
    if (fresh) {
        rising_debug.leg_feedback_torque[i] = motor->motor_msg.torque_current;
        rising_debug.leg_speed[i] = motor->motor_msg.motor_speed;
    }
    rising_debug.leg_feedback_valid[i] = fresh;
    Leg_Contact_Debug_e *state = &rising_debug.leg_contact[i];
    if (!fresh || motor->error_code != MOTOR_DM_ENABLE) {
        *state = LEG_CONTACT_UNKNOWN;
        pending[i] = false;
        return;
    }
    if (!new_frame) {
        return;
    }
    if (*state == LEG_CONTACT_UNKNOWN) {
        *state = LEG_CONTACT_OBSERVING;
    }

    // 进入和退出分开去抖，重复读取同一帧不能触发状态切换。
    const float load = fabsf(motor->motor_msg.torque_current);
    const float speed = fabsf(motor->motor_msg.motor_speed);
    const bool loaded = *state == LEG_CONTACT_SUSPECTED;
    const bool change = loaded ? (load <= 14.0f || speed >= 0.20f)
                               : (load >= 20.0f && speed <= 0.10f);
    if (!change) {
        pending[i] = false;
    } else if (!pending[i]) {
        pending[i] = true;
        since[i] = now;
    } else if (now - since[i] >= (loaded ? 20U : 40U)) {
        *state = loaded ? LEG_CONTACT_OBSERVING : LEG_CONTACT_SUSPECTED;
        pending[i] = false;
    }
}

bool LegRefresh(uint32_t now, bool allow_enable)
{
    static uint32_t last_enable[2];
    static bool requested[2];
    bool ready = true;
    for (unsigned i = 0; i < 2; ++i) {
        DM_motor_t *motor = &leg[i];
        taskENTER_CRITICAL();
        const uint8_t previous_count = feedback[i].count;
        bool fresh = RisingFeedbackValid(&feedback[i], &motor->motor_msg.can_msg, now);
        if (fresh) {
            Motor_DM_Refresh(motor);
            rising_debug.leg_angle[i] = motor->motor_msg.motor_angle;
        }
        // 只请求使能，不自动清除故障或保存零点。
        if (allow_enable && (!fresh || motor->error_code == Motor_DM_DISABLE) &&
            (!requested[i] || now - last_enable[i] >= RISING_ENABLE_RETRY_MS)) {
            Motor_DM_Enable(motor);
            last_enable[i] = now;
            requested[i] = true;
        }
        taskEXIT_CRITICAL();
        ObserveLegContact(i, now, fresh, feedback[i].count != previous_count);
        ready &= fresh && motor->error_code == MOTOR_DM_ENABLE;
    }
    return ready;
}

static float Slew(float current, float target, float rise, float fall)
{
    return current + limit(target - current, -fall * RISING_SLEW_STEP_S, rise * RISING_SLEW_STEP_S);
}

static float PitchTarget(const IMU_data_t *sample)
{
    float rate = sample->PitchSpeed * RISING_IMU_PITCH_SIGN * Rising_DM_Imu_PitchRate_Feedback_Gain;
    rate = filterValue(&rate_filter, limit(rate, -Rising_DM_Imu_PitchRate_Max, Rising_DM_Imu_PitchRate_Max));
    float error = -sample->Pitch * RISING_IMU_PITCH_SIGN;
    error -= limit(error, -Rising_DM_Imu_Pitch_Deadzone, Rising_DM_Imu_Pitch_Deadzone);

    // 微分项使用滤波后的实测角速度。
    pid_type_def *p = &pitch_pid;
    p->Pout = p->Kp * error;
    p->Iout = limit(p->Iout + p->Ki * error, -p->max_iout, p->max_iout);
    p->Dout = -p->Kd * rate;
    p->out = limit(p->Pout + p->Iout + p->Dout, -p->max_out, p->max_out);
    float base = limit(Rising_DM_ZeroPoint + p->out, Rising_DM_ZeroPoint, Max_Rising_DM_angle);
    float span = Max_Rising_DM_angle - Rising_DM_ZeroPoint;
    float start = Rising_DM_ZeroPoint + span * Rising_DM_ImuTarget_Blend_Start_Ratio;
    float end = Rising_DM_ZeroPoint + span * Rising_DM_ImuTarget_Blend_End_Ratio;
    float blend = limit((base - start) / (end - start), 0.0f, 1.0f);
    float target = limit(base + Rising_DM_ImuTarget_Fallback * blend, Rising_DM_ZeroPoint, Max_Rising_DM_angle);
    pitch_target = Slew(pitch_target, target, Rising_DM_Imu_Target_Angle_RiseRate_Max,
                        Rising_DM_Imu_Target_Angle_FallRate_Max);
    return pitch_target;
}

static float Feedforward(unsigned i, bool manual, float target)
{
    if (!manual) {
        return i == 0 ? Rising_DM_Normal_Tor_Feedforward_Left : Rising_DM_Normal_Tor_Feedforward_Right;
    }
    float low = i == 0 ? Rising_DM_Rising_Tor_Feedforward_Min_Left : Rising_DM_Rising_Tor_Feedforward_Min_Right;
    float high = i == 0 ? Rising_DM_Rising_Tor_Feedforward_Max_Left : Rising_DM_Rising_Tor_Feedforward_Max_Right;
    float ratio = (fabsf(target) - Rising_DM_ZeroPoint) / (Max_Rising_DM_angle - Rising_DM_ZeroPoint);
    return low + (high - low) * limit(ratio, 0.0f, 1.0f);
}

static float LegTorque(unsigned i, bool manual, float target)
{
    float speed = leg[i].motor_msg.motor_speed;
    float error = remainderf(target - leg[i].motor_msg.motor_angle, 2.0f * (float)Pi);
    pid_type_def *pos = &pos_pid[i];
    pos->out = limit(pos->Kp * error - pos->Kd * speed, -pos->max_out, pos->max_out);
    float torque = PID_Calc_Pos(&spd_pid[i], speed, pos->out) + Feedforward(i, manual, target);
    float max_torque = leg[i].tmp.TMAX;
    return filterValue(&torque_filter[i], limit(torque, -max_torque, max_torque));
}

// 与 26 工程一致，按各腿实测角度分别判断是否对固定目标限速。
static float FixedTarget(unsigned i, bool extend, bool leaving_extension)
{
    float angle = extend ? Rising_DM_Dbus_Down_Target_Angle : Rising_DM_Normal_Target_Angle;
    float target = i == 0 ? angle : -angle;
    float threshold = Rising_DM_ModeSwitch_Slow_Angle_Threshold;
    float rise = Rising_DM_ModeSwitch_Target_Angle_RiseRate_Max;
    float fall = Rising_DM_ModeSwitch_Target_Angle_FallRate_Max;
    if (extend) {
        rise = Rising_DM_DbusDown_ModeSwitch_Target_Angle_RiseRate_Max;
        fall = Rising_DM_DbusDown_ModeSwitch_Target_Angle_FallRate_Max;
    } else if (leaving_extension) {
        threshold = Rising_DM_DbusDown_Exit_ModeSwitch_Slow_Angle_Threshold;
        rise = Rising_DM_DbusDown_Exit_ModeSwitch_Target_Angle_RiseRate_Max;
        fall = Rising_DM_DbusDown_Exit_ModeSwitch_Target_Angle_FallRate_Max;
    }
    if (fabsf(rising_debug.leg_angle[i]) <= threshold) {
        return target;
    }
    return Slew(rising_debug.leg_target[i], target, rise, fall);
}

void LegUpdate(Rising_Mode_e mode, const IMU_data_t *sample)
{
    static Rising_Mode_e last = RISING_STOP;
    static bool skip;
    bool manual = mode == RISING_MANUAL;
    static bool leaving_extension;
    bool extend = mode == RISING_EXTEND;
    bool active = manual || extend || mode == RISING_NORMAL;

    // 26 工程两次发送各等待 1 tick，另有 2 tick 主循环延时。
    // 此处隔周期计算，模式变化和停机立即处理，不阻塞四轮任务。
    if (active && mode == last && skip) {
        skip = false;
        return;
    }
    skip = active;
    if (mode != last) {
        // 退出限速贯穿本次普通挡，避免只在第一个周期生效。
        leaving_extension = last == RISING_EXTEND && mode == RISING_NORMAL;
        if (!active || extend || last == RISING_EXTEND) {
            ResetControl(extend);
        } else if (manual) {
            ResetPitch();
        }
        if (last == RISING_STOP || last == RISING_FAULT) {
            for (unsigned i = 0; i < 2; ++i) {
                rising_debug.leg_target[i] = rising_debug.leg_angle[i];
            }
        }
        last = mode;
    }

    float angle = manual ? PitchTarget(sample) : 0.0f;
    for (unsigned i = 0; i < 2; ++i) {
        float target = manual ? (i == 0 ? angle : -angle) : FixedTarget(i, extend, leaving_extension);
        rising_debug.leg_target[i] = active ? target : rising_debug.leg_angle[i];
        rising_debug.leg_torque[i] = active ? LegTorque(i, manual, target) : 0.0f;
        taskENTER_CRITICAL();
        MIT_CtrlMotorDM(&leg[i], 0, 0, 0, 0, rising_debug.leg_torque[i]);
        taskEXIT_CRITICAL();
    }
}
