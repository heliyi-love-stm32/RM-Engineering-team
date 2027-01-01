#ifndef CONNECT_MOTION_H
#define CONNECT_MOTION_H

#include <stdint.h>

/**
 * @file connect_motion.h
 * @brief 连接机构（丝杆+齿轮）运动控制头文件
 * 
 * @details
 * 控制4个大疆电机：
 * - CAN2上的两个C620电调控制两个3508电机（丝杆，ID: 1,2）
 * - CAN2上的两个C610电调控制两个2006电机（齿轮，ID: 3,4）
 * 
 * 通过遥控器拨杆（sw2）控制整个连接机构的运动：
 * 首次有效拨动方向需有完整可用行程。上电位置为一个端点，两端间距固定。
 * - sw2=1（上）：正转至展开端
 * - sw2=3（中）：上电静止时采原点；运行中丝杆撤流，齿轮保持当前位置
 * - sw2=2（下）：反转至收回端，允许首次下拨
 * - 2006 堵转或跟踪误差时四轴撤流，消除障碍并对齐后须回中再拨动
 * - 失联、超程、配对误差等故障仍锁存；停机撤流不能代替机械制动
 */

/* 电机数量（丝杆×2 + 齿轮×2） */
#define CONNECT_AXES 4

/* 运动参数 */
#define CONNECT_SCREW_TURNS 9.0f           /* 丝杆旋转圈数 */
#define CONNECT_GEAR_DEGREES 280.0f        /* 齿轮旋转度数 */
#define CONNECT_P19 (3591.0f / 187.0f)     /* 丝杆减速比 */
#define CONNECT_P36 36.0f                  /* 齿轮减速比 */
#define CONNECT_SCREW_ROTOR_RPM 1000.0f     /* 丝杆转子巡航转速 */
#define CONNECT_PERIOD_MS 2U               /* 控制周期 2ms */

/**
 * @enum connect_state_t
 * @brief 连接机构状态机
 */
typedef enum {
    CONNECT_WAIT_MIDDLE,  /* 等待初始化：拨杆必须在中间且所有电机在线 */
    CONNECT_HOME,         /* 已到收回端 */
    CONNECT_EXTENDING,    /* 展开中：丝杆和齿轮向展开目标运动 */
    CONNECT_EXTENDED,     /* 完全展开：展开运动完成 */
    CONNECT_RETURNING,    /* 反转至收回端 */
    CONNECT_STOPPED,      /* 中档齿轮保持位置，方向消抖期间撤流 */
    CONNECT_FAULT,        /* 故障：发生保护触发 */
    CONNECT_RACK_STOPPED  /* 2006 保护停机，需位置对齐并回中后重新拨动 */
} connect_state_t;

/**
 * @enum connect_fault_t
 * @brief 连接机构保护故障码
 */
typedef enum {
    CONNECT_OK,            /* 正常 */
    CONNECT_RC_LOST,       /* 遥控信号丢失 */
    CONNECT_BUS_FAULT,     /* CAN总线故障 */
    CONNECT_FEEDBACK_LOST, /* 电机反馈丢失 */
    CONNECT_OVERSPEED,     /* 电机过速 */
    CONNECT_TRACKING_ERROR,/* 跟踪误差过大 */
    CONNECT_PAIR_ERROR,    /* 配对电机位置差异过大 */
    CONNECT_TX_FAILED,     /* CAN发送失败 */
    CONNECT_TIMEOUT,       /* 运动超时 */
    CONNECT_STALL,         /* 电机堵转 */
    CONNECT_TRAVEL_LIMIT   /* 行程超限 */
} connect_fault_t;

/**
 * @struct connect_sample_t
 * @brief 单个电机的一次采样数据
 */
typedef struct {
    uint16_t angle;    /* 转子角度 0..8191（对应0-360°） */
    int16_t rpm;       /* 电机转速（转/分） */
    uint8_t count;     /* 报文计数（用于检测反馈丢失） */
    uint8_t length;    /* 数据长度 */
    int16_t feedback_current; /* 电调反馈原始值 */
} connect_sample_t;

/**
 * @struct connect_debug_t
 * @brief 调试和监测数据结构
 */
typedef struct {
    connect_state_t state;              /* 当前状态 */
    connect_fault_t fault;              /* 故障码 */
    uint8_t sw2;                        /* 遥控拨杆位置 */
    uint8_t online_mask;                /* 电机在线状态掩码 */
    uint8_t fault_id;                   /* 触发故障的电机ID（1-4） */
    int16_t actual_rpm[CONNECT_AXES];   /* 各电机实际转速 */
    uint32_t tx_status;                 /* CAN发送状态 */
    float progress;                     /* 相对上电起点，先上 [0,1] 或先下 [-1,0] */
    float turns[CONNECT_AXES];          /* 各减速箱输出轴相对原点的转圈数 */
    float target_rpm[CONNECT_AXES];     /* 各电机目标转速 */
    int16_t current[CONNECT_AXES];      /* 各电机目标电流 */
    /* 故障时保留触发前的状态和上一周期指令，current[] 仍立即清零。 */
    connect_state_t fault_state;
    uint8_t fault_sw2;
    int16_t fault_command[CONNECT_AXES];
    int16_t feedback_current[CONNECT_AXES]; /* 最近采样，故障时冻结，原始值 */
    uint8_t first_sw2; /* 0 待选，1 先上，2 先下；仅复位时清除 */
    connect_fault_t rack_stop_reason; /* 最近一次可恢复停机原因 */
    uint8_t rack_stop_id;  /* 最近一次可恢复停机的电机 ID，复位时清除 */
    uint8_t rack_stop_sw2; /* 最近一次可恢复停机时的拨杆位置 */
    uint8_t rack_alignment_required; /* 上次尝试恢复时四轴位置尚未对齐 */
} connect_debug_t;

/* 全局调试数据，可通过 Watch 或调试器监测 */
extern volatile connect_debug_t Connect_Debug;

/**
 * @brief 重置连接机构控制器
 * 
 * @details 清除所有运动状态、故障码和位置记录，回到初始化状态
 */
void Connect_Reset(void);

/**
 * @brief 触发故障并停机
 * 
 * @param fault 故障码
 * @details 记录故障原因，立即停止所有电机，进入故障状态
 */
void Connect_Fail(connect_fault_t fault);

/**
 * @brief 连接机构控制主函数，每个控制周期调用一次
 * 
 * @param now       当前时间戳（毫秒）
 * @param sw2       遥控拨杆位置 1-上, 2-下, 3-中
 * @param bus_ok    CAN总线状态
 * @param sample    4个电机的采样数据
 * 
 * @details
 * - 处理状态转移和运动规划
 * - 计算各电机的目标电流值（存储在 Connect_Debug.current[] 中）
 * - 检测并触发各种保护（过速、堵转、超程等）
 */
void Connect_Step(uint32_t now, uint8_t sw2, uint8_t bus_ok,
                  const connect_sample_t sample[CONNECT_AXES]);

#endif

