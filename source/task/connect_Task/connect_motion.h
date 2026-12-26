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
 * - sw2=1（上）：到位后切换目标；首次展开，再次上拨返回
 * - sw2=3（中）：初始化等待；运行时不改变目标
 * - sw2=2（下）：不改变目标
 * - 运动过程中上拨无效，需到位后重新上拨
 */

/* 电机数量（丝杆×2 + 齿轮×2） */
#define CONNECT_AXES 4

/* 运动参数 */
#define CONNECT_SCREW_TURNS 8.0f           /* 丝杆旋转圈数 */
#define CONNECT_GEAR_DEGREES 180.0f        /* 齿轮旋转度数 */
#define CONNECT_P19 (3591.0f / 187.0f)     /* 丝杆减速比 */
#define CONNECT_P36 36.0f                  /* 齿轮减速比 */
#define CONNECT_SCREW_ROTOR_RPM 400.0f     /* 丝杆转子巡航转速 */
#define CONNECT_PERIOD_MS 2U               /* 控制周期 2ms */

/**
 * @enum connect_state_t
 * @brief 连接机构状态机
 */
typedef enum {
    CONNECT_WAIT_MIDDLE,  /* 等待初始化：拨杆必须在中间且所有电机在线 */
    CONNECT_HOME,         /* 原点位置：已初始化，拨杆在中间 */
    CONNECT_EXTENDING,    /* 展开中：丝杆和齿轮向展开目标运动 */
    CONNECT_EXTENDED,     /* 完全展开：展开运动完成 */
    CONNECT_RETURNING,    /* 收缩中：正在返回原点 */
    CONNECT_STOPPED,      /* 停止状态（当前拨杆逻辑不进入此状态） */
    CONNECT_FAULT         /* 故障：发生保护触发 */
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
    float progress;                     /* 公共行程进度 0.0（原点）~ 1.0（完全展开） */
    float turns[CONNECT_AXES];          /* 各减速箱输出轴相对原点的转圈数 */
    float target_rpm[CONNECT_AXES];     /* 各电机目标转速 */
    int16_t current[CONNECT_AXES];      /* 各电机目标电流 */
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

