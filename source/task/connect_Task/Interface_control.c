/**
 * @file Interface_control.c
 * @brief 连接机构（丝杆+齿轮）接口控制
 * 
 * @details
 * - 周期读取4个大疆电机的CAN反馈数据
 * - 调用 Connect_Step() 进行运动控制计算
 * - 周期发送电流指令到4个电调
 * - 处理故障检测和保护停机
 * - 上档正转展开，下档反转收回，中档丝杆撤流、齿轮保持，首次方向确定行程范围
 */

#include "connect_motion.h"
#include "motor_DJI.h"
#include "DBusSys.h"
#include "can_api.h"
#include "cmsis_os2.h"

/* CAN2上的四个大疆电机结构体（2个C620电调+2个C610电调） */
DJI_motor_t DJI_Motors_CAN2;

/**
 * @brief 初始化四个大疆电机的CAN参数
 * 
 * @details
 * - 配置CAN2为通信口
 * - 设置发送ID为0x200
 * - 设置4个电机的反馈ID为0x201~0x204
 * - 调用库函数初始化电机
 */
static void init_motors(void)
{
    DJI_Motors_CAN2.can_cfg.port = CAN2_PORT;
    DJI_Motors_CAN2.can_cfg.id = 0x200;         /* 发送ID */
    
    for (unsigned i = 0; i < CONNECT_AXES; ++i)
        DJI_Motors_CAN2.motor_msg[i].can_msg.id = 0x201U + i;  /* 反馈ID: 0x201~0x204 */
    
    Motor_DJI_Init(&DJI_Motors_CAN2);
}

/**
 * @brief 读取四个大疆电机的反馈数据
 * 
 * @param samples 输出：4个电机的采样数据
 * 
 * @details
 * - 对每个电机进行原子读取（屏蔽中断防止跨帧拼接）
 * - 解析CAN数据帧：角度、转速、电流、温度
 * - 填充 connect_sample_t 结构体
 */
static void read_feedback(connect_sample_t samples[CONNECT_AXES])
{
    for (unsigned i = 0; i < CONNECT_AXES; ++i) {
        can_motor_t *motor = &DJI_Motors_CAN2.motor_msg[i];
        
        /* 中断可随时更新反馈。只在复制这一帧时屏蔽中断，避免跨帧拼接 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        can_msg_t frame = motor->can_msg;
        __set_PRIMASK(primask);

        /* CAN数据帧格式解析 */
        uint8_t *d = frame.data;
        samples[i].count = frame.cnt;                           /* 报文计数 */
        samples[i].length = frame.len;                          /* 数据长度 */
        samples[i].angle = ((uint16_t)d[0] << 8) | d[1];       /* 转子角度 0~8191 */
        samples[i].rpm = (int16_t)(((uint16_t)d[2] << 8) | d[3]); /* 转速 rpm */
        
        /* 同时更新电机结构体中的反馈数据（供其他模块使用） */
        motor->motor_angle = samples[i].angle;
        motor->motor_speed = samples[i].rpm;
        motor->torque_current = (int16_t)(((uint16_t)d[4] << 8) | d[5]);  /* 力矩电流 */
        samples[i].feedback_current = motor->torque_current;
        motor->temp = (int8_t)d[6];                              /* 温度 */
    }
}

/**
 * @brief 向四个电调发送目标电流
 * 
 * @return CAN发送状态
 * 
 * @details
 * - 两种大疆电调（C620和C610）共用一帧CAN报文
 * - 每个控制周期同时更新四个通道的电流指令
 * - 电流值来自 Connect_Debug.current[]
 */
static can_status_t write_currents(void)
{
    return set_motor_parameter(&DJI_Motors_CAN2, 
                               Connect_Debug.current[0],  /* 3508_1 */
                               Connect_Debug.current[1],  /* 3508_2 */
                               Connect_Debug.current[2],  /* 2006_1 */
                               Connect_Debug.current[3]); /* 2006_2 */
}

/**
 * @brief 单个控制周期的处理
 * 
 * @details
 * - 读取电机反馈数据
 * - 读取遥控器拨杆信号（来自原有的 Remote_Control_Step）
 * - 调用 Connect_Step() 进行运动控制计算
 * - 发送电流指令到电调
 * - 检测并记录CAN发送失败
 */
static void control_step(void)
{
    /* 1. 读取四个电机的CAN反馈 */
    connect_sample_t samples[CONNECT_AXES];
    read_feedback(samples);

    /* 2. 读取遥控器拨杆位置
     * DBus 只由原来的高优先级 Remote_Control_Step 解析，
     * 避免重复消费遥控帧导致状态混乱 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t sw2 = DBus_Is_Connected() ? remoter.sw2 : 0U;
    __set_PRIMASK(primask);

    /* 3. 调用运动控制主函数进行周期计算
     * - 读取系统时间戳
     * - 检查CAN总线健康状态
     * - 计算目标电流（结果存入 Connect_Debug.current[] ）*/
    Connect_Step(HAL_GetTick(), sw2, Can_Bus_Healthy(CAN2_PORT), samples);
    
    /* 4. 等待初始化时不发送电流（电调可能未上电）
     * 这样做避免在电调未上电时锁存总线故障 */
    if (Connect_Debug.state == CONNECT_WAIT_MIDDLE && !Connect_Debug.online_mask)
        return;

    /* 5. 发送电流指令 */
    can_status_t status = write_currents();
    
    /* 记录CAN发送状态 */
    if (status != CAN_OK || Connect_Debug.fault == CONNECT_OK)
        Connect_Debug.tx_status = status;
    
    /* 如果发送失败且不在初始化状态，触发保护 */
    if (status != CAN_OK && Connect_Debug.state != CONNECT_WAIT_MIDDLE) {
        Connect_Fail(CONNECT_TX_FAILED);
        /* 本次尽力补发零电流（停机），后续周期继续请求停机 */
        write_currents();
    }
}

/**
 * @brief FreeRTOS 任务入口函数
 * 
 * @param argument 任务参数（未使用）
 * 
 * @details
 * - 周期：CONNECT_PERIOD_MS (2ms)
 * - 执行流程：
 *   1. 重置控制器状态
 *   2. 初始化电机和CAN通信
 *   3. 循环执行控制_step()
 */
void Connect_Task_Run(void *argument)
{
    (void)argument;
    
    Connect_Reset();        /* 重置状态机 */
    init_motors();          /* 初始化CAN电机 */
    
    for (;;)
    {
        control_step();     /* 执行控制周期 */
        osDelay(CONNECT_PERIOD_MS);  /* 2ms 延迟 */
    }
}
