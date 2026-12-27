#include "friction_wheel.h"
#include "Gimbal_Control.h"
#include "tone_selector.h"
#include "remote_group.h"

/* 两台 3508 共用一组控制帧，数组前两项对应电机编号 1、2。 */
DJI_motor_t DJI_Motors;
/* 两台达妙 4310 电机实例，数组下标 0、1 对应电机编号 3、4。 */
DM_motor_t DM4310_Motors[2];
DM_motor_t Tone_Selector_Motor;

/**
 * @brief 配置并注册两台 3508 和达妙 4310 电机。
 */
void Initialize_Motors(void)
{
    /* 3508 电机编号 1、2 使用 CAN1 的 0x200 控制帧。 */
    DJI_Motors.can_cfg.port = CAN1_PORT;
    DJI_Motors.can_cfg.id = 0x200;
    /* 配置前两台 3508 的反馈 ID。 */
    DJI_Motors.motor_msg[0].can_msg.id = 0x201;
    DJI_Motors.motor_msg[1].can_msg.id = 0x202;

    /* 封装会注册四个反馈槽位，为未使用的槽位设置不冲突的反馈 ID。 */
    DJI_Motors.motor_msg[2].can_msg.id = 0x203;
    DJI_Motors.motor_msg[3].can_msg.id = 0x204;
    /* 将大疆电机反馈消息注册到 CAN 接收列表。 */
    Motor_DJI_Init(&DJI_Motors);

    /* 配置达妙 4310 电机编号 3、4，实际接在 CAN1。 */
    for (uint8_t i = 0; i < 2; ++i)
    {
        DM4310_Motors[i].can_cfg.port = CAN1_PORT;
        /* 达妙控制帧使用电机 ID 3、4，反馈 ID 为 0x13、0x14。 */
        DM4310_Motors[i].can_cfg.id = 3U + i;
        DM4310_Motors[i].mode = MIT_MODE;
        /* 保存主站 ID，并将反馈消息注册 ID 配置为相同值。 */
        DM4310_Motors[i].tmp.MST_ID = 0x13U + i;
        DM4310_Motors[i].motor_msg.can_msg.id = 0x13U + i;
        /* 设置该型号电机的位置、速度和力矩量程。 */
        DM4310_Motors[i].tmp.PMAX = 12.5f;
        DM4310_Motors[i].tmp.VMAX = 30.0f;
        DM4310_Motors[i].tmp.TMAX = 10.0f;

        /* 将当前电机反馈消息注册到 CAN 接收列表。 */
        Motor_DM_Init(&DM4310_Motors[i]);
    }

    if (!REMOTE_DM5_INSTALLED) return;
    /* 送料 4310 使用 CAN1。基础 ID 0x05，位置速度帧 0x105，反馈 0x15。 */
    Tone_Selector_Motor.can_cfg.port = CAN1_PORT;
    Tone_Selector_Motor.can_cfg.id = 5U;
    Tone_Selector_Motor.mode = POS_MODE;
    Tone_Selector_Motor.tmp.MST_ID = 0x15U;
    Tone_Selector_Motor.motor_msg.can_msg.id = 0x15U;
    Tone_Selector_Motor.tmp.PMAX = 12.5f;
    Tone_Selector_Motor.tmp.VMAX = 30.0f;
    Tone_Selector_Motor.tmp.TMAX = 10.0f;
    Motor_DM_Init(&Tone_Selector_Motor);
}
