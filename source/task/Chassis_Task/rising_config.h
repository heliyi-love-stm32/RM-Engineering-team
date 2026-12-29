/** 26 工程手动上岛参数。左右顺序固定，达妙使用既有零点。 */
#ifndef RISING_CONFIG_H
#define RISING_CONFIG_H

#define RISING_SWITCH_FRONT 1U
#define RISING_FEEDBACK_TIMEOUT_MS 50U
#define RISING_ENABLE_RETRY_MS 100U
#define RISING_IMU_PITCH_SIGN (-1.0f)
#define RISING_LEG_PMAX 12.5663f
#define RISING_LEG_VMAX 3.0f
#define RISING_LEG_TMAX 200.0f
#define RISING_TRACK_FULL_INPUT 100
// 26 工程斜坡每次计算所用的标称步长，保留原值。
#define RISING_SLEW_STEP_S 0.002f

#define Max_Rising_Motor_Velocity 1.5f                      /* 抬升 3508 电机的最大目标速度 */
#define Max_Rising_DM_angle 1.05f                           /* 抬升 DM 电机允许的最大目标角 */
#define Rising_DM_ZeroPoint 0.1f                            /* 抬升 DM 电机零位参考角 */
#define Rising_DM_Velocity 2.0f                             /* 抬升 DM 电机位置环输出的目标速度上限 */
#define Rising_DM_ModeSwitch_Slow_Angle_Threshold 0.5f      /* 模式切换时，DM 实际角度绝对值超过该值后才启用减速斜坡 */
#define Rising_DM_ModeSwitch_Target_Angle_RiseRate_Max 0.6f /* 模式切换时 DM 目标角上升斜率上限，单位 rad/s */
#define Rising_DM_ModeSwitch_Target_Angle_FallRate_Max 0.6f /* 模式切换时 DM 目标角下降斜率上限，单位 rad/s */
#define Rising_DM_Normal_Target_Angle 0.1f                  /* 普通模式下 DM 电机的目标角 */
#define Rising_DM_Normal_Tor_Feedforward_Left 8.0f          /* Normal/Stop/Hold 下左 DM 的力矩前馈 */
#define Rising_DM_Normal_Tor_Feedforward_Right 10.0f        /* Normal/Stop/Hold 下右 DM 的力矩前馈 */
#define Rising_DM_Tor_LPF_Alpha 0.4f                        /* DM 最终输出力矩的一阶低通系数，越小越平滑 */
#define Rising_DM_Rising_Tor_Feedforward_Min_Left 12.0f     /* 常规 Rising 低抬腿角时左 DM 的最小前馈 */
#define Rising_DM_Rising_Tor_Feedforward_Min_Right (-12.0f)  /* 常规 Rising 低抬腿角时右 DM 的最小前馈 */
#define Rising_DM_Rising_Tor_Feedforward_Max_Left 16.0f     /* 常规 Rising 大抬腿角时左 DM 的最大前馈 */
#define Rising_DM_Rising_Tor_Feedforward_Max_Right (-16.0f) /* 常规 Rising 大抬腿角时右 DM 的最大前馈 */
#define Rising_DM_ImuTarget_Blend_Start_Ratio 0.10f         /* 常规 Rising 的 IMU 附加目标起始混合比例 */
#define Rising_DM_ImuTarget_Blend_End_Ratio 0.30f           /* 常规 Rising 的 IMU 附加目标结束混合比例 */
#define Rising_DM_ImuTarget_Fallback 0.30f                  /* 常规 Rising 的 IMU 额外目标最大附加值 */
#define Motor_Wheel_Trans (6.677f * 0.0001f)                /* 电机转速反馈换算到底盘轮速的系数 */
#define Rising_Motor_3508_Left_id 0x205                     /* 抬升左 3508 的 CAN 反馈 ID */
#define Rising_Motor_3508_Right_id 0x206                    /* 抬升右 3508 的 CAN 反馈 ID */
#define Rising_Motor_ALL_id 0x1FF                           /* 抬升两个 3508 的统一发送 ID */
#define Rising_3508_PID_kp 9000                             /* 抬升 3508 轮速环比例系数 */
#define Rising_3508_PID_ki 0.0000f                          /* 抬升 3508 轮速环积分系数 */
#define Rising_3508_PID_kd 0.0f                             /* 抬升 3508 轮速环微分系数 */
#define Rising_3508_PID_Maxout 16384                        /* 抬升 3508 轮速环输出上限 */
#define Rising_3508_PID_Maxiout 8192                        /* 抬升 3508 轮速环积分上限 */
#define Rising_DM_PID_kp 8.75f                              /* 常规 Rising 的姿态外环比例系数 */
#define Rising_DM_PID_ki 0.55f                            /* 常规 Rising 的姿态外环积分系数 */
#define Rising_DM_PID_kd 6.32f                              /* 常规 Rising 的姿态外环阻尼系数 */
#define Rising_DM_PID_Maxout 0.98f                          /* 常规 Rising 的姿态外环输出角度偏置上限 */
#define Rising_DM_PID_Maxiout 0.55f                         /* 常规 Rising 的姿态外环积分上限 */
#define Rising_DM_Imu_Pitch_Deadzone 0.07f                 /* 常规 Rising 的 pitch 误差软静区 */
#define Rising_DM_Imu_PitchRate_Feedback_Gain 0.35f         /* 常规 Rising 的 pitch 角速度阻尼反馈缩放 */
#define Rising_DM_Imu_PitchRate_Max 6.0f                    /* 常规 Rising 的 pitch 角速度限幅 */
#define Rising_DM_Imu_PitchRate_LPF_Alpha 0.62f             /* 常规 Rising 的 pitch 角速度低通系数 */
#define Rising_DM_Imu_Target_Angle_RiseRate_Max 1.65f       /* 常规 Rising 的目标角上升斜率上限，单位 rad/s */
#define Rising_DM_Imu_Target_Angle_FallRate_Max 0.55f       /* 常规 Rising 的目标角下降斜率上限，单位 rad/s */
#define Rising_DM_Pos_PID_kp_Left 5.4f                     /* 左 DM 位置环比例系数，输出目标速度 */
#define Rising_DM_Pos_PID_ki_Left 0.0f                      /* 左 DM 位置环积分系数，双环位置侧只保留 PD */
#define Rising_DM_Pos_PID_kd_Left 6.9f                      /* 左 DM 位置环微分系数，使用速度反馈提供阻尼 */
#define Rising_DM_Pos_PID_Maxout_Left Rising_DM_Velocity    /* 左 DM 位置环输出的目标速度上限 */
#define Rising_DM_Pos_PID_Maxiout_Left 0.0f                 /* 左 DM 位置环积分上限，PD 模式下保持为 0 */
#define Rising_DM_Pos_PID_kp_Right 4.4f                    /* 右 DM 位置环比例系数，输出目标速度 */
#define Rising_DM_Pos_PID_ki_Right 0.0f                     /* 右 DM 位置环积分系数，双环位置侧只保留 PD */
#define Rising_DM_Pos_PID_kd_Right 5.9f                     /* 右 DM 位置环微分系数，使用速度反馈提供阻尼 */
#define Rising_DM_Pos_PID_Maxout_Right Rising_DM_Velocity   /* 右 DM 位置环输出的目标速度上限 */
#define Rising_DM_Pos_PID_Maxiout_Right 0.0f                /* 右 DM 位置环积分上限，PD 模式下保持为 0 */
#define Rising_DM_Spd_PID_kp_Left 4.4f                      /* 左 DM 速度环比例系数，输出目标力矩 */
#define Rising_DM_Spd_PID_ki_Left 0.8f                     /* 左 DM 速度环积分系数，双环速度侧只保留 PI */
#define Rising_DM_Spd_PID_kd_Left 0.0f                      /* 左 DM 速度环微分系数，PI 模式下保持为 0 */
#define Rising_DM_Spd_PID_Maxout_Left 45.0f                 /* 左 DM 速度环输出力矩上限 */
#define Rising_DM_Spd_PID_Maxiout_Left 28.0f                /* 左 DM 速度环积分上限 */
#define Rising_DM_Spd_PID_kp_Right 4.4f                     /* 右 DM 速度环比例系数，输出目标力矩 */
#define Rising_DM_Spd_PID_ki_Right 0.8f                    /* 右 DM 速度环积分系数，双环速度侧只保留 PI */
#define Rising_DM_Spd_PID_kd_Right 0.0f                     /* 右 DM 速度环微分系数，PI 模式下保持为 0 */
#define Rising_DM_Spd_PID_Maxout_Right 45.0f                /* 右 DM 速度环输出力矩上限 */
#define Rising_DM_Spd_PID_Maxiout_Right 28.0f               /* 右 DM 速度环积分上限 */
#define DM_l0010l_Master_ID_Left 0x13                       /* 左侧 DM 电机主控 ID */
#define DM_l0010l_Master_ID_Right 0x14                      /* 右侧 DM 电机主控 ID */
#define DM_l0010l_CAN_ID_Left 0x03                          /* 左侧 DM 电机从机 ID */
#define DM_l0010l_CAN_ID_Right 0x04                         /* 右侧 DM 电机从机 ID */

// 右拨杆中挡或前挡时，左拨杆后挡固定伸腿。沿用 26 工程固定伸腿及退出时的限速参数。
#define RISING_EXTEND_SWITCH 2U
#define Rising_DM_DbusDown_Velocity 1.0f                    /* 固定伸腿 模式下 DM 位置环输出的目标速度上限 */
#define Rising_DM_DbusDown_ModeSwitch_Target_Angle_RiseRate_Max 0.2f /* 进入 固定伸腿 时 DM 目标角上升斜率上限，单位 rad/s */
#define Rising_DM_DbusDown_ModeSwitch_Target_Angle_FallRate_Max 0.2f /* 进入 固定伸腿 时 DM 目标角下降斜率上限，单位 rad/s */
#define Rising_DM_DbusDown_Exit_ModeSwitch_Slow_Angle_Threshold 0.3f /* 从 固定伸腿 切到其他模式时，DM 实际角度绝对值超过该值后才启用减速斜坡 */
#define Rising_DM_DbusDown_Exit_ModeSwitch_Target_Angle_RiseRate_Max 0.4f /* 从 固定伸腿 切到其他模式时 DM 目标角上升斜率上限，单位 rad/s */
#define Rising_DM_DbusDown_Exit_ModeSwitch_Target_Angle_FallRate_Max 0.4f /* 从 固定伸腿 切到其他模式时 DM 目标角下降斜率上限，单位 rad/s */
#define Rising_DM_Dbus_Down_Target_Angle 0.8f               /* 遥控器左拨杆下档时 DM 电机固定目标角，左右取相反数 */
#define Rising_DM_DbusDown_Pos_PID_kp_Left 6.8f             /* 左下固定伸腿模式下左 DM 位置环比例系数 */
#define Rising_DM_DbusDown_Pos_PID_ki_Left 0.0f             /* 左下固定伸腿模式下左 DM 位置环积分系数 */
#define Rising_DM_DbusDown_Pos_PID_kd_Left 3.9f             /* 左下固定伸腿模式下左 DM 位置环微分系数 */
#define Rising_DM_DbusDown_Pos_PID_Maxout_Left Rising_DM_DbusDown_Velocity /* 左下固定伸腿模式下左 DM 位置环输出上限 */
#define Rising_DM_DbusDown_Pos_PID_Maxiout_Left 0.0f        /* 左下固定伸腿模式下左 DM 位置环积分上限 */
#define Rising_DM_DbusDown_Pos_PID_kp_Right 6.8f            /* 左下固定伸腿模式下右 DM 位置环比例系数 */
#define Rising_DM_DbusDown_Pos_PID_ki_Right 0.0f            /* 左下固定伸腿模式下右 DM 位置环积分系数 */
#define Rising_DM_DbusDown_Pos_PID_kd_Right 3.9f            /* 左下固定伸腿模式下右 DM 位置环微分系数 */
#define Rising_DM_DbusDown_Pos_PID_Maxout_Right Rising_DM_DbusDown_Velocity /* 左下固定伸腿模式下右 DM 位置环输出上限 */
#define Rising_DM_DbusDown_Pos_PID_Maxiout_Right 0.0f       /* 左下固定伸腿模式下右 DM 位置环积分上限 */
#define Rising_DM_DbusDown_Spd_PID_kp_Left 5.4f             /* 左下固定伸腿模式下左 DM 速度环比例系数 */
#define Rising_DM_DbusDown_Spd_PID_ki_Left 0.3f             /* 左下固定伸腿模式下左 DM 速度环积分系数 */
#define Rising_DM_DbusDown_Spd_PID_kd_Left 0.0f             /* 左下固定伸腿模式下左 DM 速度环微分系数 */
#define Rising_DM_DbusDown_Spd_PID_Maxout_Left 28.0f        /* 左下固定伸腿模式下左 DM 速度环输出力矩上限 */
#define Rising_DM_DbusDown_Spd_PID_Maxiout_Left 13.0f       /* 左下固定伸腿模式下左 DM 速度环积分上限 */
#define Rising_DM_DbusDown_Spd_PID_kp_Right 7.4f            /* 左下固定伸腿模式下右 DM 速度环比例系数 */
#define Rising_DM_DbusDown_Spd_PID_ki_Right 0.3f            /* 左下固定伸腿模式下右 DM 速度环积分系数 */
#define Rising_DM_DbusDown_Spd_PID_kd_Right 0.0f            /* 左下固定伸腿模式下右 DM 速度环微分系数 */
#define Rising_DM_DbusDown_Spd_PID_Maxout_Right 45.0f       /* 左下固定伸腿模式下右 DM 速度环输出力矩上限 */
#define Rising_DM_DbusDown_Spd_PID_Maxiout_Right 28.0f      /* 左下固定伸腿模式下右 DM 速度环积分上限 */

#endif
