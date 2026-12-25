# 27 重装底盘

本板沿用旧车四轮底盘。上层机构由其他控制逻辑管理。应用入口保留 FreeRTOS 的 `Chassis_Task`，底盘内部按功能拆分。阅读代码从 [chassis.c](chassis.c) 开始。

## 文件和接口

| 文件 | 职责 |
| --- | --- |
| [chassis.h](chassis.h) | 对外声明初始化、单周期控制和 RTOS 入口 |
| [chassis.c](chassis.c) | 初始化、拨杆停止分支和每周期控制顺序 |
| [chassis_private.h](chassis_private.h) | 底盘内部轮序、指令、单轮状态和函数声明 |
| [chassis_config.h](chassis_config.h) | 任务延时、遥控器、CAN、几何参数、速度环和航向参数 |
| [chassis_safety.c](chassis_safety.c) | 检查遥控器在线状态和右拨杆，向运动解算提供同一帧快照 |
| [chassis_command.c](chassis_command.c) | 采样 IMU 和 DBUS，返回经过纠偏的归一化运动指令 |
| [chassis_heading.c](chassis_heading.c) | 航向锁定、短路径角差和角速度阻尼 |
| [chassis_motion.c](chassis_motion.c) | 麦轮逆解、等比例限幅、四路速度环 |
| [chassis_motor.c](chassis_motor.c) | 注册 DJI 电机组，读取反馈，发送 CAN 控制帧 |

底盘只有一个任务实例。其他任务不要重复调用初始化或写入内部轮组。CMake 显式列出六个底盘源文件。

## 硬件与控制周期

板载 BMI088 提供航向和角速度。UART5 接收 DBUS。四个 M3508 使用 CAN1，控制帧 ID 为 `0x200`。反馈 ID、运动学数组下标和发送槽位按下表对应。

| 下标 | 枚举 | 车轮 | 反馈 ID |
| --- | --- | --- | --- |
| 0 | CHASSIS_LF | 左前 | 0x201 |
| 1 | CHASSIS_LR | 左后 | 0x202 |
| 2 | CHASSIS_RR | 右后 | 0x203 |
| 3 | CHASSIS_RF | 右前 | 0x204 |

`Chassis_Task` 依次调用一次 `ChassisInit()`、循环调用 `ChassisTask()`。每轮结束相对延时 2 tick，系统时基 1 kHz。实际周期还包含计算和调度时间。

1. 若未收到首帧、DBUS 超时或右拨杆 `sw2 == 2`，释放航向锁定，复位四轮 PID 和速度缓存，发送零电流后结束本轮。
2. 正常时读取航向快照，从本轮已检查的遥控器快照取 CH2、CH1、CH3，分别除以 660 得到底盘坐标系下的 X 平移、Y 平移、旋转指令。代码没有场地坐标变换。
3. 旋转输入绝对值大于 0.05 时，解除锁定并采用手动旋转。仅当平移至少一轴超出死区、航向有效且数据年龄不超过 50 ms 时锁定航向。平移死区只影响锁定条件。
4. 计算轮速、等比例限幅、刷新反馈、计算速度 PID，最后统一发送一帧。

## 控制计算

航向误差取 `remainderf(目标角 - 当前角, 360)`，误差绝对值不超过 0.5° 时将比例项置零。角速度阻尼仍生效。自动旋转指令为 `-(0.01 × 误差角度 - 0.001 × 角速度)`，限幅 ±0.15。角速度单位为 °/s。

三个输入独立限幅至 ±1。X、Y 乘以 3 m/s 得到 x、y。旋转量先乘 3000 和 0.0006677，再除以通用运动学参数 MOTOR_DISTANCE_TO_CENTER 得到角速度。令 r 为该距离乘以角速度，在[当前运动学](../../module/control/KinematicSolution/OmniAMecanum/omni_mecanum_kinematics.c)的旋转中心偏置为零时，四轮目标线速度依次为

```text
LF =  x + y - r
LR =  x - y - r
RR = -x - y - r
RF = -x + y - r
```

若最大绝对轮速超过 3 m/s，全部轮速乘以同一个比例。电机反馈原始速度乘以 0.0006677 后参与速度闭环。旧车几何参数和减速比保留作参考，修改它们不会自动改变这个标定系数。四路位置式 PID 均使用 Kp 5000、Ki 0、Kd 0，输出限幅 16384，积分限幅 4096。

## 遥控器失联与恢复

[Daemon](../../module/Daemon/daemon.md) 按最后一次有效接收的时间判断在线状态。满 100 ms 未收到有效帧时，底盘在下一次检查中释放航向锁定、清空速度环并发送四轮零电流。离线期间每轮重复发送。100 ms 是通信超时阈值，实际停车还受调度、CAN 传输和车体惯性影响。

恢复后的第一帧有效数据立即生效，无需回中、拨杆解锁或连续多帧确认。右拨杆后挡始终禁止驱动。若在行驶挡带杆重连，底盘将直接执行当前摇杆指令。

此机制检测的是 DBUS 有效帧中断。若接收机在无线链路中断后持续发送合法旧值，主控无法仅凭收帧间隔判断无线失联。实车验收需分别检查遥控器断电和 DBUS 停发时的 UART5 数据与 CAN1 0x200 输出。

## 调试与限制

- 在 Debug 的 Watch 中查看 `wheel[0..3]`。比较 `target_speed_mps` 和 `actual_speed_mps` 时单位一致。`target_speed` 是原始转速单位，`output` 是电调控制指令。
- 在 ChassisHeadingUpdate 中观察 `heading_locked`、`target_yaw_deg` 和本轮输入。检查 IMU 方向与纠偏符号时需要实车确认。
- 拨杆停止会清空反馈缓存并输出零电流，缓存为零不能证明车轮已经停止。未实现主动刹车和轮电机离线保护。IMU 过期只关闭自动纠偏。
- 旧看门狗和裁判界面仍停用，依赖旧车升降和状态接口，重新启用前需单独适配。
