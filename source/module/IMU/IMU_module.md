# IMU模块文档

## 概述
本模块处理惯性测量单元数据，主要功能包括：
- 使用Mahony互补滤波算法进行姿态解算
- 实时提供横滚角、俯仰角和偏航角
- 支持偏航角偏移校正

## 上电静止标定与 Ozone 检查

重装底盘沿用 BMI088、40 ℃ 温控、Mahony 和原有 Yaw 比例系数。参考 Basic_Third_Hero 的静止标定，只在启动阶段估计三轴角速度零偏。运行中固定补偿值，不对微小转动做强制归零。

1. 上电后保持车体静止。连续 41 个有效样本在 39～41 ℃ 内后开始标定。标定期间允许 38.5～41.5 ℃（含边界），越界后清零并重新满足进入条件。
2. 等待 6000 个合格样本。加速度中断配置为 800 Hz，理想情况下采样约 7.5 秒，实际还受任务调度和重试影响。标定期间手动控制仍可用，自动航向保持尚未启用。
3. 三轴均值通过才更新 `gyro_correct[0..2]`，从下一帧发布姿态。观察 `attitude_flag == 2` 和 `s_heading_ready == 1` 后再进行平移测试。

| Ozone 变量 | 含义 |
| --- | --- |
| temp | BMI088 温度，℃ |
| attitude_flag | 0 预热，1 等待静止标定，2 标定完成 |
| correct_times | 当前窗口进度，完成时保持 6000 |
| imu_cal_retries | 已经开始采样但被丢弃的窗口数 |
| imu_cal_last_reject | 最近一次拒绝原因，标定成功后保留历史值 |
| imu_cal_timeout | 开始标定后达到 12 秒仍未通过时置 1，成功后清零 |
| gyro_correct[2] | Z 轴零偏，rad/s |
| s_heading.yaw_rate_dps | 扣除零偏并应用原航向比例系数后的角速度，°/s |
| s_heading.yaw_deg | 航向角，° |

拒绝原因定义见 [IMUtool.c](IMUtool.c)。陀螺仪 ID 无效、非有限值、温度越界或采样间隔超过 50 ms 时丢弃旧窗口。加速度模长须在 9.8 ± 0.5 m/s² 内，窗口峰峰值不得超过 0.5 m/s²。各轴角速度峰峰值上限 0.15 rad/s，每 200 帧检查各轴均值绝对值是否超过 0.01 rad/s，减少短时转动被长窗口稀释的影响。

当前没有本板实测的备用零偏。超时后继续等待合格窗口，不使用其他板的参数。如果一直无法完成，先根据拒绝原因检查振动、温度和传感器原始值。极慢的匀速转动仍可能被视作零偏，校准期间必须保持静止。

实测可在标定后静置 60 秒，记录起止航向差（跨 ±180° 时展开）。除以时间得到平均漂移率，重复多次上电与原版对比。在项目根目录使用 MinGW GCC 和 Python 执行 `python tests/imu_bias/run.py` 可复测模拟输入。模拟测试使用原 Mahony 源码和主机数学函数，不能代替实板测量。

## 核心函数

### Mahony_Init
初始化Mahony滤波器

**函数原型**
```c
void Mahony_Init(float sample_rate_hz);
```

**参数说明**
- `sample_rate_hz`: 采样频率(Hz)

### BMI088_init
初始化BMI088传感器

**函数原型**
```c
void BMI088_init(void);
```

### IMUsys
姿态解算主函数

**函数原型**
```c
void IMUsys(void);
```

## 姿态获取函数

### Get_Roll
获取横滚角

**函数原型**
```c
float getRoll(void);
```

### Get_Pitch
获取俯仰角

**函数原型**
```c
float getPitch(void);
```

### Get_Yaw
获取偏航角

**函数原型**
```c
float getYaw(void);
```

## 配置参数

### 偏航角校正
```c
#define IMU_YAW_OFFSET_CORRECTION (360.0f / 292.0f)
```
- 应用于Mahony滤波器中的偏航角数据
- 默认值补偿传感器特定偏差
- 可根据校准结果调整

## 使用示例
```c
#include "IMUtool.h"

void IMU_Task(void) {
    // 初始化
    Mahony_Init(1000); // 1kHz采样率
    BMI088_init();
    
    while(1) {
        IMUsys(); // 姿态解算
        
        // 获取姿态数据
        float roll = getRoll();
        float pitch = getPitch();
        float yaw = getYaw();
        
        osDelay(1); // 1ms周期
    }
}
```

## 注意事项
1. 需要定期调用IMUsys()进行连续估计
2. 传感器校准对结果准确性至关重要
3. 磁力计数据可提高偏航角精度(可选)
4. 默认配置适用于BMI088传感器
