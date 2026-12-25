/**
 * @file IMUtool.c
 * @brief BMI088 采样和姿态更新实现。
 */
#include "IMUtool.h"
#include "main.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "gpio.h"
#include "tim.h"
#include "string.h"
#include "config.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

static const float DES_TEMP = 40.0f;
static const float KP = 100.0f;
static const float KI = 50.0f;
static const float KD = 10.0f;
static const int MAX_OUT = 500;

// 沿用 Hero 的标定窗口与稳定性阈值。按实际中断逐帧采样，不阻塞其他任务。
#define IMU_WARM_SAMPLES       41U
#define IMU_BIAS_SAMPLES       6000U
#define IMU_BLOCK_SAMPLES      200U
#define IMU_BIAS_REPORT_MS     12000U
#define IMU_SAMPLE_GAP_MS      50U
#define IMU_TEMP_ENTER_C       1.0f
#define IMU_TEMP_HOLD_C        1.5f
#define IMU_GRAVITY_MPS2       9.8f
#define IMU_GRAVITY_BAND_MPS2  0.5f
#define IMU_GYRO_SPAN_RADPS    0.15f
#define IMU_BIAS_LIMIT_RADPS   0.01f

_Static_assert(IMU_BIAS_SAMPLES % IMU_BLOCK_SAMPLES == 0, "Use whole calibration blocks");

typedef enum {
    CAL_OK,
    CAL_BAD_SAMPLE,
    CAL_TEMPERATURE,
    CAL_SAMPLE_GAP,
    CAL_ACCEL_MOTION,
    CAL_GYRO_MOTION,
    CAL_BIAS_RANGE
} CalibrationResult;

typedef struct {
    float gravity_min, gravity_max;
    float gyro_min[3], gyro_max[3];
    float gyro_sum[3], block_sum[3];
    uint32_t last_ms;
} BiasWindow;

static BiasWindow window;
static uint32_t calibration_start_ms;
// 供 Ozone 观察。超时后继续等待本板有效标定，不借用其他 IMU 的零偏。
volatile uint32_t imu_cal_retries;
volatile uint8_t imu_cal_timeout;
volatile CalibrationResult imu_cal_last_reject;

float out = 0;
float err = 0;

float err_l = 0;
float err_ll = 0;

float gyro[3], accel[3], angles[3], temp;
uint8_t forceStop = 0;
extern osSemaphoreId imuBinarySem01Handle;
bmi088_data_t bmi088_data;
uint32_t temp_Ticks = 0;
uint8_t attitude_flag = 0;
uint32_t correct_times = 0;
float gyro_correct[3] = {0};
static IMU_Heading_t s_heading;
static uint8_t s_heading_ready;

uint8_t IMU_GetHeading(IMU_Heading_t *heading)
{
    uint8_t ready;
    if (heading == NULL) return 0U;
    taskENTER_CRITICAL();
    *heading = s_heading;
    ready = s_heading_ready;
    taskEXIT_CRITICAL();
    return ready;
}

/**
 * @brief PID温度控制函数。
 *
 * 该函数实现了一个简单的PID控制器，用于调节IMU模块的温度至目标值（DES_TEMP）。
 * 控制器通过计算当前温度与目标温度之间的误差，调整PWM输出以控制加热功率。
 *
 * 控制公式为：
 *     out = KP * err + KI * (err + err_l + err_ll) + KD * (err - err_l)
 * 其中：
 * - err: 当前温度误差。
 * - err_l: 上一次温度误差。
 * - err_ll: 上上次温度误差。
 * - KP, KI, KD: PID控制器的比例、积分、微分系数。
 *
 * 输出值被限制在 [0, MAX_OUT] 范围内，并通过定时器通道（htim3.Instance->CCR4）设置PWM占空比。
 */
void temple(void)
{
    err_ll = err_l;
    err_l = err;
    err = DES_TEMP - temp;
    out = KP * err + KI * (err + err_l + err_ll) + KD * (err - err_l);
    if (out > MAX_OUT)
        out = MAX_OUT;
    if (out < 0)
        out = 0.f;

    htim3.Instance->CCR4 = (uint16_t)out;
}

/** @brief 拒绝整个候选窗口。已发布的零偏不会被部分样本覆盖。 */
static void RejectCalibration(CalibrationResult reason)
{
    imu_cal_last_reject = reason;
    if (correct_times != 0U) {
        ++imu_cal_retries;
    }
    correct_times = 0U;
}

/** @brief 仅在温度稳定、加速度接近重力且三轴角速度稳定时累计样本。 */
static void CollectBiasSample(uint32_t now_ms)
{
    const float gravity = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    if (!isfinite(gravity) || fabsf(gravity - IMU_GRAVITY_MPS2) > IMU_GRAVITY_BAND_MPS2) {
        RejectCalibration(CAL_ACCEL_MOTION);
        return;
    }

    if (correct_times && (uint32_t)(now_ms - window.last_ms) > IMU_SAMPLE_GAP_MS) {
        RejectCalibration(CAL_SAMPLE_GAP);
    }
    if (correct_times == 0U) {
        window.gravity_min = window.gravity_max = gravity;
        for (unsigned i = 0; i < 3; ++i) {
            window.gyro_min[i] = window.gyro_max[i] = gyro[i];
            window.gyro_sum[i] = window.block_sum[i] = 0.0f;
        }
    }

    window.last_ms = now_ms;
    if (gravity < window.gravity_min) window.gravity_min = gravity;
    if (gravity > window.gravity_max) window.gravity_max = gravity;
    if (window.gravity_max - window.gravity_min > IMU_GRAVITY_BAND_MPS2) {
        RejectCalibration(CAL_ACCEL_MOTION);
        return;
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (gyro[i] < window.gyro_min[i]) window.gyro_min[i] = gyro[i];
        if (gyro[i] > window.gyro_max[i]) window.gyro_max[i] = gyro[i];
        window.block_sum[i] += gyro[i];
        if (window.gyro_max[i] - window.gyro_min[i] > IMU_GYRO_SPAN_RADPS) {
            RejectCalibration(CAL_GYRO_MOTION);
            return;
        }
    }

    if (++correct_times % IMU_BLOCK_SAMPLES != 0U) {
        return;
    }
    // 分段检查均值，避免短时缓转被 6000 帧总平均稀释。每段合格才累计。
    for (unsigned i = 0; i < 3; ++i) {
        if (fabsf(window.block_sum[i] / IMU_BLOCK_SAMPLES) > IMU_BIAS_LIMIT_RADPS) {
            RejectCalibration(CAL_BIAS_RANGE);
            return;
        }
        window.gyro_sum[i] += window.block_sum[i];
        window.block_sum[i] = 0.0f;
    }
    if (correct_times < IMU_BIAS_SAMPLES) {
        return;
    }
    for (unsigned i = 0; i < 3; ++i) {
        gyro_correct[i] = window.gyro_sum[i] / IMU_BIAS_SAMPLES;
    }
    MahonyAHRSinit(accel[0], accel[1], accel[2], 0, 0, 0);
    imu_cal_timeout = 0U;
    attitude_flag = 2U;
}

static void CalibrateGyro(uint8_t valid)
{
    const uint32_t now_ms = HAL_GetTick();
    if (attitude_flag == 1U && (uint32_t)(now_ms - calibration_start_ms) >= IMU_BIAS_REPORT_MS) {
        imu_cal_timeout = 1U;
    }

    // 预热连续达标后放宽温差，越界清零后必须重新满足较窄的进入条件。
    const float temp_band = temp_Ticks < IMU_WARM_SAMPLES ? IMU_TEMP_ENTER_C : IMU_TEMP_HOLD_C;
    if (!valid || fabsf(temp - DES_TEMP) > temp_band) {
        temp_Ticks = 0U;
        RejectCalibration(valid ? CAL_TEMPERATURE : CAL_BAD_SAMPLE);
        return;
    }
    if (temp_Ticks < IMU_WARM_SAMPLES) {
        ++temp_Ticks;
    }
    if (temp_Ticks < IMU_WARM_SAMPLES) {
        return;
    }
    if (attitude_flag == 0U) {
        calibration_start_ms = now_ms;
        attitude_flag = 1U;
    }
    CollectBiasSample(now_ms);
}

void IMUsys(void)
{
    while (osSemaphoreAcquire(imuBinarySem01Handle, osWaitForever) != osOK)
        ;

    uint8_t valid = BMI088_read(gyro, accel, &temp);
    if (isfinite(temp)) {
        temple();
    }
    // ID 不匹配时驱动保留旧 gyro，禁止再次扣零偏或将旧值当新采样。
    valid = valid && isfinite(temp) && isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2])
                  && isfinite(accel[0]) && isfinite(accel[1]) && isfinite(accel[2]);
    if (valid) {
        memcpy(&bmi088_data.gyro, gyro, sizeof(gyro));
        memcpy(&bmi088_data.accel, accel, sizeof(accel));
        bmi088_data.temp = temp;
    }
    if (attitude_flag != 2U) {
        CalibrateGyro(valid);
        return;
    }
    if (!valid) {
        return;
    }

    for (unsigned i = 0; i < 3; ++i) {
        gyro[i] -= gyro_correct[i];
    }

    Mahony_update(gyro[0], gyro[1], gyro[2] * (IMU_YAW_OFFSET_CORRECTION), accel[0], accel[1], accel[2], 0, 0, 0);
    Mahony_computeAngles();
    taskENTER_CRITICAL();
    s_heading.yaw_deg = getYaw();
    s_heading.yaw_rate_dps = gyro[2] * IMU_YAW_OFFSET_CORRECTION * 57.2957795f;
    s_heading.update_ms = HAL_GetTick();
    s_heading_ready = 1U;
    taskEXIT_CRITICAL();
}
