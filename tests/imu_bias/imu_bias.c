/* Exercise IMUsys with a simulated sensor, clock and CMSIS math adapters. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

_Static_assert(sizeof(long) == 4, "Use MinGW GCC for the original Mahony inverse square root");
#define arm_sqrt_f32(x, result) (*(result) = sqrtf(x))
#define arm_sin_f32 sinf
#define arm_cos_f32 cosf
#define arm_atan2_f32(y, x, result) (*(result) = atan2f((y), (x)))
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
typedef int osSemaphoreId;
osSemaphoreId imuBinarySem01Handle;
enum { osWaitForever = -1, osOK = 0 };
static int osSemaphoreAcquire(int id, int timeout) { return osOK; }
static struct Timer { uint16_t CCR4; } timer;
static struct { struct Timer *Instance; } htim3 = { &timer };
static uint32_t tick = UINT32_MAX - 500U;
static uint32_t HAL_GetTick(void) { return tick; }

static float temperature = 40.0f, gravity = 9.81f, rotation;
static uint8_t valid_id = 1;
static uint8_t BMI088_read(float g[3], float a[3], float *t)
{
    *t = temperature;
    a[0] = a[1] = 0.0f;
    a[2] = gravity;
    if (valid_id) {
        g[0] = 0.002f;
        g[1] = -0.001f;
        g[2] = 0.003f + rotation + ((tick & 1U) ? 0.001f : -0.001f);
    }
    return valid_id;
}

#include "MahonyAHRS.c"
#include "IMUtool.c"

static void sample(unsigned n)
{
    while (n--) {
        ++tick;
        IMUsys();
    }
}

int main(void)
{
    IMU_Heading_t heading;
    Mahony_Init(1000);
    temperature = 38;
    sample(6000);
    assert(!IMU_GetHeading(&heading) && attitude_flag == 0);
    temperature = 40;
    sample(40);
    assert(correct_times == 0);
    sample(1000);
    assert(correct_times == 1000 && attitude_flag == 1);
    rotation = 0.25f;
    sample(1);
    assert(correct_times == 0 && imu_cal_last_reject == CAL_GYRO_MOTION);

    rotation = 0.02f;
    sample(200);
    assert(correct_times == 0 && imu_cal_last_reject == CAL_BIAS_RANGE);
    rotation = 0;
    gravity = 9.5f;
    sample(10);
    gravity = 10.1f;
    sample(1);
    assert(correct_times == 0 && imu_cal_last_reject == CAL_ACCEL_MOTION);
    gravity = 9.81f;
    sample(100);
    tick += 60;
    sample(1);
    assert(correct_times == 1 && imu_cal_last_reject == CAL_SAMPLE_GAP);
    valid_id = 0;
    sample(1);
    assert(correct_times == 0 && imu_cal_last_reject == CAL_BAD_SAMPLE);
    valid_id = 1;
    sample(10);
    temperature = 38.875f;
    sample(50);
    assert(!correct_times && !temp_Ticks); // Hold band alone cannot start calibration.
    temperature = 39.0f;
    sample(41);
    assert(correct_times == 1);
    temperature = 38.5f;
    sample(1);
    temperature = 41.5f;
    sample(1);
    assert(correct_times == 3);
    temperature = 41.625f;
    sample(1);
    assert(!correct_times && !temp_Ticks && imu_cal_last_reject == CAL_TEMPERATURE);

    temperature = 41.125f;
    sample(50);
    assert(!correct_times && !temp_Ticks); // Re-enter through the narrow band.
    temperature = 41.0f;
    gravity = 0;
    sample(12500);
    assert(imu_cal_timeout && !IMU_GetHeading(&heading));
    gravity = 9.81f;
    // Replay the temperature range seen on the chassis during calibration.
    for (unsigned i = 0; i < 5999; ++i) {
        temperature = 39.25f + (i % 4) * 0.125f;
        sample(1);
    }
    assert(correct_times == 5999 && attitude_flag == 1 && gyro_correct[2] == 0);
    sample(1);
    assert(!imu_cal_timeout && attitude_flag == 2 && correct_times == 6000);
    assert(fabsf(gyro_correct[0] - 0.002f) < 1e-7f);
    assert(fabsf(gyro_correct[1] + 0.001f) < 1e-7f);
    assert(fabsf(gyro_correct[2] - 0.003f) < 1e-7f);
    sample(30000);
    assert(IMU_GetHeading(&heading) && fabsf(heading.yaw_deg) < 0.01f);
    printf("Synthetic 30000-sample stationary yaw: %.7f deg\n", heading.yaw_deg);
    const uint32_t last = heading.update_ms;
    valid_id = 0;
    sample(100);
    assert(IMU_GetHeading(&heading) && heading.update_ms == last);
    valid_id = 1;
    rotation = 0.002f;
    sample(2000);
    assert(IMU_GetHeading(&heading) && heading.yaw_deg > 0.2f);
    assert(fabsf(gyro_correct[2] - 0.003f) < 1e-7f);
    puts("Warmup, disturbed windows, retries, stale samples and slow rotation passed");
}
