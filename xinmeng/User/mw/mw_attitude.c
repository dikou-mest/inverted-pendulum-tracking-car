#include "mw_attitude.h"
#include "app_config.h"
#include "hal_mpu6050.h"
#include <math.h>
#include <string.h>

static float s_gyro_bias_x = 0.0f;
static float s_gyro_bias_y = 0.0f;
static float s_gyro_bias_z = 0.0f;
static float s_pitch_deg = 0.0f;
static float s_roll_deg = 0.0f;
static float s_xy_deg = 0.0f;
static float s_yaw_deg = 0.0f;
static uint8_t s_angle_inited = 0U;

static float wrap_deg_180(float deg)
{
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }
    while (deg < -180.0f)
    {
        deg += 360.0f;
    }
    return deg;
}

void mw_attitude_init(attitude_state_t *att)
{
    if (att)
    {
        memset(att, 0, sizeof(*att));
    }
    s_gyro_bias_x = 0.0f;
    s_gyro_bias_y = 0.0f;
    s_gyro_bias_z = 0.0f;
    s_pitch_deg = 0.0f;
    s_roll_deg = 0.0f;
    s_xy_deg = 0.0f;
    s_yaw_deg = 0.0f;
    s_angle_inited = 0U;
}

int8_t mw_attitude_calibrate(attitude_state_t *att)
{
    const uint16_t sample_cnt = 100U;
    float sum_gx = 0.0f;
    float sum_gy = 0.0f;
    float sum_gz = 0.0f;
    float sum_ax = 0.0f;
    float sum_ay = 0.0f;
    float sum_az = 0.0f;
    uint16_t ok_cnt = 0U;

    for (uint16_t i = 0; i < sample_cnt; i++)
    {
        mpu6050_raw_t raw;
        if (hal_mpu6050_read_raw(&raw) == 0)
        {
            float ax, ay, az, gx, gy, gz;
            hal_mpu6050_convert(&raw, &ax, &ay, &az, &gx, &gy, &gz);
            sum_ax += ax;
            sum_ay += ay;
            sum_az += az;
            sum_gx += gx;
            sum_gy += gy;
            sum_gz += gz;
            ok_cnt++;
        }
        HAL_Delay(5U);
    }

    if (ok_cnt < 20U)
    {
        return -1;
    }

    float inv = 1.0f / (float)ok_cnt;
    s_gyro_bias_x = sum_gx * inv;
    s_gyro_bias_y = sum_gy * inv;
    s_gyro_bias_z = sum_gz * inv;

    float ax_mean = sum_ax * inv;
    float ay_mean = sum_ay * inv;
    float az_mean = sum_az * inv;

    s_pitch_deg = atan2f(-ax_mean, az_mean) * (180.0f / M_PI);
    s_roll_deg  = atan2f(ay_mean, az_mean) * (180.0f / M_PI);
    s_xy_deg    = atan2f(-ax_mean, ay_mean) * (180.0f / M_PI);
    s_yaw_deg   = 0.0f;
    s_angle_inited = 1U;

    if (att)
    {
        att->pitch_deg = s_pitch_deg;
        att->roll_deg = s_roll_deg;
        att->yaw_deg = 0.0f;
        att->calibrated = 1U;
    }

    return 0;
}

int8_t mw_attitude_update_5ms(attitude_state_t *att, const ctrl_params_t *params)
{
    if (att == NULL || params == NULL)
    {
        return -1;
    }

    mpu6050_raw_t raw;
    if (hal_mpu6050_read_raw(&raw) != 0)
    {
        return -1;
    }

    float ax, ay, az, gx, gy, gz;
    hal_mpu6050_convert(&raw, &ax, &ay, &az, &gx, &gy, &gz);

    gx -= s_gyro_bias_x;
    gy -= s_gyro_bias_y;
    gz -= s_gyro_bias_z;

    att->accel_x_g = ax;
    att->accel_y_g = ay;
    att->accel_z_g = az;
    att->gyro_x_dps = gx;
    att->gyro_y_dps = gy;
    att->gyro_z_dps = gz;

    float acc_pitch = atan2f(-ax, az) * (180.0f / M_PI);
    float acc_roll  = atan2f(ay, az) * (180.0f / M_PI);
    float acc_xy    = atan2f(-ax, ay) * (180.0f / M_PI);

    if (!s_angle_inited)
    {
        s_pitch_deg = acc_pitch;
        s_roll_deg = acc_roll;
        s_xy_deg = acc_xy;
        s_angle_inited = 1U;
    }
    else
    {
        /* 动态加速度门控：小车剧烈加减速导致合加速度偏离 1g 时降低加速度计修正权重 */
        float acc_mag = sqrtf(ax * ax + ay * ay + az * az);
        float alpha = ATTITUDE_ACC_ALPHA;
        if (fabsf(acc_mag - 1.0f) > 0.12f)
        {
            alpha *= 0.15f;
        }

        float pred_pitch = wrap_deg_180(s_pitch_deg + gy * CTRL_DT_S);
        float err_pitch  = wrap_deg_180(acc_pitch - pred_pitch);
        s_pitch_deg      = wrap_deg_180(pred_pitch + alpha * err_pitch);

        float pred_roll  = wrap_deg_180(s_roll_deg + gx * CTRL_DT_S);
        float err_roll   = wrap_deg_180(acc_roll - pred_roll);
        s_roll_deg       = wrap_deg_180(pred_roll + alpha * err_roll);

        float pred_xy    = wrap_deg_180(s_xy_deg + gz * CTRL_DT_S);
        float err_xy     = wrap_deg_180(acc_xy - pred_xy);
        s_xy_deg         = wrap_deg_180(pred_xy + alpha * err_xy);

        if (fabsf(gz) > 0.3f)
        {
            s_yaw_deg += gz * CTRL_DT_S;
        }
    }

    att->pitch_deg = s_pitch_deg;
    att->roll_deg = s_roll_deg;
    att->yaw_deg = s_yaw_deg;

    float raw_deg = mw_attitude_get_raw_pendulum_deg(att);
#if PENDULUM_ANGLE_AXIS == 1
    float raw_gyro = gx * PENDULUM_ANGLE_SIGN;
#elif PENDULUM_ANGLE_AXIS == 2
    float raw_gyro = gz * PENDULUM_ANGLE_SIGN;
#else
    float raw_gyro = gy * PENDULUM_ANGLE_SIGN;
#endif

    att->pendulum_angle_deg = wrap_deg_180(raw_deg - params->zero_angle_deg);
    att->pendulum_gyro_dps = raw_gyro;

    return 0;
}

float mw_attitude_get_raw_pendulum_deg(const attitude_state_t *att)
{
    if (att == NULL)
    {
        return 0.0f;
    }
#if PENDULUM_ANGLE_AXIS == 1
    return wrap_deg_180(s_roll_deg * PENDULUM_ANGLE_SIGN);
#elif PENDULUM_ANGLE_AXIS == 2
    return wrap_deg_180(s_xy_deg * PENDULUM_ANGLE_SIGN);
#else
    return wrap_deg_180(s_pitch_deg * PENDULUM_ANGLE_SIGN);
#endif
}
