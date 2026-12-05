#include "mw_attitude.h"
#include "app_config.h"
#include "hal_angle.h"
#include <string.h>

static float s_raw_deg = 0.0f;
static float s_prev_deg = 0.0f;
static float s_rate_dps = 0.0f;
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
    s_raw_deg = 0.0f;
    s_prev_deg = 0.0f;
    s_rate_dps = 0.0f;
    s_angle_inited = 0U;
}

int8_t mw_attitude_calibrate(attitude_state_t *att)
{
    const uint16_t sample_cnt = 20U;
    uint32_t adc_sum = 0U;
    uint16_t ok_cnt = 0U;

    for (uint16_t i = 0U; i < sample_cnt; i++)
    {
        uint16_t adc_val = 0U;
        if (hal_angle_read_raw_avg(&adc_val) == 0)
        {
            adc_sum += adc_val;
            ok_cnt++;
        }
        HAL_Delay(2U);
    }

    if (ok_cnt < 10U)
    {
        return -1;
    }

    uint16_t adc_mean = (uint16_t)(adc_sum / ok_cnt);
    s_raw_deg = hal_angle_adc_to_deg(adc_mean);
    s_prev_deg = s_raw_deg;
    s_rate_dps = 0.0f;
    s_angle_inited = 1U;

    if (att)
    {
        att->raw_adc = adc_mean;
        att->raw_voltage = hal_angle_adc_to_voltage(adc_mean);
        att->raw_angle_deg = s_raw_deg;
        att->pendulum_angle_deg = s_raw_deg;
        att->pendulum_gyro_dps = 0.0f;
        att->in_deadzone = hal_angle_is_deadzone(adc_mean);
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

    uint16_t adc_avg = 0U;
    if (hal_angle_read_raw_avg(&adc_avg) != 0)
    {
        return -1;
    }

    float raw_deg_instant = hal_angle_adc_to_deg(adc_avg);
    att->raw_adc = adc_avg;
    att->raw_voltage = hal_angle_adc_to_voltage(adc_avg);
    att->in_deadzone = hal_angle_is_deadzone(adc_avg);

    if (!s_angle_inited)
    {
        s_raw_deg = raw_deg_instant;
        s_prev_deg = raw_deg_instant;
        s_rate_dps = 0.0f;
        s_angle_inited = 1U;
    }
    else
    {
        s_raw_deg = ANGLE_LPF_ALPHA * raw_deg_instant + (1.0f - ANGLE_LPF_ALPHA) * s_raw_deg;

        float inst_rate_dps = (s_raw_deg - s_prev_deg) / CTRL_DT_S;
        s_prev_deg = s_raw_deg;
        s_rate_dps = GYRO_LPF_ALPHA * inst_rate_dps + (1.0f - GYRO_LPF_ALPHA) * s_rate_dps;
    }

    att->raw_angle_deg = s_raw_deg;
    att->pendulum_angle_deg = wrap_deg_180(s_raw_deg - params->zero_angle_deg);
    att->pendulum_gyro_dps = s_rate_dps;

    return 0;
}

float mw_attitude_get_raw_pendulum_deg(const attitude_state_t *att)
{
    if (att == NULL)
    {
        return 0.0f;
    }
    return s_raw_deg;
}
