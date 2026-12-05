#include "hal_angle.h"
#include "adc.h"
#include "app_config.h"

int8_t hal_angle_init(void)
{
    ADC_ChannelConfTypeDef sConfig = { 0 };
    sConfig.Channel = ANGLE_ADC_CHANNEL;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ANGLE_ADC_SAMPLETIME;

    if (HAL_ADC_ConfigChannel(&ANGLE_ADC_HANDLE, &sConfig) != HAL_OK)
    {
        return -1;
    }

    if (HAL_ADCEx_Calibration_Start(&ANGLE_ADC_HANDLE) != HAL_OK)
    {
        return -1;
    }

    uint16_t test_adc = 0U;
    return hal_angle_read_raw_avg(&test_adc);
}

int8_t hal_angle_read_raw_avg(uint16_t *adc_avg)
{
    if (adc_avg == NULL)
    {
        return -1;
    }

    uint32_t sum = 0U;
    uint16_t min_val = 4095U;
    uint16_t max_val = 0U;

    for (uint8_t i = 0U; i < ANGLE_ADC_SAMPLE_CNT; i++)
    {
        if (HAL_ADC_Start(&ANGLE_ADC_HANDLE) != HAL_OK)
        {
            HAL_ADC_Stop(&ANGLE_ADC_HANDLE);
            return -1;
        }

        if (HAL_ADC_PollForConversion(&ANGLE_ADC_HANDLE, ANGLE_ADC_TIMEOUT_MS) != HAL_OK)
        {
            HAL_ADC_Stop(&ANGLE_ADC_HANDLE);
            return -1;
        }

        uint16_t val = (uint16_t)(HAL_ADC_GetValue(&ANGLE_ADC_HANDLE) & 0x0FFFU);
        sum += val;
        if (val < min_val)
        {
            min_val = val;
        }
        if (val > max_val)
        {
            max_val = val;
        }
    }

    HAL_ADC_Stop(&ANGLE_ADC_HANDLE);

    if (ANGLE_ADC_SAMPLE_CNT > 2U)
    {
        sum = sum - min_val - max_val;
        *adc_avg = (uint16_t)(sum / (ANGLE_ADC_SAMPLE_CNT - 2U));
    }
    else
    {
        *adc_avg = (uint16_t)(sum / ANGLE_ADC_SAMPLE_CNT);
    }

    return 0;
}

float hal_angle_adc_to_voltage(uint16_t adc_val)
{
    return ((float)adc_val * ANGLE_ADC_VREF) / ANGLE_ADC_MAX_COUNTS;
}

float hal_angle_adc_to_deg(uint16_t adc_val)
{
    float scale = (WDD35D4_ELECTRICAL_DEG / ANGLE_ADC_MAX_COUNTS) * WDD35D4_GAIN_CORR;
    return ((float)adc_val - ANGLE_ADC_CENTER_VAL) * scale * PENDULUM_ANGLE_SIGN;
}

uint8_t hal_angle_is_deadzone(uint16_t adc_val)
{
    return (adc_val <= ANGLE_ADC_DEAD_LOW || adc_val >= ANGLE_ADC_DEAD_HIGH) ? 1U : 0U;
}
