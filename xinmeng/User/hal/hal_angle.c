/**
 * @file    hal_angle.c
 * @brief   轮趣 WDD35D4 角位移传感器 HAL 驱动实现 (ADC1_IN4 / PA4)
 */
#include "hal_angle.h"
#include "adc.h"
#include "app_config.h"

/**
 * @brief 对 CubeMX 已配置的 ADC1 (PA4, 55.5 Cycles) 执行片上零点自校准并做初次采样子检
 */
int8_t hal_angle_init(void)
{
    /* 执行 F1 片上 ADC 偏移自校准 */
    if (HAL_ADCEx_Calibration_Start(&ANGLE_ADC_HANDLE) != HAL_OK)
    {
        return -1;
    }

    uint16_t test_adc = 0U; /* 初始化自检读取的临时 ADC 值 */
    return hal_angle_read_raw_avg(&test_adc);
}

/**
 * @brief 软件触发多次采样，去掉 1 个最大值和 1 个最小值后求平均
 * @note  循环内不关闭 ADC（仅在末尾调用一次 HAL_ADC_Stop），避免每次转换重复等待 t_STAB 启动稳定时间
 */
int8_t hal_angle_read_raw_avg(uint16_t *adc_avg)
{
    if (adc_avg == NULL)
    {
        return -1;
    }

    uint32_t sum = 0U;      /* 多次采样码值累加和 */
    uint16_t min_val = 4095U;/* 本轮采样最小值（用于去极值） */
    uint16_t max_val = 0U;   /* 本轮采样最大值（用于去极值） */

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

        uint16_t val = (uint16_t)(HAL_ADC_GetValue(&ANGLE_ADC_HANDLE) & 0x0FFFU); /* 单次 12 位转换结果 */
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

/**
 * @brief 将 12 位 ADC 码值换算为模拟电压 (V)
 */
float hal_angle_adc_to_voltage(uint16_t adc_val)
{
    return ((float)adc_val * ANGLE_ADC_VREF) / ANGLE_ADC_MAX_COUNTS;
}

/**
 * @brief 将 ADC 码值按线性比例换算为相对中点 2047.5 的机械角度 (deg)
 */
float hal_angle_adc_to_deg(uint16_t adc_val)
{
    float scale = (WDD35D4_ELECTRICAL_DEG / ANGLE_ADC_MAX_COUNTS) * WDD35D4_GAIN_CORR; /* 每 LSB 对应的角度刻度系数 */
    return ((float)adc_val - ANGLE_ADC_CENTER_VAL) * scale * PENDULUM_ANGLE_SIGN;
}

/**
 * @brief 判断采样值是否落在两端电气死区边缘 (接近 0V 或 3.3V)
 */
uint8_t hal_angle_is_deadzone(uint16_t adc_val)
{
    return (adc_val <= ANGLE_ADC_DEAD_LOW || adc_val >= ANGLE_ADC_DEAD_HIGH) ? 1U : 0U;
}
