/**
 * @file    mw_attitude.c
 * @brief   WDD35D4 摆杆角度滤波、零点扣减与差分角速度估算实现
 * @note    电位器仅直接输出角度，不含原生角速度：
 *          1. 先对过采样均值转换的角度做轻度一阶低通滤波 (ANGLE_LPF_ALPHA)；
 *          2. 用固定 5ms 步长求相邻拍角度差分，再经 GYRO_LPF_ALPHA 低通抑制高频微分毛刺；
 *          3. 最终扣除机械竖直零点偏移 zero_angle_deg 得到有效平衡偏差角。
 */
#include "mw_attitude.h"
#include "app_config.h"
#include "hal_angle.h"
#include <string.h>

static float s_raw_deg = 0.0f;       /* 经轻度低通后的未归零原始机械角 (deg) */
static float s_prev_deg = 0.0f;      /* 上一 5ms 周期的角度值，用于差分求角速度 */
static float s_rate_dps = 0.0f;      /* 滤波后的摆杆角速度 (deg/s) */
static uint8_t s_angle_inited = 0U;  /* 首帧初始化标志，防止开机第一拍产生假角速度尖峰 */

/**
 * @brief 将角度规范化折叠到 [-180°, +180°] 区间
 */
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

/**
 * @brief 初始化角度解算内部状态
 */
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

/**
 * @brief 上电快速采样建立滤波初值，验证 PA4 ADC 通道可用
 * @note  本函数故意不修改 params->zero_angle_deg，从而保留用户存在 Flash 里的竖直零点
 */
int8_t mw_attitude_calibrate(attitude_state_t *att)
{
    const uint16_t sample_cnt = 20U; /* 上电初检采样总次数 */
    uint32_t adc_sum = 0U;           /* 有效采样 ADC 累加和 */
    uint16_t ok_cnt = 0U;            /* 成功读到的采样次数 */

    for (uint16_t i = 0U; i < sample_cnt; i++)
    {
        uint16_t adc_val = 0U; /* 单次均值 ADC 读取结果 */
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

    uint16_t adc_mean = (uint16_t)(adc_sum / ok_cnt); /* 初始基准均值 ADC */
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

/**
 * @brief 固定 5ms 周期采集并更新角度/角速度输出
 */
int8_t mw_attitude_update_5ms(attitude_state_t *att, const ctrl_params_t *params)
{
    if (att == NULL || params == NULL)
    {
        return -1;
    }

    uint16_t adc_avg = 0U; /* 本周期去极值平均后的 12 位 ADC 值 */
    if (hal_angle_read_raw_avg(&adc_avg) != 0)
    {
        return -1;
    }

    float raw_deg_instant = hal_angle_adc_to_deg(adc_avg); /* 当前瞬间未滤波的机械角 (deg) */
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
        /* 一阶低通滤除电刷接触及电机开关带来的高频毛刺 */
        s_raw_deg = ANGLE_LPF_ALPHA * raw_deg_instant + (1.0f - ANGLE_LPF_ALPHA) * s_raw_deg;

        /* 固定步长差分 (除以 0.005s) 得到瞬时角速度，再经低通供直立环 D 项使用 */
        float inst_rate_dps = (s_raw_deg - s_prev_deg) / CTRL_DT_S; /* 瞬时差分角速度 (deg/s) */
        s_prev_deg = s_raw_deg;
        s_rate_dps = GYRO_LPF_ALPHA * inst_rate_dps + (1.0f - GYRO_LPF_ALPHA) * s_rate_dps;
    }

    att->raw_angle_deg = s_raw_deg;
    att->pendulum_angle_deg = wrap_deg_180(s_raw_deg - params->zero_angle_deg);
    att->pendulum_gyro_dps = s_rate_dps;

    return 0;
}

/**
 * @brief 返回扣减零点偏移前的原始角度 (deg)，用于一键零点标定
 */
float mw_attitude_get_raw_pendulum_deg(const attitude_state_t *att)
{
    if (att == NULL)
    {
        return 0.0f;
    }
    return s_raw_deg;
}
