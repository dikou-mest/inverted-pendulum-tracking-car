#ifndef __HAL_ANGLE_H__
#define __HAL_ANGLE_H__

#include <stdint.h>

/**
 * @brief 初始化 WDD35D4 角度传感器使用的 ADC1 通道并执行片上校准
 * @return 0=成功, -1=ADC 配置或校准异常
 */
int8_t hal_angle_init(void);

/**
 * @brief 读取单周期多次过采样并去极值平均后的 12 位 ADC 原值 (0~4095)
 * @param adc_avg 输出平均 ADC 码值
 * @return 0=成功, -1=读取超时或参数无效
 */
int8_t hal_angle_read_raw_avg(uint16_t *adc_avg);

/**
 * @brief 将 12 位 ADC 码值换算为模拟电压 (V)
 */
float hal_angle_adc_to_voltage(uint16_t adc_val);

/**
 * @brief 将 12 位 ADC 码值按 WDD35D4 有效电气转角换算为相对中点角度 (deg)
 */
float hal_angle_adc_to_deg(uint16_t adc_val);

/**
 * @brief 判断当前 ADC 码值是否进入电位器首尾电气死区边缘
 */
uint8_t hal_angle_is_deadzone(uint16_t adc_val);

#endif /* __HAL_ANGLE_H__ */
