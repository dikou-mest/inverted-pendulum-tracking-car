/**
 * @file    hal_angle.h
 * @brief   轮趣 WDD35D4 摆杆角位移传感器驱动接口 (PA4 / ADC1_IN4)
 * @note    传感器内部为精密导电塑料电位器：两端接 3.3V 与 GND，中间滑动端接 PA4。
 */
#ifndef __HAL_ANGLE_H__
#define __HAL_ANGLE_H__

#include <stdint.h>

/**
 * @brief 对 CubeMX 已配置好的 ADC1 (PA4, 55.5 Cycles) 执行片上校准并验证初次采样
 * @return 0=成功, -1=ADC 校准或初次读取异常
 */
int8_t hal_angle_init(void);

/**
 * @brief 单周期连续采集多次并做“去最大/最小值平均”滤波，输出 12 位 ADC 原值 (0~4095)
 * @param adc_avg [out] 滤波后的平均 ADC 码值
 * @return 0=成功, -1=读取超时或空指针
 */
int8_t hal_angle_read_raw_avg(uint16_t *adc_avg);

/**
 * @brief 将 12 位 ADC 码值换算为模拟电压 (V)
 */
float hal_angle_adc_to_voltage(uint16_t adc_val);

/**
 * @brief 将 12 位 ADC 码值按 WDD35D4 有效电气行程 (345°) 换算为相对中点的机械角度 (deg)
 */
float hal_angle_adc_to_deg(uint16_t adc_val);

/**
 * @brief 检查当前 ADC 码值是否进入电位器首尾约 15° 的电气过渡死区
 * @return 1=处于死区边缘（禁止启动），0=处于正常线性行程内
 */
uint8_t hal_angle_is_deadzone(uint16_t adc_val);

#endif /* __HAL_ANGLE_H__ */
