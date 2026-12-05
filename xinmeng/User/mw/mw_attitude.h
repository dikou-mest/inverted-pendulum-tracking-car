/**
 * @file    mw_attitude.h
 * @brief   摆杆角度与角速度解算中间件接口（基于 WDD35D4 角位移传感器）
 */
#ifndef __MW_ATTITUDE_H__
#define __MW_ATTITUDE_H__

#include "common_typedef.h"

/**
 * @brief 清零内部角度状态与滤波缓存
 */
void mw_attitude_init(attitude_state_t *att);

/**
 * @brief 上电连续采样 ADC 以建立无毛刺初始角基准（不覆盖 Flash 保存的 zero_angle_deg）
 * @return 0=成功, -1=有效采样次数不足（ADC 读取异常）
 */
int8_t mw_attitude_calibrate(attitude_state_t *att);

/**
 * @brief 固定 5ms 周期更新：读取 WDD35D4 均值、一阶滤波平滑并差分估算角速度
 * @return 0=成功, -1=ADC 读取失败
 */
int8_t mw_attitude_update_5ms(attitude_state_t *att, const ctrl_params_t *params);

/**
 * @brief 获取未扣除 zero_angle_deg 前的原始机械倾角 (deg)，供 KEY3 一键标定零点使用
 */
float mw_attitude_get_raw_pendulum_deg(const attitude_state_t *att);

#endif /* __MW_ATTITUDE_H__ */
