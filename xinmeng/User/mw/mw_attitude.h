#ifndef __MW_ATTITUDE_H__
#define __MW_ATTITUDE_H__

#include "common_typedef.h"

void mw_attitude_init(attitude_state_t *att);
int8_t mw_attitude_calibrate(attitude_state_t *att);

/* 5ms 周期角度读取与微分滤波更新, 返回 0 成功, 非 0 表示 ADC 读取异常 */
int8_t mw_attitude_update_5ms(attitude_state_t *att, const ctrl_params_t *params);

/* 获取当前未减 zero_angle_deg 之前的原始摆杆倾角 (deg), 供一键标定零点使用 */
float mw_attitude_get_raw_pendulum_deg(const attitude_state_t *att);

#endif /* __MW_ATTITUDE_H__ */
