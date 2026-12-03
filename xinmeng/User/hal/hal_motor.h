#ifndef __HAL_MOTOR_H__
#define __HAL_MOTOR_H__

#include "common_typedef.h"

void hal_motor_init(void);

/* duty 范围: -10000 ~ +10000 */
void hal_motor_set_duty(int32_t duty_left, int32_t duty_right);
void hal_motor_set_left(int32_t duty);
void hal_motor_set_right(int32_t duty);
void hal_motor_set_pendulum(int32_t duty);
void hal_motor_stop_all(void);

#endif /* __HAL_MOTOR_H__ */
