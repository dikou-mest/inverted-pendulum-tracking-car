#ifndef __HAL_ENCODER_H__
#define __HAL_ENCODER_H__

#include "common_typedef.h"

void hal_encoder_init(void);
int16_t hal_encoder_get_left_delta(void);
int16_t hal_encoder_get_right_delta(void);
int16_t hal_encoder_get_pendulum_delta(void);
void hal_encoder_clear_all(void);

#endif /* __HAL_ENCODER_H__ */
