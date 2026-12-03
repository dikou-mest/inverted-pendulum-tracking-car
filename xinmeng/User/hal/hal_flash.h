#ifndef __HAL_FLASH_H__
#define __HAL_FLASH_H__

#include "common_typedef.h"

uint8_t hal_flash_load_params(ctrl_params_t *params);
uint8_t hal_flash_save_params(const ctrl_params_t *params);

#endif /* __HAL_FLASH_H__ */
