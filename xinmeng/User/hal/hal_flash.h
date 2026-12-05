/**
 * @file    hal_flash.h
 * @brief   STM32F103VET6 片内 Flash 末页参数掉电存储接口 (0x0807F800)
 */
#ifndef __HAL_FLASH_H__
#define __HAL_FLASH_H__

#include "common_typedef.h"

/**
 * @brief 从片内 Flash 加载已保存的参数（自动校验魔数、版本号与校验和）
 * @return 1=加载成功并已覆盖 params; 0=无有效记录或校验失败
 */
uint8_t hal_flash_load_params(ctrl_params_t *params);

/**
 * @brief 擦除参数页并将当前 ctrl_params_t 写入 Flash 末页持久化
 * @return 1=写入成功; 0=擦除或编程失败
 */
uint8_t hal_flash_save_params(const ctrl_params_t *params);

#endif /* __HAL_FLASH_H__ */
