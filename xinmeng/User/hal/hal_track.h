/**
 * @file    hal_track.h
 * @brief   8 路数字灰度循迹传感器采集与赛道特征（偏差/直角/起终点横线）识别接口
 */
#ifndef __HAL_TRACK_H__
#define __HAL_TRACK_H__

#include "common_typedef.h"

/**
 * @brief 初始化 8 路循迹 GPIO 输入端口
 */
void hal_track_init(void);

/**
 * @brief 读取 8 路数字传感器的当前状态，并计算加权偏差、丢线保持、直角弯及横线标志
 */
void hal_track_update(track_state_t *out);

#endif /* __HAL_TRACK_H__ */
