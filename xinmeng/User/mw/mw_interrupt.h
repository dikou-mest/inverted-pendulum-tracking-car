/**
 * @file    mw_interrupt.h
 * @brief   TIM6 5ms (200Hz) 高优先级控制节拍定时器与核心实时调度入口声明
 */
#ifndef __MW_INTERRUPT_H__
#define __MW_INTERRUPT_H__

#include "common_typedef.h"

/**
 * @brief 初始化并启动 TIM6 基本定时器 5ms 周期中断 (抢占优先级 2)
 */
void mw_interrupt_init(void);

/**
 * @brief 5ms 固定周期中断回调：依次完成按键扫描、角度采样、循迹采样与闭环控制
 */
void PIT_5ms_Callback(void);

#endif /* __MW_INTERRUPT_H__ */
