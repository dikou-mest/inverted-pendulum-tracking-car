/**
 * @file    mw_interrupt.h
 * @brief   TIM6 5ms (200Hz) 控制节拍重配启动与实时调度入口声明
 */
#ifndef __MW_INTERRUPT_H__
#define __MW_INTERRUPT_H__

#include "common_typedef.h"

/**
 * @brief 将 CubeMX 初始化的 TIM6 调整为 5ms 周期与抢占优先级 2 并开启更新中断
 */
void mw_interrupt_init(void);

/**
 * @brief 5ms 固定周期中断任务：依次完成按键扫描、角度采样、循迹采样与闭环控制
 */
void PIT_5ms_Callback(void);

#endif /* __MW_INTERRUPT_H__ */
