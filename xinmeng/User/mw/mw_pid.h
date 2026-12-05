/**
 * @file    mw_pid.h
 * @brief   通用限幅位置式 PID 控制器中间件接口声明
 */
#ifndef __MW_PID_H__
#define __MW_PID_H__

#include "common_typedef.h"

/**
 * @brief 初始化 PID 控制器参数、积分限幅及输出饱和上下限
 */
void pid_init(pid_controller_t *pid,
              float kp, float ki, float kd,
              float integral_limit,
              float output_min, float output_max);

/**
 * @brief 清零 PID 运行历史状态（误差、积分累积与输出）
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief 在线动态更新 Kp / Ki / Kd 增益系数
 */
void pid_set_params(pid_controller_t *pid, float kp, float ki, float kd);

/**
 * @brief 执行一次位置式 PID 计算（含积分抗饱和与输出限幅）
 */
float pid_update(pid_controller_t *pid, float target, float current);

#endif /* __MW_PID_H__ */
