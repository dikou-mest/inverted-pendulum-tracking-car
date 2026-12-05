/**
 * @file    mw_pid.c
 * @brief   通用限幅位置式 PID 控制器实现
 */
#include "mw_pid.h"

/**
 * @brief 初始化 PID 控制器参数并清空运行状态
 * @param pid            PID 结构体指针
 * @param kp             比例增益
 * @param ki             积分增益
 * @param kd             微分增益
 * @param integral_limit 积分项绝对值上限（自动取非负值）
 * @param output_min     输出下限
 * @param output_max     输出上限
 */
void pid_init(pid_controller_t *pid,
              float kp, float ki, float kd,
              float integral_limit,
              float output_min, float output_max)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->target = 0.0f;
    pid->current = 0.0f;
    pid->error = 0.0f;
    pid->error_prev = 0.0f;
    pid->error_sum = 0.0f;
    pid->integral_limit = (integral_limit >= 0.0f) ? integral_limit : -integral_limit;
    pid->output = 0.0f;
    pid->output_min = output_min;
    pid->output_max = output_max;
}

/**
 * @brief 重置 PID 历史误差与积分累积，用于停机或切状态防积分冲击
 */
void pid_reset(pid_controller_t *pid)
{
    if (pid == NULL)
    {
        return;
    }
    pid->error = 0.0f;
    pid->error_prev = 0.0f;
    pid->error_sum = 0.0f;
    pid->output = 0.0f;
}

/**
 * @brief 动态更新比例/积分/微分参数（不清空当前积分状态）
 */
void pid_set_params(pid_controller_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

/**
 * @brief 执行单步位置式 PID 更新
 * @param pid     PID 结构体指针
 * @param target  期望目标值
 * @param current 当前测量反馈值
 * @return 经饱和限幅后的控制输出
 */
float pid_update(pid_controller_t *pid, float target, float current)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->target = target;
    pid->current = current;
    pid->error = target - current;

    /* 误差积分限幅，防止长时间大偏差导致积分风车（Windup） */
    pid->error_sum += pid->error;
    if (pid->error_sum > pid->integral_limit)
    {
        pid->error_sum = pid->integral_limit;
    }
    else if (pid->error_sum < -pid->integral_limit)
    {
        pid->error_sum = -pid->integral_limit;
    }

    /* 一阶后向差分求误差变化率 */
    float d_err = pid->error - pid->error_prev; /* 误差一阶差分 */
    pid->error_prev = pid->error;

    float out = pid->kp * pid->error + pid->ki * pid->error_sum + pid->kd * d_err; /* 未限幅 PID 原始输出 */
    if (out > pid->output_max)
    {
        out = pid->output_max;
    }
    else if (out < pid->output_min)
    {
        out = pid->output_min;
    }

    pid->output = out;
    return out;
}
