#include "mw_pid.h"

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

float pid_update(pid_controller_t *pid, float target, float current)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->target = target;
    pid->current = current;
    pid->error = target - current;

    pid->error_sum += pid->error;
    if (pid->error_sum > pid->integral_limit)
    {
        pid->error_sum = pid->integral_limit;
    }
    else if (pid->error_sum < -pid->integral_limit)
    {
        pid->error_sum = -pid->integral_limit;
    }

    float d_err = pid->error - pid->error_prev;
    pid->error_prev = pid->error;

    float out = pid->kp * pid->error + pid->ki * pid->error_sum + pid->kd * d_err;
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
