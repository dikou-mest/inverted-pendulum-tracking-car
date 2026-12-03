#ifndef __MW_PID_H__
#define __MW_PID_H__

#include "common_typedef.h"

void pid_init(pid_controller_t *pid,
              float kp, float ki, float kd,
              float integral_limit,
              float output_min, float output_max);

void pid_reset(pid_controller_t *pid);
void pid_set_params(pid_controller_t *pid, float kp, float ki, float kd);
float pid_update(pid_controller_t *pid, float target, float current);

#endif /* __MW_PID_H__ */
