#include "mw_pendulum_ctrl.h"
#include "app_config.h"
#include "hal_encoder.h"
#include "hal_motor.h"
#include <math.h>
#include <string.h>

static float s_angle_err_sum = 0.0f;
static float s_vel_err_integral = 0.0f;
static float s_wheel_err_sum_l = 0.0f;
static float s_wheel_err_sum_r = 0.0f;
static float s_prev_line_err = 0.0f;
static uint32_t s_last_corner_ms = 0U;

static float clamp_f(float val, float min_v, float max_v)
{
    if (val > max_v)
    {
        return max_v;
    }
    if (val < min_v)
    {
        return min_v;
    }
    return val;
}

static int32_t clamp_i32(int32_t val, int32_t min_v, int32_t max_v)
{
    if (val > max_v)
    {
        return max_v;
    }
    if (val < min_v)
    {
        return min_v;
    }
    return val;
}

void mw_pendulum_ctrl_init(pendulum_ctrl_state_t *ctrl)
{
    mw_pendulum_ctrl_reset(ctrl);
}

void mw_pendulum_ctrl_reset(pendulum_ctrl_state_t *ctrl)
{
    if (ctrl)
    {
        memset(ctrl, 0, sizeof(*ctrl));
    }
    s_angle_err_sum = 0.0f;
    s_vel_err_integral = 0.0f;
    s_wheel_err_sum_l = 0.0f;
    s_wheel_err_sum_r = 0.0f;
    s_prev_line_err = 0.0f;
    s_last_corner_ms = 0U;
    hal_encoder_clear_all();
    hal_motor_stop_all();
}

static int32_t compute_wheel_pi(float target_mm_s, float actual_mm_s, float *err_sum)
{
    if (fabsf(target_mm_s) < 1.0f && fabsf(actual_mm_s) < 5.0f)
    {
        *err_sum = 0.0f;
        return 0;
    }
    float err = target_mm_s - actual_mm_s;
    *err_sum = clamp_f(*err_sum + err, -3000.0f, 3000.0f);
    float pwm_f = target_mm_s * CHASSIS_WHEEL_FF_GAIN +
                  CHASSIS_WHEEL_KP * err +
                  CHASSIS_WHEEL_KI * (*err_sum);
    return (int32_t)clamp_f(pwm_f, -(float)MOTOR_PWM_SAFE_MAX, (float)MOTOR_PWM_SAFE_MAX);
}

void mw_pendulum_ctrl_step_5ms(system_status_t *sys,
                               const ctrl_params_t *params,
                               const attitude_state_t *att,
                               const track_state_t *trk,
                               pendulum_ctrl_state_t *ctrl)
{
    if (sys == NULL || params == NULL || att == NULL || trk == NULL || ctrl == NULL)
    {
        return;
    }

    /* 1. 读取三路编码器：TIM2(左轮), TIM4(右轮), TIM8(倒立摆电机) */
    int16_t dl = hal_encoder_get_left_delta();
    int16_t dr = hal_encoder_get_right_delta();
    int16_t dp = hal_encoder_get_pendulum_delta();
    ctrl->encoder_cnt_l = dl;
    ctrl->encoder_cnt_r = dr;
    ctrl->encoder_cnt_p = dp;
    ctrl->pendulum_pos_cnt += (int32_t)dp;

    const float mm_per_cnt = (M_PI * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_REV;
    float raw_vl = ((float)dl * mm_per_cnt) / CTRL_DT_S;
    float raw_vr = ((float)dr * mm_per_cnt) / CTRL_DT_S;
    float raw_vp = (float)dp / CTRL_DT_S;

    const float alpha = WHEEL_SPEED_FILTER_ALPHA;
    ctrl->wheel_speed_l = alpha * raw_vl + (1.0f - alpha) * ctrl->wheel_speed_l;
    ctrl->wheel_speed_r = alpha * raw_vr + (1.0f - alpha) * ctrl->wheel_speed_r;
    ctrl->pendulum_speed_cps = PENDULUM_SPEED_FILTER_ALPHA * raw_vp +
                               (1.0f - PENDULUM_SPEED_FILTER_ALPHA) * ctrl->pendulum_speed_cps;
    ctrl->forward_speed = 0.5f * (ctrl->wheel_speed_l + ctrl->wheel_speed_r);

    if (sys->state != SYS_STATE_RUNNING)
    {
        hal_motor_stop_all();
        ctrl->pendulum_target_cps = 0.0f;
        ctrl->upright_pwm = 0;
        ctrl->velocity_pwm = 0;
        ctrl->turn_pwm = 0;
        ctrl->motor_pwm_l = 0;
        ctrl->motor_pwm_r = 0;
        ctrl->motor_pwm_p = 0;
        s_angle_err_sum = 0.0f;
        s_vel_err_integral = 0.0f;
        s_wheel_err_sum_l = 0.0f;
        s_wheel_err_sum_r = 0.0f;
        s_prev_line_err = trk->line_error;
        return;
    }

    /* 2. 摆杆倾角安全保护：超限判定倾倒并立即停止所有电机 */
    if (fabsf(att->pendulum_angle_deg) > PENDULUM_FALL_ANGLE_DEG)
    {
        hal_motor_stop_all();
        ctrl->motor_pwm_l = 0;
        ctrl->motor_pwm_r = 0;
        ctrl->motor_pwm_p = 0;
        sys->state = SYS_STATE_FALLEN;
        return;
    }

    /* 3. 累计里程与正方形直角弯/一圈自动停车判定（纯平衡模式下禁用计圈与自动停车） */
    ctrl->run_time_ms += CTRL_PERIOD_MS;
    ctrl->odom_distance_mm += 0.5f * ((float)dl + (float)dr) * mm_per_cnt;

    if (sys->run_mode == RUN_MODE_TRACK)
    {
        if (trk->corner_dir != 0U &&
            (ctrl->run_time_ms - s_last_corner_ms) >= CORNER_COOLDOWN_MS)
        {
            s_last_corner_ms = ctrl->run_time_ms;
            ctrl->corner_count++;
        }

        uint8_t lap_done_by_odom = (ctrl->odom_distance_mm >= params->lap_distance_mm &&
                                    ctrl->corner_count >= LAP_MIN_CORNERS) ? 1U : 0U;
        uint8_t lap_done_by_cross = (ctrl->odom_distance_mm >= LAP_FINISH_BY_CROSS_MIN_MM &&
                                     trk->cross_line) ? 1U : 0U;
        if (lap_done_by_odom || lap_done_by_cross)
        {
            hal_motor_stop_all();
            ctrl->motor_pwm_l = 0;
            ctrl->motor_pwm_r = 0;
            ctrl->motor_pwm_p = 0;
            sys->state = SYS_STATE_FINISHED;
            return;
        }
    }

    /* 4. 串级外环 (5ms)：摆杆倾角 PID + 水平臂位置 P -> 输出目标转速 (counts/s)
     * 物理关系：角加速度与力矩成正比，对倾角引入积分项使静态微倾产生持续加速；
     *           当臂偏离零点 > 0 时，叠加 +arm_pos_kp*pos 使臂先微前冲诱发反向倾角，再回中 */
    s_angle_err_sum = clamp_f(s_angle_err_sum + att->pendulum_angle_deg,
                              -PENDULUM_ANGLE_INT_MAX, PENDULUM_ANGLE_INT_MAX);

    float target_cps = params->upright_kp * att->pendulum_angle_deg +
                       params->upright_ki * s_angle_err_sum +
                       params->upright_kd * att->pendulum_gyro_dps +
                       params->arm_pos_kp * (float)ctrl->pendulum_pos_cnt;
    target_cps = clamp_f(target_cps, -PENDULUM_MAX_TARGET_CPS, PENDULUM_MAX_TARGET_CPS);
    ctrl->pendulum_target_cps = target_cps;
    ctrl->upright_pwm = (int32_t)target_cps;

    /* 5. 串级内环 (5ms)：TIM8 编码器电机转速闭环 PI -> 输出 PWM */
    float vel_err = target_cps - ctrl->pendulum_speed_cps;
    s_vel_err_integral = clamp_f(s_vel_err_integral + vel_err,
                                 -PENDULUM_VEL_INT_MAX, PENDULUM_VEL_INT_MAX);
    float vel_pwm_f = params->velocity_kp * vel_err +
                      params->velocity_ki * s_vel_err_integral;

    int32_t pwm_p = clamp_i32((int32_t)vel_pwm_f, -MOTOR_PWM_SAFE_MAX, MOTOR_PWM_SAFE_MAX);
    ctrl->velocity_pwm = pwm_p;
    ctrl->motor_pwm_p = pwm_p;
    hal_motor_set_pendulum(pwm_p);

    /* 6. 底盘左右轮 (A/B + TIM2/TIM4)：纯平衡模式原地静止，循迹模式走速度+差速循迹闭环 */
    float d_line = trk->line_error - s_prev_line_err;
    s_prev_line_err = trk->line_error;

    if (sys->run_mode == RUN_MODE_BALANCE)
    {
        ctrl->turn_pwm = 0;
        ctrl->motor_pwm_l = 0;
        ctrl->motor_pwm_r = 0;
        s_wheel_err_sum_l = 0.0f;
        s_wheel_err_sum_r = 0.0f;
        hal_motor_set_duty(0, 0);
    }
    else
    {
        float turn_diff_mm_s = TURN_OUTPUT_SIGN * (params->turn_kp * trk->line_error +
                                                   params->turn_kd * d_line);
        ctrl->turn_pwm = (int32_t)turn_diff_mm_s;

        float target_vl = params->base_speed_mm_s + turn_diff_mm_s;
        float target_vr = params->base_speed_mm_s - turn_diff_mm_s;

        int32_t pwm_l = compute_wheel_pi(target_vl, ctrl->wheel_speed_l, &s_wheel_err_sum_l);
        int32_t pwm_r = compute_wheel_pi(target_vr, ctrl->wheel_speed_r, &s_wheel_err_sum_r);

        ctrl->motor_pwm_l = pwm_l;
        ctrl->motor_pwm_r = pwm_r;
        hal_motor_set_duty(pwm_l, pwm_r);
    }
}
