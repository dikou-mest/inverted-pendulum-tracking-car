/**
 * @file    mw_pendulum_ctrl.c
 * @brief   倒立摆串级平衡控制 + 底盘差速循迹速度闭环 + 安全保护实现
 * @note    控制结构总览：
 *          1. 倒立摆通道 (串级控制，TIM1_CH3/PE13 驱动 + TIM8/PC6-PC7 编码器测速)：
 *             - 外环 (直立 PID + 位置 P): 倾角 θ + 积分 ∫θ + 角速度 ω + 水平臂位置 P -> 目标转速 target_cps；
 *             - 内环 (速度 PI): (target_cps - TIM8实测转速) -> 输出倒立摆电机 PWM (-10000~10000)。
 *          2. 底盘循迹通道 (RUN_MODE_TRACK 模式生效，RUN_MODE_BALANCE 下保持静止)：
 *             - 转向外环 (PD): 8路赛道偏差 line_error -> 左右轮差速偏移 turn_diff_mm_s；
 *             - 轮速内环 (前馈+PI): TIM2/TIM4 测速闭环输出左右轮 PWM。
 *          3. 安全与完赛判定：
 *             - |θ| > PENDULUM_FALL_ANGLE_DEG (38°) 立即切断所有电机转入 SYS_STATE_FALLEN；
 *             - 循迹模式下通过 >=4 个直角弯且里程达一圈目标 (或超过 3200mm 压终点横线) 自动完赛停车。
 */
#include "mw_pendulum_ctrl.h"
#include "app_config.h"
#include "hal_encoder.h"
#include "hal_motor.h"
#include "mw_detour.h"
#include <math.h>
#include <string.h>

static float s_angle_err_sum = 0.0f;     /* 外环倾角积分累积 */
static float s_vel_err_integral = 0.0f;  /* 倒立摆内环速度误差积分累积 */
static float s_wheel_err_sum_l = 0.0f;   /* 底盘左轮速度环积分累积 */
static float s_wheel_err_sum_r = 0.0f;   /* 底盘右轮速度环积分累积 */
static float s_prev_line_err = 0.0f;     /* 上一拍循迹偏差，用于转向 PD 的 D 项 */
static uint32_t s_last_corner_ms = 0U;   /* 上一次检测到直角弯的时间戳 (消抖冷却用) */
static uint16_t s_finish_brake_ms = 0U;  /* 完赛主动刹停剩余倒计时 (ms，>0 时底盘 0 速闭环减速) */
static uint16_t s_sharp_turn_ms = 0U;    /* 连续锐角开环单轮转弯剩余时长 (ms) */
static uint16_t s_sharp_turn_cd_ms = 0U; /* 锐角开环转弯结束后的冷却倒计时 (ms) */
static int8_t s_sharp_turn_dir = 0;      /* +1=左轮正转右轮反转, -1=左轮反转右轮正转 */

/**
 * @brief 浮点限幅工具函数
 */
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

/**
 * @brief 32 位整型限幅工具函数
 */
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

/**
 * @brief 初始化控制模块
 */
void mw_pendulum_ctrl_init(pendulum_ctrl_state_t *ctrl)
{
    mw_pendulum_ctrl_reset(ctrl);
}

/**
 * @brief 重置所有内部积分器、状态计时并清零硬件编码器与电机输出
 */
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
    s_finish_brake_ms = 0U;
    s_sharp_turn_ms = 0U;
    s_sharp_turn_cd_ms = 0U;
    s_sharp_turn_dir = 0;
    mw_detour_reset();
    hal_encoder_clear_all();
    hal_motor_stop_all();
}

/**
 * @brief 单轮速度前馈 + PI 闭环控制器
 * @param target_mm_s 目标轮速 (mm/s)
 * @param actual_mm_s 实测轮速 (mm/s)
 * @param err_sum     对应轮子的积分状态指针
 * @return 经安全限幅的 PWM 占空比 (-MOTOR_PWM_SAFE_MAX ~ +MOTOR_PWM_SAFE_MAX)
 */
static int32_t compute_wheel_pi(float target_mm_s, float actual_mm_s, float *err_sum)
{
    /* 静止死区清理：目标与实测速度极小时清积分并输出 0，避免静止嗡鸣 */
    if (fabsf(target_mm_s) < 1.0f && fabsf(actual_mm_s) < 5.0f)
    {
        *err_sum = 0.0f;
        return 0;
    }
    float err = target_mm_s - actual_mm_s; /* 轮速误差 (mm/s) */
    *err_sum = clamp_f(*err_sum + err, -3000.0f, 3000.0f);
    float pwm_f = target_mm_s * CHASSIS_WHEEL_FF_GAIN +
                  CHASSIS_WHEEL_KP * err +
                  CHASSIS_WHEEL_KI * (*err_sum); /* 前馈 + PI 合成的浮点 PWM */
    return (int32_t)clamp_f(pwm_f, -(float)MOTOR_PWM_SAFE_MAX, (float)MOTOR_PWM_SAFE_MAX);
}

/**
 * @brief 5ms 固定周期闭环控制步进函数
 */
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

    /* 1. 无论是否发车，均持续读取三路正交编码器以刷新轮速与摆杆电机速度观测值 */
    int16_t dl = hal_encoder_get_left_delta();     /* 本拍左轮编码器脉冲增量 */
    int16_t dr = hal_encoder_get_right_delta();    /* 本拍右轮编码器脉冲增量 */
    int16_t dp = hal_encoder_get_pendulum_delta(); /* 本拍倒立摆电机脉冲增量 */
    ctrl->encoder_cnt_l = dl;
    ctrl->encoder_cnt_r = dr;
    ctrl->encoder_cnt_p = dp;
    ctrl->pendulum_pos_cnt += (int32_t)dp;

    const float mm_per_cnt = (M_PI * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_REV; /* 单个编码器脉冲对应的轮面线位移 (mm/cnt) */
    float raw_vl = ((float)dl * mm_per_cnt) / CTRL_DT_S; /* 未滤波左轮瞬时线速度 (mm/s) */
    float raw_vr = ((float)dr * mm_per_cnt) / CTRL_DT_S; /* 未滤波右轮瞬时线速度 (mm/s) */
    float raw_vp = (float)dp / CTRL_DT_S;                 /* 未滤波倒立摆电机瞬时转速 (counts/s) */

    const float alpha = WHEEL_SPEED_FILTER_ALPHA; /* 车轮速度一阶低通权重 */
    ctrl->wheel_speed_l = alpha * raw_vl + (1.0f - alpha) * ctrl->wheel_speed_l;
    ctrl->wheel_speed_r = alpha * raw_vr + (1.0f - alpha) * ctrl->wheel_speed_r;
    ctrl->pendulum_speed_cps = PENDULUM_SPEED_FILTER_ALPHA * raw_vp +
                               (1.0f - PENDULUM_SPEED_FILTER_ALPHA) * ctrl->pendulum_speed_cps;
    ctrl->forward_speed = 0.5f * (ctrl->wheel_speed_l + ctrl->wheel_speed_r);

    /* 非运行态下：强制关断三路电机输出并重置积分器，避免待机时积分漂移 */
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
        ctrl->angle_err_sum = 0.0f;
        ctrl->vel_err_integral = 0.0f;
        ctrl->pos_zero_bias_deg = 0.0f;
        s_angle_err_sum = 0.0f;
        s_vel_err_integral = 0.0f;
        s_wheel_err_sum_l = 0.0f;
        s_wheel_err_sum_r = 0.0f;
        s_prev_line_err = trk->line_error;
        s_finish_brake_ms = 0U;
        s_sharp_turn_ms = 0U;
        s_sharp_turn_cd_ms = 0U;
        s_sharp_turn_dir = 0;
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

    /* 3. 累计发车计时、行进里程及正方形一圈完赛判定（仅循迹模式启用） */
    float dl_mm = (float)dl * mm_per_cnt; /* 本拍左轮前进位移 (mm) */
    float dr_mm = (float)dr * mm_per_cnt; /* 本拍右轮前进位移 (mm) */
    ctrl->run_time_ms += CTRL_PERIOD_MS;
    ctrl->odom_distance_mm += 0.5f * (dl_mm + dr_mm);

    if (sys->run_mode == RUN_MODE_TRACK)
    {
        if (s_finish_brake_ms > 0U)
        {
            /* 完赛主动刹停倒计时：到期后切断全部三路电机并切入 FINISHED */
            if (s_finish_brake_ms > CTRL_PERIOD_MS)
            {
                s_finish_brake_ms -= CTRL_PERIOD_MS;
            }
            else
            {
                s_finish_brake_ms = 0U;
                hal_motor_stop_all();
                ctrl->motor_pwm_l = 0;
                ctrl->motor_pwm_r = 0;
                ctrl->motor_pwm_p = 0;
                sys->state = SYS_STATE_FINISHED;
                return;
            }
        }
        else
        {
            uint8_t detour_busy = mw_detour_busy(); /* 1=纸前停车等待或绕行占用中（屏蔽直角弯/完赛判定） */

            if (!detour_busy && trk->corner_dir != 0U &&
                (ctrl->run_time_ms - s_last_corner_ms) >= CORNER_COOLDOWN_MS)
            {
                s_last_corner_ms = ctrl->run_time_ms;
                ctrl->corner_count++;
            }

            /* 唯一完赛停车条件：扣除绕行多余里程后的有效里程到达固定阈值 params->lap_distance_mm */
            float eff_odom = ctrl->odom_distance_mm - mw_detour_lap_extra_mm();
            if (!detour_busy && eff_odom >= params->lap_distance_mm)
            {
                if (LAP_FINISH_BRAKE_MS > 0U)
                {
                    s_finish_brake_ms = LAP_FINISH_BRAKE_MS;
                }
                else
                {
                    hal_motor_stop_all();
                    ctrl->motor_pwm_l = 0;
                    ctrl->motor_pwm_r = 0;
                    ctrl->motor_pwm_p = 0;
                    sys->state = SYS_STATE_FINISHED;
                    return;
                }
            }
        }
    }

    /* 4. 串级外环 (5ms)：摆杆倾角 PID（含位置-倾角耦合积分）+ 水平臂位置 P -> 输出电机目标转速 (counts/s)
     *    物理含义：
     *    - 当摆杆前倾 (angle > 0) 时，给出正目标转速使其朝同方向加速追赶产生反向惯性矩扶正；
     *    - 倾角积分项保证静差下仍能提供持续角加速度；
     *    - arm_pos_kp > 0 且 arm_pos_zero_k > 0 时，将限幅后的位置偏置叠加进积分误差，使摆臂稳态停驻并自动吸收未知零点偏移。 */
    float pos_zero_bias_deg = 0.0f;
    if (params->arm_pos_kp > 0.0f && params->arm_pos_zero_k > 0.0f)
    {
        pos_zero_bias_deg = clamp_f(params->arm_pos_zero_k * (float)ctrl->pendulum_pos_cnt,
                                    -PENDULUM_POS_ZERO_MAX_DEG,
                                    PENDULUM_POS_ZERO_MAX_DEG);
    }
    float angle_int_err = att->pendulum_angle_deg + pos_zero_bias_deg;
    float cand_angle_sum = clamp_f(s_angle_err_sum + angle_int_err,
                                   -PENDULUM_ANGLE_INT_MAX, PENDULUM_ANGLE_INT_MAX);
    float base_target_cps = params->upright_kp * att->pendulum_angle_deg +
                            params->upright_kd * att->pendulum_gyro_dps +
                            params->arm_pos_kp * (float)ctrl->pendulum_pos_cnt;
    float target_cps_raw = base_target_cps + params->upright_ki * cand_angle_sum;
    if ((target_cps_raw > PENDULUM_MAX_TARGET_CPS && angle_int_err > 0.0f) ||
        (target_cps_raw < -PENDULUM_MAX_TARGET_CPS && angle_int_err < 0.0f))
    {
        target_cps_raw = base_target_cps + params->upright_ki * s_angle_err_sum;
    }
    else
    {
        s_angle_err_sum = cand_angle_sum;
    }
    ctrl->pos_zero_bias_deg = pos_zero_bias_deg;
    ctrl->angle_err_sum = s_angle_err_sum;

    float target_cps = clamp_f(target_cps_raw, -PENDULUM_MAX_TARGET_CPS, PENDULUM_MAX_TARGET_CPS); /* 外环输出的目标电机转速 (counts/s) */
    ctrl->pendulum_target_cps = target_cps;
    ctrl->upright_pwm = (int32_t)target_cps;

    /* 5. 串级内环 (5ms)：TIM8 编码器转速闭环 PI (条件抗饱和) -> 驱动倒立摆电机 PWM */
    float vel_err = target_cps - ctrl->pendulum_speed_cps; /* 内环转速误差 (counts/s) */
    float cand_vel_int = clamp_f(s_vel_err_integral + vel_err,
                                 -PENDULUM_VEL_INT_MAX, PENDULUM_VEL_INT_MAX);
    float vel_pwm_f = params->velocity_kp * vel_err +
                      params->velocity_ki * cand_vel_int; /* 内环 PI 算出的浮点 PWM */
    if ((vel_pwm_f > (float)MOTOR_PWM_SAFE_MAX && vel_err > 0.0f) ||
        (vel_pwm_f < -(float)MOTOR_PWM_SAFE_MAX && vel_err < 0.0f))
    {
        vel_pwm_f = params->velocity_kp * vel_err +
                    params->velocity_ki * s_vel_err_integral;
    }
    else
    {
        s_vel_err_integral = cand_vel_int;
    }
    ctrl->vel_err_integral = s_vel_err_integral;

    int32_t pwm_p = clamp_i32((int32_t)vel_pwm_f, -MOTOR_PWM_SAFE_MAX, MOTOR_PWM_SAFE_MAX); /* 限幅后的倒立摆 PWM */
    ctrl->velocity_pwm = pwm_p;
    ctrl->motor_pwm_p = pwm_p;
    hal_motor_set_pendulum(pwm_p);

    /* 6. 底盘左右轮驱动 (A/B + TIM2/TIM4)：纯平衡模式原地锁零；循迹模式执行差速+速度闭环，
     *    若视觉数字绕行状态机接管（mw_detour），则由其输出左右轮目标速度覆盖循迹 PD */
    if (sys->run_mode == RUN_MODE_BALANCE)
    {
        ctrl->turn_pwm = 0;
        ctrl->motor_pwm_l = 0;
        ctrl->motor_pwm_r = 0;
        s_wheel_err_sum_l = 0.0f;
        s_wheel_err_sum_r = 0.0f;
        s_prev_line_err = trk->line_error;
        hal_motor_set_duty(0, 0);
    }
    else
    {
        float target_vl; /* 左轮目标线速度 (mm/s) */
        float target_vr; /* 右轮目标线速度 (mm/s) */

        if (s_finish_brake_ms > 0U)
        {
            /* 完赛主动刹停阶段：底盘目标速度置零，借助轮速 PI 快速停稳 */
            target_vl = 0.0f;
            target_vr = 0.0f;
            ctrl->turn_pwm = 0;
            s_sharp_turn_ms = 0U;
            s_prev_line_err = trk->line_error;
        }
        else if (s_sharp_turn_ms > 0U)
        {
            /* 连续锐角开环自转执行中：一轮 +220mm/s 正转，另一轮 -180mm/s 反转 */
            if (s_sharp_turn_dir > 0)
            {
                target_vl = SHARP_TURN_FWD_SPEED_MM_S;
                target_vr = -SHARP_TURN_REV_SPEED_MM_S;
            }
            else
            {
                target_vl = -SHARP_TURN_REV_SPEED_MM_S;
                target_vr = SHARP_TURN_FWD_SPEED_MM_S;
            }
            ctrl->turn_pwm = (int32_t)(target_vl - target_vr);
            s_prev_line_err = trk->line_error;

            if (s_sharp_turn_ms > CTRL_PERIOD_MS)
            {
                s_sharp_turn_ms -= CTRL_PERIOD_MS;
            }
            else
            {
                s_sharp_turn_ms = 0U;
                s_sharp_turn_cd_ms = SHARP_TURN_COOLDOWN_MS;
            }
        }
        else if (mw_detour_step(dl_mm, dr_mm, CTRL_DT_S, trk, &target_vl, &target_vr))
        {
            /* 绕行状态机接管：记录当前偏差用于回线后 PD 的无扰切换 */
            ctrl->turn_pwm = (int32_t)(target_vl - target_vr);
            s_prev_line_err = trk->line_error;
        }
        else
        {
            if (s_sharp_turn_cd_ms > CTRL_PERIOD_MS)
            {
                s_sharp_turn_cd_ms -= CTRL_PERIOD_MS;
            }
            else
            {
                s_sharp_turn_cd_ms = 0U;
            }

            /* 锐角/急弯开环触发检测：非横线、中间 4 路压线 <= 3 且单侧最外路压线 */
            uint8_t mid_cnt = ((trk->bits >> 5U) & 1U) + ((trk->bits >> 4U) & 1U) +
                              ((trk->bits >> 3U) & 1U) + ((trk->bits >> 2U) & 1U);
            uint8_t left_edge = ((trk->bits & 0x80U) != 0U && (trk->bits & 0x01U) == 0U) ? 1U : 0U;
            uint8_t right_edge = ((trk->bits & 0x01U) != 0U && (trk->bits & 0x80U) == 0U) ? 1U : 0U;

            if (SHARP_TURN_TIME_MS > 0U && s_sharp_turn_cd_ms == 0U &&
                !trk->cross_line && mid_cnt <= 3U && (left_edge || right_edge))
            {
                /* 自动跟随当前转向环极性 (TURN_OUTPUT_SIGN * turn_kp)，确保单轮转向与正常循迹同向 */
                float err_sign = left_edge ? -1.0f : 1.0f;
                float kp_sign = (params->turn_kp < 0.0f) ? -1.0f : 1.0f;
                float dir_val = TURN_OUTPUT_SIGN * kp_sign * err_sign;
                s_sharp_turn_dir = (dir_val >= 0.0f) ? 1 : -1;
                s_sharp_turn_ms = (SHARP_TURN_TIME_MS > CTRL_PERIOD_MS)
                                      ? (uint16_t)(SHARP_TURN_TIME_MS - CTRL_PERIOD_MS)
                                      : 0U;
                if (s_sharp_turn_ms == 0U)
                {
                    s_sharp_turn_cd_ms = SHARP_TURN_COOLDOWN_MS;
                }
                if (s_sharp_turn_dir > 0)
                {
                    target_vl = SHARP_TURN_FWD_SPEED_MM_S;
                    target_vr = -SHARP_TURN_REV_SPEED_MM_S;
                }
                else
                {
                    target_vl = -SHARP_TURN_REV_SPEED_MM_S;
                    target_vr = SHARP_TURN_FWD_SPEED_MM_S;
                }
                ctrl->turn_pwm = (int32_t)(target_vl - target_vr);
                s_prev_line_err = trk->line_error;
            }
            else
            {
                float d_line = trk->line_error - s_prev_line_err; /* 赛道偏差一阶差分 */
                s_prev_line_err = trk->line_error;
                float turn_diff_mm_s = TURN_OUTPUT_SIGN * (params->turn_kp * trk->line_error +
                                                           params->turn_kd * d_line); /* 左右轮差速转向偏移 (mm/s) */
                ctrl->turn_pwm = (int32_t)turn_diff_mm_s;

                /* 差速分配：左轮基准 + turn_diff，右轮基准 - turn_diff（若极性反改 TURN_OUTPUT_SIGN） */
                target_vl = params->base_speed_mm_s + turn_diff_mm_s; /* 左轮目标线速度 (mm/s) */
                target_vr = params->base_speed_mm_s - turn_diff_mm_s; /* 右轮目标线速度 (mm/s) */
            }
        }

        int32_t pwm_l = compute_wheel_pi(target_vl, ctrl->wheel_speed_l, &s_wheel_err_sum_l); /* 左轮限幅 PWM */
        int32_t pwm_r = compute_wheel_pi(target_vr, ctrl->wheel_speed_r, &s_wheel_err_sum_r); /* 右轮限幅 PWM */

        ctrl->motor_pwm_l = pwm_l;
        ctrl->motor_pwm_r = pwm_r;
        hal_motor_set_duty(pwm_l, pwm_r);
    }
}
