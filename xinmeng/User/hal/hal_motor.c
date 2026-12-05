/**
 * @file    hal_motor.c
 * @brief   TB6612FNG 三路直流有刷电机 PWM 与方向控制驱动实现
 * @note    逻辑占空比统一标定为 [-10000, +10000]，在底层按 MOTOR_PWM_ARR (7199) 映射为 10kHz PWM：
 *          - 正值 -> IN1=1, IN2=0 (正转)；
 *          - 负值 -> IN1=0, IN2=1 (反转)；
 *          - 零值 -> IN1=0, IN2=0, CCR=0 (滑行停机)。
 */
#include "hal_motor.h"
#include "app_config.h"
#include "tim.h"

typedef struct
{
    TIM_HandleTypeDef *htim; /* PWM 输出定时器句柄 */
    uint32_t channel;        /* 定时器输出通道 */
    GPIO_TypeDef *in1_port;  /* 方向控制 IN1 端口 */
    uint16_t in1_pin;        /* 方向控制 IN1 引脚 */
    GPIO_TypeDef *in2_port;  /* 方向控制 IN2 端口 */
    uint16_t in2_pin;        /* 方向控制 IN2 引脚 */
    int8_t dir_sign;         /* 逻辑正方向极性 (+1 或 -1) */
} motor_channel_cfg_t;

static const motor_channel_cfg_t s_motor_left = {      /* 底盘左轮通道硬件配置 */
    &MOTOR_L_TIM_HANDLE, MOTOR_L_TIM_CHANNEL,
    MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN,
    MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN,
    MOTOR_LEFT_DIR_SIGN
};

static const motor_channel_cfg_t s_motor_right = {     /* 底盘右轮通道硬件配置 */
    &MOTOR_R_TIM_HANDLE, MOTOR_R_TIM_CHANNEL,
    MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN,
    MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN,
    MOTOR_RIGHT_DIR_SIGN
};

static const motor_channel_cfg_t s_motor_pendulum = {  /* 倒立摆专用电机硬件配置 */
    &MOTOR_P_TIM_HANDLE, MOTOR_P_TIM_CHANNEL,
    MOTOR_P_IN1_PORT, MOTOR_P_IN1_PIN,
    MOTOR_P_IN2_PORT, MOTOR_P_IN2_PIN,
    MOTOR_PEND_DIR_SIGN
};

/**
 * @brief 对单路电机执行极性映射、安全限幅、静摩擦死区补偿与比较寄存器更新
 */
static void motor_apply_channel(const motor_channel_cfg_t *cfg, int32_t duty)
{
    duty *= cfg->dir_sign;

    if (duty > MOTOR_PWM_SAFE_MAX)
    {
        duty = MOTOR_PWM_SAFE_MAX;
    }
    else if (duty < -MOTOR_PWM_SAFE_MAX)
    {
        duty = -MOTOR_PWM_SAFE_MAX;
    }

    if (duty > 0)
    {
        HAL_GPIO_WritePin(cfg->in1_port, cfg->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(cfg->in2_port, cfg->in2_pin, GPIO_PIN_RESET);
        duty += MOTOR_PWM_DEADZONE;
    }
    else if (duty < 0)
    {
        HAL_GPIO_WritePin(cfg->in1_port, cfg->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(cfg->in2_port, cfg->in2_pin, GPIO_PIN_SET);
        duty = -duty + MOTOR_PWM_DEADZONE;
    }
    else
    {
        HAL_GPIO_WritePin(cfg->in1_port, cfg->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(cfg->in2_port, cfg->in2_pin, GPIO_PIN_RESET);
    }

    if (duty > MOTOR_DUTY_SCALE)
    {
        duty = MOTOR_DUTY_SCALE;
    }

    /* 将逻辑值 [0..10000] 线性映射至定时器比较值 [0..7199] */
    uint32_t ccr = (uint32_t)((duty * (int32_t)MOTOR_PWM_ARR) / MOTOR_DUTY_SCALE); /* 定时器捕获比较寄存器值 */
    __HAL_TIM_SET_COMPARE(cfg->htim, cfg->channel, ccr);
}

/**
 * @brief 统一设定定时器 10kHz 频率 (PSC=0, ARR=7199) 并启动 PWM 输出
 */
static void motor_config_pwm_timer(TIM_HandleTypeDef *htim, uint32_t channel)
{
    __HAL_TIM_SET_PRESCALER(htim, MOTOR_PWM_PSC);
    __HAL_TIM_SET_AUTORELOAD(htim, MOTOR_PWM_ARR);
    __HAL_TIM_SET_COMPARE(htim, channel, 0U);
    HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE);
    HAL_TIM_PWM_Start(htim, channel);
}

/**
 * @brief 初始化全部三路电机 PWM 频率 (10kHz)、使能驱动芯片 STBY 并清零初始输出
 * @note  PE13 (TIM1_CH3)、PE11 (TIM1_CH2)、PA6 (TIM3_CH1) 的复用引脚与 OC 通道已由 MX_TIMx_Init 配置，
 *        此处统一改写 PSC/ARR 为 10kHz 载波并启动 PWM 输出。
 */
void hal_motor_init(void)
{
    motor_config_pwm_timer(s_motor_left.htim, s_motor_left.channel);
    motor_config_pwm_timer(s_motor_right.htim, s_motor_right.channel);
    motor_config_pwm_timer(s_motor_pendulum.htim, s_motor_pendulum.channel);

    hal_motor_stop_all();
    HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_P_STBY_PORT, MOTOR_P_STBY_PIN, GPIO_PIN_SET);
}

/**
 * @brief 设置底盘左轮 PWM 占空比 (-10000 ~ +10000)
 */
void hal_motor_set_left(int32_t duty)
{
    motor_apply_channel(&s_motor_left, duty);
}

/**
 * @brief 设置底盘右轮 PWM 占空比 (-10000 ~ +10000)
 */
void hal_motor_set_right(int32_t duty)
{
    motor_apply_channel(&s_motor_right, duty);
}

/**
 * @brief 确保倒立摆 TB6612 STBY 有效并设置倒立摆电机 PWM (-10000 ~ +10000)
 */
void hal_motor_set_pendulum(int32_t duty)
{
    HAL_GPIO_WritePin(MOTOR_P_STBY_PORT, MOTOR_P_STBY_PIN, GPIO_PIN_SET);
    motor_apply_channel(&s_motor_pendulum, duty);
}

/**
 * @brief 同时更新底盘左右轮 PWM 占空比
 */
void hal_motor_set_duty(int32_t duty_left, int32_t duty_right)
{
    HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN, GPIO_PIN_SET);
    motor_apply_channel(&s_motor_left, duty_left);
    motor_apply_channel(&s_motor_right, duty_right);
}

/**
 * @brief 急停：三路电机输出全部置零
 */
void hal_motor_stop_all(void)
{
    motor_apply_channel(&s_motor_left, 0);
    motor_apply_channel(&s_motor_right, 0);
    motor_apply_channel(&s_motor_pendulum, 0);
}
