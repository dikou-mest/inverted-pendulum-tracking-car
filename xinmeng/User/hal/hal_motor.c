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
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    int8_t dir_sign;
} motor_channel_cfg_t;

static const motor_channel_cfg_t s_motor_left = {
    &MOTOR_L_TIM_HANDLE, MOTOR_L_TIM_CHANNEL,
    MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN,
    MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN,
    MOTOR_LEFT_DIR_SIGN
};

static const motor_channel_cfg_t s_motor_right = {
    &MOTOR_R_TIM_HANDLE, MOTOR_R_TIM_CHANNEL,
    MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN,
    MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN,
    MOTOR_RIGHT_DIR_SIGN
};

static const motor_channel_cfg_t s_motor_pendulum = {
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
    uint32_t ccr = (uint32_t)((duty * (int32_t)MOTOR_PWM_ARR) / MOTOR_DUTY_SCALE);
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
 * @brief 补全 TIM1_CH3 (PE13) 完全重映射与复用推挽输出配置
 * @note  CubeMX 中仅勾选 TIM1_CH3 而未在引脚图中绑定 PE13，此处显式配置 AF_PP 与 PWM1 通道
 */
static void motor_init_pendulum_tim1_ch3(void)
{
    GPIO_InitTypeDef gpio = { 0 };
    TIM_OC_InitTypeDef oc = { 0 };

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM1_ENABLE();

    gpio.Pin = MOTOR_P_PWM_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(MOTOR_P_PWM_PORT, &gpio);

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&MOTOR_P_TIM_HANDLE, &oc, MOTOR_P_TIM_CHANNEL);
}

/**
 * @brief 初始化全部三路电机 PWM 通道，使能驱动芯片 STBY 并清零初始输出
 */
void hal_motor_init(void)
{
    motor_init_pendulum_tim1_ch3();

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
