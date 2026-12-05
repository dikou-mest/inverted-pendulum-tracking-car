#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include "stm32f1xx_hal.h"

/* ============================= 定时与调度配置 ============================= */
#define CTRL_PERIOD_MS              5U      /* TIM6 固定 5ms 控制中断 (200Hz) */
#define CTRL_DT_S                   0.005f  /* 控制采样周期 (s) */
#define OLED_REFRESH_MS             100U    /* 主循环 OLED 刷新周期 (ms) */
#define BLE_TELEMETRY_MS            50U     /* 蓝牙遥测周期 (ms) */
#define BLE_TELEMETRY_EN            0       /* 0: 关闭自动上报; 1: 开启蓝牙遥测 */

/* ============================= LED / 蜂鸣器 / 按键 ============================= */
/* 用户板载 LED (PB15) */
#define LED1_PORT                   GPIOB
#define LED1_PIN                    GPIO_PIN_15
#define LED1_ON_LEVEL               GPIO_PIN_SET
#define LED1_OFF_LEVEL              GPIO_PIN_RESET

/* 外接低电平触发蜂鸣器模块 (PA7) */
#define BUZZER_PORT                 GPIOA
#define BUZZER_PIN                  GPIO_PIN_7
#define BUZZER_ON_LEVEL             GPIO_PIN_RESET
#define BUZZER_OFF_LEVEL            GPIO_PIN_SET

/* 声光提示持续时间 (ms) */
#define PROMPT_START_MS             250U
#define PROMPT_STOP_MS              500U
#define PROMPT_BEEP_SHORT_MS        80U

/* 4 个独立按键 (PC0~PC3, 上拉输入, 按下为低电平) */
#define KEY1_PORT                   GPIOC
#define KEY1_PIN                    GPIO_PIN_0
#define KEY2_PORT                   GPIOC
#define KEY2_PIN                    GPIO_PIN_1
#define KEY3_PORT                   GPIOC
#define KEY3_PIN                    GPIO_PIN_2
#define KEY4_PORT                   GPIOC
#define KEY4_PIN                    GPIO_PIN_3
#define KEY_ACTIVE_LEVEL            GPIO_PIN_RESET
#define KEY_DEBOUNCE_TICKS          4U      /* 4 * 5ms = 20ms 消抖 */
#define KEY_LONG_PRESS_TICKS        100U    /* 100 * 5ms = 500ms 长按 */

/* ============================= TB6612 电机驱动引脚 ============================= */
/* STBY: PE9 (高电平使能驱动) */
#define MOTOR_STBY_PORT             GPIOE
#define MOTOR_STBY_PIN              GPIO_PIN_9

/* 左轮 (Channel A): PWMA=PA6 (TIM3_CH1), AIN1=PE10, AIN2=PB2 */
#define MOTOR_L_TIM_HANDLE          htim3
#define MOTOR_L_TIM_CHANNEL         TIM_CHANNEL_1
#define MOTOR_L_IN1_PORT            GPIOE
#define MOTOR_L_IN1_PIN             GPIO_PIN_10
#define MOTOR_L_IN2_PORT            GPIOB
#define MOTOR_L_IN2_PIN             GPIO_PIN_2

/* 右轮 (Channel B): PWMB=PE11 (TIM1_CH2), BIN1=PE14, BIN2=PE15 */
#define MOTOR_R_TIM_HANDLE          htim1
#define MOTOR_R_TIM_CHANNEL         TIM_CHANNEL_2
#define MOTOR_R_IN1_PORT            GPIOE
#define MOTOR_R_IN1_PIN             GPIO_PIN_14
#define MOTOR_R_IN2_PORT            GPIOE
#define MOTOR_R_IN2_PIN             GPIO_PIN_15

/* PWM 频率配置: 72MHz / (0+1) / (7199+1) = 10 kHz */
#define MOTOR_PWM_PSC               0U
#define MOTOR_PWM_ARR               7199U
#define MOTOR_DUTY_SCALE            10000   /* 逻辑占空比满量程 ±10000 */
#define MOTOR_PWM_SAFE_MAX          8500    /* 最大安全输出限幅 */
#define MOTOR_PWM_DEADZONE          0       /* 电机死区补偿值（按实测调整，如 300） */

/* 电机正转极性符号（若实际前进或起摆方向相反，将对应项改为 -1） */
#define MOTOR_LEFT_DIR_SIGN         1
#define MOTOR_RIGHT_DIR_SIGN        1
#define MOTOR_PEND_DIR_SIGN         1

/* 倒立摆专用有刷电机驱动 (PWM=PE13/TIM1_CH3, AIN2=PD9, AIN1=PD10, STBY=PD11) */
#define MOTOR_P_TIM_HANDLE          htim1
#define MOTOR_P_TIM_CHANNEL         TIM_CHANNEL_3
#define MOTOR_P_PWM_PORT            GPIOE
#define MOTOR_P_PWM_PIN             GPIO_PIN_13
#define MOTOR_P_IN1_PORT            GPIOD
#define MOTOR_P_IN1_PIN             GPIO_PIN_10
#define MOTOR_P_IN2_PORT            GPIOD
#define MOTOR_P_IN2_PIN             GPIO_PIN_9
#define MOTOR_P_STBY_PORT           GPIOD
#define MOTOR_P_STBY_PIN            GPIO_PIN_11

/* ============================= 霍尔编码器配置 ============================= */
/* 左轮编码器: TIM2 (PA0=CH1, PA1=CH2) */
#define ENCODER_L_TIM_HANDLE        htim2
/* 右轮编码器: TIM4 (PD12=CH1, PD13=CH2) */
#define ENCODER_R_TIM_HANDLE        htim4
/* 倒立摆电机编码器: TIM8 (PC6=CH1, PC7=CH2) */
#define ENCODER_P_TIM_HANDLE        htim8

/* 编码器极性符号（车体向前推时左右轮速度应同时为正） */
#define ENCODER_LEFT_SIGN           1
#define ENCODER_RIGHT_SIGN          (-1)
#define ENCODER_PEND_SIGN           1

/* 旋转倒立摆串级控制参数范围 */
#define PENDULUM_MAX_TARGET_CPS     6000.0f /* 外环限幅: 目标转速上限 (counts/s) */
#define PENDULUM_ANGLE_INT_MAX      500.0f  /* 外环摆杆倾角积分限幅 (deg*tick) */
#define PENDULUM_VEL_INT_MAX        30000.0f/* 内环速度误差积分限幅 */
#define PENDULUM_SPEED_FILTER_ALPHA 0.45f   /* TIM8 电机测速一阶低通系数 */

/* 底盘左右轮速闭环 PI (用于平稳循迹巡航, 输出范围 -10000~10000) */
#define CHASSIS_WHEEL_KP            12.0f
#define CHASSIS_WHEEL_KI            1.2f
#define CHASSIS_WHEEL_FF_GAIN       14.0f   /* 速度前馈系数: target_mm_s * FF -> PWM */

/* 轮径与霍尔编码器机械参数 (128 RPM, 减速比 46.877, 轮径 65mm) */
#define WHEEL_DIAMETER_MM           65.0f
#define ENCODER_PPR                 11.0f   /* 常见霍尔编码器基础线数为 11 线 (若为 13 线请改 13.0f) */
#define MOTOR_GEAR_RATIO            46.877f
#define ENCODER_QUAD_MUL            4.0f
#define ENCODER_COUNTS_PER_REV      (ENCODER_PPR * MOTOR_GEAR_RATIO * ENCODER_QUAD_MUL)
#define WHEEL_SPEED_FILTER_ALPHA    0.35f   /* 轮速一阶低通滤波系数 */

/* ============================= 0.96 寸 OLED (软件 I2C) ============================= */
#define OLED_SCL_PORT               GPIOB
#define OLED_SCL_PIN                GPIO_PIN_11
#define OLED_SDA_PORT               GPIOB
#define OLED_SDA_PIN                GPIO_PIN_13
#define OLED_I2C_ADDR               0x78U   /* 0x3C << 1 */

/* ============================= WDD35D4 摆杆角位移传感器 (PA4 / ADC1_IN4) ============================= */
#define ANGLE_ADC_HANDLE            hadc1
#define ANGLE_ADC_CHANNEL           ADC_CHANNEL_4
#define ANGLE_ADC_SAMPLETIME        ADC_SAMPLETIME_55CYCLES_5
#define ANGLE_ADC_SAMPLE_CNT        12U     /* 单周期采 12 次，去最大/最小值后取均值 */
#define ANGLE_ADC_TIMEOUT_MS        2U
#define ANGLE_ADC_VREF              3.3f
#define ANGLE_ADC_MAX_COUNTS        4095.0f
#define ANGLE_ADC_CENTER_VAL        2047.5f /* 12 位 ADC 中点对应竖直参考基准 */

/* WDD35D4 有效电气转角与死区保护 */
#define WDD35D4_ELECTRICAL_DEG      345.0f  /* 理论有效电气转角 345° ± 2° */
#define ANGLE_ADC_DEAD_LOW          25U     /* 接近 0V 电气死区边缘阈值 */
#define ANGLE_ADC_DEAD_HIGH         4070U   /* 接近 3.3V 电气死区边缘阈值 */

/* 倾角极性、两点标定微调系数与一阶低通滤波参数 */
/* 倾角符号: 应保证摆杆向正向倾倒时 pendulum_angle_deg 为正，且直立环给出同向纠正驱动 */
#define PENDULUM_ANGLE_SIGN         (1.0f)
/* 增益微调系数: 默认 1.0f；若用 -30°/+30° 标准角度实测标定，可微调此系数 */
#define WDD35D4_GAIN_CORR           (1.0f)
#define ANGLE_LPF_ALPHA             0.75f   /* 角度轻度平滑权重 (0~1, 越大延迟越小) */
#define GYRO_LPF_ALPHA              0.28f   /* 差分角速度低通滤波权重 (抑制高频毛刺) */
/* 静态倾角保护限值 (deg)：基本测试范围 -30°~+30°，运行中超过 38° 判定为失稳倾倒 */
#define PENDULUM_FALL_ANGLE_DEG     38.0f
#define STATIC_ANGLE_DISPLAY_LIMIT  30.0f

/* ============================= 8 路数字灰度循迹 ============================= */
/* 从左到右依次为: PB5, PB4, PB3, PD7, PD2, PD0, PC11, PA8; 检测到黑线为高电平 */
#define TRACK_BLACK_LEVEL           GPIO_PIN_SET
#define TRACK_SENSOR_NUM            8U

/* ============================= 默认控制参数与跑道参数 ============================= */
/* 旋转倒立摆外环：摆杆倾角 PID + 水平臂位置 P -> 输出目标转速 (counts/s) */
#define DEFAULT_UPRIGHT_KP          160.0f
#define DEFAULT_UPRIGHT_KI          12.0f
#define DEFAULT_UPRIGHT_KD          14.0f
/* 水平臂位置环 Kp (>0): 设 >0 将臂拉回启动初始朝向; 设 0 允许随滑环自由360°旋转 */
#define DEFAULT_ARM_POS_KP          0.25f

/* 旋转倒立摆内环：TIM8 编码器电机转速 PI -> 输出 PWM (-10000~10000) */
#define DEFAULT_VELOCITY_KP         1.80f
#define DEFAULT_VELOCITY_KI         0.20f

/* 转向循迹环 PD (输出为左右轮差速偏移量 mm/s) */
#define DEFAULT_TURN_KP             55.0f
#define DEFAULT_TURN_KD             10.0f
/* 转向极性: 若偏左时反而向右转，将此宏改为 -1.0f */
#define TURN_OUTPUT_SIGN            (1.0f)

/* 默认零点、基础速度与一圈目标里程 */
#define DEFAULT_ZERO_ANGLE_DEG      0.0f
#define DEFAULT_BASE_SPEED_MM_S     220.0f
#define DEFAULT_LAP_DISTANCE_MM     4000.0f /* 100cm x 100cm 正方形跑道周长 4000mm */
#define LAP_MIN_CORNERS             4U      /* 至少通过 4 个直角弯 */
#define CORNER_DETECT_MIN_BITS      3U      /* 单侧 >=3 路黑线且对侧全白视为直角特征 */
#define CORNER_COOLDOWN_MS          600U    /* 同一直角拐角防抖冷却时间 (ms) */
#define LAP_FINISH_BY_CROSS_MIN_MM  3200.0f /* 超过该里程后若遇横向终点黑线(>=6路)也可停车 */

/* ============================= Flash 参数存储 ============================= */
/* STM32F103VET6 共 512KB Flash (256 页 x 2KB)，使用最后一页 0x0807F800 */
#define FLASH_PARAM_PAGE_ADDR       0x0807F800U
#define FLASH_PARAM_MAGIC           0x584D3139UL

/* 兼容数学常量 */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#endif /* __APP_CONFIG_H__ */
