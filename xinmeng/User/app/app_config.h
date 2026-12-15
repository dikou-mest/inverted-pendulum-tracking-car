/**
 * @file    app_config.h
 * @brief   全局硬件引脚映射、机械尺寸参数、控制周期及默认 PID 宏定义
 * @note    调参或修改接线极性时，优先核对本文件中的 `*_SIGN`、`*_KP/KI/KD` 与传感器校准宏。
 */
#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include "stm32f1xx_hal.h"

/* ============================= 定时与任务调度周期配置 ============================= */
#define CTRL_PERIOD_MS              5U      /* TIM6 硬件定时器控制中断周期: 5ms (200Hz 闭环频率) */
#define CTRL_DT_S                   0.005f  /* 控制采样步长 (单位: s)，用于角速度/轮速微分计算 */
#define OLED_REFRESH_MS             100U    /* 主循环 OLED 刷新间隔: 100ms (10Hz)，避免阻塞实时中断 */
#define BLE_TELEMETRY_MS            50U     /* 蓝牙串口遥测自动上报间隔: 50ms (20Hz) */
#define BLE_TELEMETRY_EN            0       /* 0: 上电默认关闭自动上报; 1: 开启自动上报 (也可串口发 TEL=1 动态开启) */

/* ============================= 模块单元测试开关（User/test/test_module.c） ============================= */
/* 0: 正常整车运行；1: 上电后直接运行 APP_TEST_TYPE 指定的单项模块自检（主循环调用 app_test_run）。
 * 单元测试模式下 main() 会跳过 system_init()（不启动 TIM6 5ms 闭环中断）；
 * 测试日志同时输出到 USART1 (PA9, 115200) 与 USART2 (PA2, 230400)。 */
#define APP_TEST_ENABLE             1
/* 测试项编号（对应 test_module.h 中 test_type_t 枚举）：
 * 1=UART(USART1 PA9/PA10 115200) 2=LED  3=KEY  4=BUZZER  5=ANGLE_ADC  6=ATTITUDE  7=TRACK  8=ENCODER
 * 9=MOTOR 10=OLED 11=FLASH 12=PEND_SPEED_PID 13=WHEEL_SPEED_PID 14=PENDULUM_CTRL 15=PIT_5MS */
#define APP_TEST_TYPE               7

/* ============================= LED / 蜂鸣器 / 独立按键 ============================= */
/* 用户板载状态指示 LED (PB15): 运行常亮，待机慢闪，停机/倒地/故障快闪 */
#define LED1_PORT                   GPIOB
#define LED1_PIN                    GPIO_PIN_15
#define LED1_ON_LEVEL               GPIO_PIN_SET
#define LED1_OFF_LEVEL              GPIO_PIN_RESET

/* 外接有源蜂鸣器模块 (PA7，低电平触发发声) */
#define BUZZER_PORT                 GPIOA
#define BUZZER_PIN                  GPIO_PIN_7
#define BUZZER_ON_LEVEL             GPIO_PIN_RESET
#define BUZZER_OFF_LEVEL            GPIO_PIN_SET

/* 声光提示非阻塞响铃持续时间 (ms) */
#define PROMPT_START_MS             250U    /* 发车启动/初始化成功提示音时长 */
#define PROMPT_STOP_MS              500U    /* 完赛停车/倒地保护/硬件故障长鸣提示时长 */
#define PROMPT_BEEP_SHORT_MS        80U     /* 调参、标定零点、拒绝发车等短鸣反馈时长 */

/* 4 个独立按键 (PC0~PC3，CubeMX 配置为内部上拉输入，按下接地为低电平) */
#define KEY1_PORT                   GPIOC
#define KEY1_PIN                    GPIO_PIN_0   /* KEY1: 启动 / 急停 */
#define KEY2_PORT                   GPIOC
#define KEY2_PIN                    GPIO_PIN_1   /* KEY2: 短按切页 / 调参页长按切下一项 */
#define KEY3_PORT                   GPIOC
#define KEY3_PIN                    GPIO_PIN_2   /* KEY3: 主页短按标定零点、长按切 BAL/TRK 模式; 调参页增大数值 */
#define KEY4_PORT                   GPIOC
#define KEY4_PIN                    GPIO_PIN_3   /* KEY4: 主页短按重载 Flash; 调参页减小数值; 任意页长按保存 Flash */
#define KEY_ACTIVE_LEVEL            GPIO_PIN_RESET
#define KEY_DEBOUNCE_TICKS          4U      /* 短按消抖确认阈值: 4 * 5ms = 20ms */
#define KEY_LONG_PRESS_TICKS        100U    /* 长按判定阈值: 100 * 5ms = 500ms */

/* ============================= TB6612 电机驱动引脚定义 ============================= */
/* 底盘左右轮共用 TB6612 模块的待机使能脚 STBY (PE9，高电平工作) */
#define MOTOR_STBY_PORT             GPIOE
#define MOTOR_STBY_PIN              GPIO_PIN_9

/* 底盘左轮 (Channel A): PWMA=PA6 (TIM3_CH1), AIN1=PE10, AIN2=PB2 */
#define MOTOR_L_TIM_HANDLE          htim3
#define MOTOR_L_TIM_CHANNEL         TIM_CHANNEL_1
#define MOTOR_L_IN1_PORT            GPIOE
#define MOTOR_L_IN1_PIN             GPIO_PIN_10
#define MOTOR_L_IN2_PORT            GPIOB
#define MOTOR_L_IN2_PIN             GPIO_PIN_2

/* 底盘右轮 (Channel B): PWMB=PE11 (TIM1_CH2), BIN1=PE14, BIN2=PE15 */
#define MOTOR_R_TIM_HANDLE          htim1
#define MOTOR_R_TIM_CHANNEL         TIM_CHANNEL_2
#define MOTOR_R_IN1_PORT            GPIOE
#define MOTOR_R_IN1_PIN             GPIO_PIN_14
#define MOTOR_R_IN2_PORT            GPIOE
#define MOTOR_R_IN2_PIN             GPIO_PIN_15

/* 三路电机共用的 PWM 载波配置: 72MHz / (0+1) / (7199+1) = 10 kHz */
#define MOTOR_PWM_PSC               0U
#define MOTOR_PWM_ARR               7199U
#define MOTOR_DUTY_SCALE            10000   /* 逻辑控制占空比满量程: -10000 ~ +10000 */
#define MOTOR_PWM_SAFE_MAX          8500    /* 最大安全限幅 (约 85% 占空比)，留出余量防电源拉死 */
#define MOTOR_PWM_DEADZONE          0       /* 电机静摩擦死区补偿 (需要时可设如 200~400) */

/* 电机正转极性符号 (实车装调时若发现前进或摆臂方向反了，将对应宏改为 -1) */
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

/* ============================= 霍尔编码器与机械测速参数 ============================= */
/* 底盘左轮正交编码器: TIM2 (PA0=CH1, PA1=CH2) */
#define ENCODER_L_TIM_HANDLE        htim2
/* 底盘右轮正交编码器: TIM4 (PD12=CH1, PD13=CH2) */
#define ENCODER_R_TIM_HANDLE        htim4
/* 倒立摆电机正交编码器: TIM8 (PC6=CH1, PC7=CH2) */
#define ENCODER_P_TIM_HANDLE        htim8

/* 编码器计数极性符号 (手推小车向前走时左右轮计数应同为正；正驱摆杆电机时 ENCODER_PEND_SIGN 应使其增速为正) */
#define ENCODER_LEFT_SIGN           1
#define ENCODER_RIGHT_SIGN          (-1)
#define ENCODER_PEND_SIGN           1

/* 旋转倒立摆串级控制积分/输出限幅 */
#define PENDULUM_MAX_TARGET_CPS     6000.0f /* 外环直立环输出限幅: 目标电机转速上限 (counts/s) */
#define PENDULUM_ANGLE_INT_MAX      500.0f  /* 外环倾角积分项限幅 (deg*tick) */
#define PENDULUM_VEL_INT_MAX        30000.0f/* 内环速度误差积分项限幅 */
#define PENDULUM_SPEED_FILTER_ALPHA 0.45f   /* TIM8 电机测速一阶低通滤波权重 (0~1) */

/* 底盘左右轮速闭环 PI (用于平稳循迹巡航，输出范围 -10000 ~ +10000) */
#define CHASSIS_WHEEL_KP            12.0f
#define CHASSIS_WHEEL_KI            1.2f
#define CHASSIS_WHEEL_FF_GAIN       14.0f   /* 速度前馈系数: target_mm_s * FF -> PWM 基准 */

/* 底盘减速电机与轮子机械尺寸参数 (128 RPM, 减速比 46.877, 轮胎直径 65mm) */
#define WHEEL_DIAMETER_MM           65.0f
#define ENCODER_PPR                 11.0f   /* 霍尔编码器基础线数 (11线; 若实测为 13 线请改为 13.0f) */
#define MOTOR_GEAR_RATIO            46.877f
#define ENCODER_QUAD_MUL            4.0f    /* 定时器 TI12 双边沿 4 倍频计数 */
#define ENCODER_COUNTS_PER_REV      (ENCODER_PPR * MOTOR_GEAR_RATIO * ENCODER_QUAD_MUL)
#define WHEEL_SPEED_FILTER_ALPHA    0.35f   /* 轮速一阶低通滤波权重 */

/* ============================= 0.96 寸 OLED (软件模拟 I2C) ============================= */
#define OLED_SCL_PORT               GPIOB
#define OLED_SCL_PIN                GPIO_PIN_11
#define OLED_SDA_PORT               GPIOB
#define OLED_SDA_PIN                GPIO_PIN_13
#define OLED_I2C_ADDR               0x78U   /* SSD1306 7位地址 0x3C 左移1位后的写地址 */

/* ============================= WDD35D4 摆杆角位移传感器 (PA4 / ADC1_IN4) ============================= */
/* ADC1_IN4 (PA4) 与 55.5 Cycles 采样时间已由 Core/Src/adc.c MX_ADC1_Init 配置 */
#define ANGLE_ADC_HANDLE            hadc1
#define ANGLE_ADC_SAMPLE_CNT        12U     /* 单 5ms 周期连续采集 12 次，剔除最大/最小值后取平均 */
#define ANGLE_ADC_TIMEOUT_MS        2U
#define ANGLE_ADC_VREF              3.3f    /* ADC 参考电压 (传感器必须接板载 3.3V，严禁接 5V) */
#define ANGLE_ADC_MAX_COUNTS        4095.0f /* 12 位 ADC 满量程码值 */
#define ANGLE_ADC_CENTER_VAL        2047.5f /* 理论电中点参考码值，安装时应尽量使摆杆直立靠近此值 */

/* WDD35D4 有效电气行程与电气死区报警阈值 */
#define WDD35D4_ELECTRICAL_DEG      345.0f  /* 传感器有效线性电气转角: 345° ± 2° (余下 ~15° 为死区) */
#define ANGLE_ADC_DEAD_LOW          25U     /* 接近 0V 电气死区边缘阈值 (<~2° 边界) */
#define ANGLE_ADC_DEAD_HIGH         4070U   /* 接近 3.3V 电气死区边缘阈值 */

/* 倾角极性、比例增益标定系数与一阶低通滤波参数 */
/* 倾角极性: 应保证向正向倾倒时 pendulum_angle_deg > 0，且电机正转朝倾倒方向追赶纠正 */
#define PENDULUM_ANGLE_SIGN         (1.0f)
/* 增益微调系数: 默认 1.0f；若用 -30°/+30° 标准角度块标定，可调整此系数消除电气角公差 */
#define WDD35D4_GAIN_CORR           (1.0f)
#define ANGLE_LPF_ALPHA             0.75f   /* 角度低通滤波权重 (0~1，越大相位滞后越小) */
#define GYRO_LPF_ALPHA              0.28f   /* 差分角速度低通滤波权重 (抑制 1LSB 跳变经微分放大的毛刺) */
/* 安全保护与静态角度测试指标阈值 */
#define PENDULUM_FALL_ANGLE_DEG     38.0f   /* 运行中摆杆倾角超过 ±38° 判定失稳倾倒并急停所有电机 */
#define STATIC_ANGLE_DISPLAY_LIMIT  30.0f   /* 竞赛静态测试范围: -30° ~ +30° (误差要求 <= 2°) */

/* ============================= 8 路数字灰度循迹传感器 ============================= */
/* 引脚从左到右排列: PB5, PB4, PB3, PD7, PD2, PD0, PC11, PA8；遇到黑线输出高电平 */
#define TRACK_BLACK_LEVEL           GPIO_PIN_SET
#define TRACK_SENSOR_NUM            8U

/* ============================= 默认控制参数与跑道规则参数 ============================= */
/* 旋转倒立摆串级外环：摆杆倾角 PID + 水平臂位置 P -> 输出电机目标转速 (counts/s) */
#define DEFAULT_UPRIGHT_KP          160.0f
#define DEFAULT_UPRIGHT_KI          12.0f
#define DEFAULT_UPRIGHT_KD          14.0f
/* 水平臂位置回中 Kp: >0 将摆臂拉回启动朝向; =0 允许沿滑环自由 360° 旋转 */
#define DEFAULT_ARM_POS_KP          0.25f

/* 旋转倒立摆串级内环：TIM8 编码器电机速度闭环 PI -> 输出 PWM (-10000~10000) */
#define DEFAULT_VELOCITY_KP         1.80f
#define DEFAULT_VELOCITY_KI         0.20f

/* 底盘循迹转向环 PD (输出为左右轮差速偏移量 mm/s) */
#define DEFAULT_TURN_KP             55.0f
#define DEFAULT_TURN_KD             10.0f
/* 转向极性: 若实际跑偏左时反而向右打方向，请将此宏改为 -1.0f */
#define TURN_OUTPUT_SIGN            (1.0f)

/* 默认零点、基础巡航速度与正方形赛道判定阈值 */
#define DEFAULT_ZERO_ANGLE_DEG      0.0f
#define DEFAULT_BASE_SPEED_MM_S     220.0f
#define DEFAULT_LAP_DISTANCE_MM     4000.0f /* 100cm x 100cm 正方形跑道一圈周长 4000mm */
#define LAP_MIN_CORNERS             4U      /* 一圈至少需检测通过 4 个 90° 直角弯 */
#define CORNER_DETECT_MIN_BITS      3U      /* 单侧 >=3 路黑线且对侧边缘白底视为直角特征 */
#define CORNER_COOLDOWN_MS          600U    /* 同一直角拐角防重复计数冷却时间 (ms) */
#define LAP_FINISH_BY_CROSS_MIN_MM  3200.0f /* 行驶超过此里程后若压过横向起终点全黑线也可判定完赛 */

/* ============================= 片内 Flash 掉电保存参数区 ============================= */
/* STM32F103VET6 共 512KB Flash (256 页 × 2KB/页)，使用最后一页 0x0807F800 保存参数 */
#define FLASH_PARAM_PAGE_ADDR       0x0807F800U
#define FLASH_PARAM_MAGIC           0x584D3139UL /* 魔数校验标识 "XM19" */

/* 兼容部分编译器未默认导出 M_PI 的情形 */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#endif /* __APP_CONFIG_H__ */
