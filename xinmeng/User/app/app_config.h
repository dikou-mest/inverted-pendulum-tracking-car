/**
 * @file    app_config.h
 * @brief   全局硬件引脚映射、机械尺寸参数、控制周期及默认 PID 宏定义
 * @note    调参或修改接线极性时，优先核对本文件中的 `*_SIGN`、`*_KP/KI/KD` 与传感器校准宏。
 */
#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include "stm32f1xx_hal.h"

/* ============================= 定时与任务调度周期配置 ============================= */
#define CTRL_PERIOD_MS 5U    /* TIM6 硬件定时器控制中断周期: 5ms (200Hz 闭环频率) */
#define CTRL_DT_S 0.005f     /* 控制采样步长 (单位: s)，用于角速度/轮速微分计算 */
#define OLED_REFRESH_MS 100U /* 主循环 OLED 刷新间隔: 100ms (10Hz)，避免阻塞实时中断 */
#define BLE_TELEMETRY_MS 50U /* 蓝牙串口遥测自动上报间隔: 50ms (20Hz) */
#define BLE_TELEMETRY_EN 0   /* 0: 上电默认关闭自动上报; 1: 开启自动上报 (也可串口发 TEL=1 动态开启) */

/* ============================= 模块单元测试开关（User/test/test_module.c） ============================= */
/* 0: 正常整车运行；1: 上电后直接运行 APP_TEST_TYPE 指定的单项模块自检（主循环调用 app_test_run）。
 * 单元测试模式下 main() 会跳过 system_init()（不启动 TIM6 5ms 闭环中断）；
 * 测试日志统一输出到 USART1 (PA9, 115200)。 */
#define APP_TEST_ENABLE 0
/* 测试项编号（对应 test_module.h 中 test_type_t 枚举）：
 * 1=UART(USART1 115200 旧调试口) 2=LED 3=KEY 4=BUZZER 5=ANGLE_ADC 6=ATTITUDE 7=TRACK 8=ENCODER
 * 9=MOTOR 10=OLED 11=FLASH 12=PEND_SPEED_PID 13=WHEEL_SPEED_PID 14=PENDULUM_CTRL 15=PIT_5MS
 * 16=TRACK_FOLLOW 17=DETOUR(纯底盘绕行测试) */
#define APP_TEST_TYPE 8

/* ============================= LED / 蜂鸣器 / 独立按键 ============================= */
/* 用户板载状态指示 LED (PB15): 运行常亮，待机慢闪，停机/倒地/故障快闪 */
#define LED1_PORT GPIOB
#define LED1_PIN GPIO_PIN_15
#define LED1_ON_LEVEL GPIO_PIN_SET
#define LED1_OFF_LEVEL GPIO_PIN_RESET

/* 外接有源蜂鸣器模块 (PA7，低电平触发发声) */
#define BUZZER_PORT GPIOA
#define BUZZER_PIN GPIO_PIN_7
#define BUZZER_ON_LEVEL GPIO_PIN_RESET
#define BUZZER_OFF_LEVEL GPIO_PIN_SET

/* 声光提示非阻塞响铃持续时间 (ms) */
#define PROMPT_START_MS 250U     /* 发车启动/初始化成功提示音时长 */
#define PROMPT_STOP_MS 500U      /* 完赛停车/倒地保护/硬件故障长鸣提示时长 */
#define PROMPT_BEEP_SHORT_MS 80U /* 调参、标定零点、拒绝发车等短鸣反馈时长 */

/* 4 个独立按键 (PC0~PC3，CubeMX 配置为内部上拉输入，按下接地为低电平) */
#define KEY1_PORT GPIOC
#define KEY1_PIN GPIO_PIN_0 /* KEY1: 启动 / 急停 */
#define KEY2_PORT GPIOC
#define KEY2_PIN GPIO_PIN_1 /* KEY2: 短按切页 / 调参页长按切下一项 */
#define KEY3_PORT GPIOC
#define KEY3_PIN GPIO_PIN_2 /* KEY3: 主页短按标定零点、长按切 BAL/TRK 模式; 调参页增大数值 */
#define KEY4_PORT GPIOC
#define KEY4_PIN GPIO_PIN_3 /* KEY4: 主页短按重载 Flash; 调参页减小数值; 任意页长按保存 Flash */
#define KEY_ACTIVE_LEVEL GPIO_PIN_RESET
#define KEY_DEBOUNCE_TICKS 4U     /* 短按消抖确认阈值: 4 * 5ms = 20ms */
#define KEY_LONG_PRESS_TICKS 100U /* 长按判定阈值: 100 * 5ms = 500ms */

/* ============================= TB6612 电机驱动引脚定义 ============================= */
/* 底盘左右轮共用 TB6612 模块的待机使能脚 STBY (PE9，高电平工作) */
#define MOTOR_STBY_PORT GPIOE
#define MOTOR_STBY_PIN GPIO_PIN_9

/* 底盘左轮 (Channel A): PWMA=PA6 (TIM3_CH1), AIN1=PE10, AIN2=PB2 */
#define MOTOR_L_TIM_HANDLE htim3
#define MOTOR_L_TIM_CHANNEL TIM_CHANNEL_1
#define MOTOR_L_IN1_PORT GPIOE
#define MOTOR_L_IN1_PIN GPIO_PIN_10
#define MOTOR_L_IN2_PORT GPIOB
#define MOTOR_L_IN2_PIN GPIO_PIN_2

/* 底盘右轮 (Channel B): PWMB=PE11 (TIM1_CH2), BIN1=PE14, BIN2=PE15 */
#define MOTOR_R_TIM_HANDLE htim1
#define MOTOR_R_TIM_CHANNEL TIM_CHANNEL_2
#define MOTOR_R_IN1_PORT GPIOE
#define MOTOR_R_IN1_PIN GPIO_PIN_14
#define MOTOR_R_IN2_PORT GPIOE
#define MOTOR_R_IN2_PIN GPIO_PIN_15

/* 三路电机共用的 PWM 载波配置: 72MHz / (0+1) / (7199+1) = 10 kHz */
#define MOTOR_PWM_PSC 0U
#define MOTOR_PWM_ARR 7199U
#define MOTOR_DUTY_SCALE 10000  /* 逻辑控制占空比满量程: -10000 ~ +10000 */
#define MOTOR_PWM_SAFE_MAX 8500 /* 最大安全限幅 (约 85% 占空比)，留出余量防电源拉死 */
#define MOTOR_PWM_DEADZONE 0    /* 电机静摩擦死区补偿 (需要时可设如 200~400) */

/* 电机正转极性符号 (实车装调时若发现前进或摆臂方向反了，将对应宏改为 -1) */
#define MOTOR_LEFT_DIR_SIGN -1
#define MOTOR_RIGHT_DIR_SIGN -1
#define MOTOR_PEND_DIR_SIGN 1

/* 倒立摆专用有刷电机驱动 (PWM=PE13/TIM1_CH3, AIN2=PD9, AIN1=PD10, STBY=PD11) */
#define MOTOR_P_TIM_HANDLE htim1
#define MOTOR_P_TIM_CHANNEL TIM_CHANNEL_3
#define MOTOR_P_PWM_PORT GPIOE
#define MOTOR_P_PWM_PIN GPIO_PIN_13
#define MOTOR_P_IN1_PORT GPIOD
#define MOTOR_P_IN1_PIN GPIO_PIN_10
#define MOTOR_P_IN2_PORT GPIOD
#define MOTOR_P_IN2_PIN GPIO_PIN_9
#define MOTOR_P_STBY_PORT GPIOD
#define MOTOR_P_STBY_PIN GPIO_PIN_11

/* ============================= 霍尔编码器与机械测速参数 ============================= */
/* 底盘左轮正交编码器: TIM2 (PA0=CH1, PA1=CH2) */
#define ENCODER_L_TIM_HANDLE htim2
/* 底盘右轮正交编码器: TIM4 (PD12=CH1, PD13=CH2) */
#define ENCODER_R_TIM_HANDLE htim4
/* 倒立摆电机正交编码器: TIM8 (PC6=CH1, PC7=CH2) */
#define ENCODER_P_TIM_HANDLE htim8

/* 编码器计数极性符号 (手推小车向前走时左右轮计数应同为正；正驱摆杆电机时 ENCODER_PEND_SIGN 应使其增速为正) */
#define ENCODER_LEFT_SIGN 1
#define ENCODER_RIGHT_SIGN (-1)
#define ENCODER_PEND_SIGN (-1)

/* 旋转倒立摆串级控制积分/输出限幅 */
#define PENDULUM_MAX_TARGET_CPS 3500.0f   /* 外环直立环输出限幅: 目标电机转速上限 (counts/s)，保留满 PWM 救杆裕量 */
#define PENDULUM_ANGLE_INT_MAX 2500.0f    /* 外环倾角积分项限幅 (deg*tick)，留足余量以吸收静态倾角偏置并保持低于速度上限 */
#define PENDULUM_POS_ZERO_MAX_DEG 8.0f    /* 位置-倾角耦合引入的偏置角安全限幅 (deg) */
#define PENDULUM_POS_ZERO_K_MAX 0.05f     /* arm_pos_zero_k 调参上限 (deg/count) */
#define PENDULUM_VEL_INT_MAX 20000.0f     /* 内环速度误差积分项限幅 (纯 PI 结构下留足巡航静差裕量并防过度饱和) */
#define PENDULUM_SPEED_FILTER_ALPHA 0.45f /* TIM8 电机测速一阶低通滤波权重 (0~1) */

/* 底盘左右轮速闭环 PI (用于平稳循迹巡航，输出范围 -10000 ~ +10000) */
#define CHASSIS_WHEEL_KP 15.0f
#define CHASSIS_WHEEL_KI 1.2f
#define CHASSIS_WHEEL_FF_GAIN 0.0f /* 速度前馈系数: target_mm_s * FF -> PWM 基准 */

/* 底盘减速电机与轮子机械尺寸参数 (128 RPM, 减速比 46.877, 轮胎直径 65mm) */
#define WHEEL_DIAMETER_MM 65.0f
#define ENCODER_PPR 11.0f /* 霍尔编码器基础线数 (11线; 若实测为 13 线请改为 13.0f) */
#define MOTOR_GEAR_RATIO 46.877f
#define ENCODER_QUAD_MUL 4.0f /* 定时器 TI12 双边沿 4 倍频计数 */
#define ENCODER_COUNTS_PER_REV (ENCODER_PPR * MOTOR_GEAR_RATIO * ENCODER_QUAD_MUL)
#define WHEEL_SPEED_FILTER_ALPHA 0.35f /* 轮速一阶低通滤波权重 */

/* ============================= 0.96 寸 OLED (软件模拟 I2C) ============================= */
#define OLED_SCL_PORT GPIOB
#define OLED_SCL_PIN GPIO_PIN_11
#define OLED_SDA_PORT GPIOB
#define OLED_SDA_PIN GPIO_PIN_13
#define OLED_I2C_ADDR 0x78U /* SSD1306 7位地址 0x3C 左移1位后的写地址 */

/* ============================= WDD35D4 摆杆角位移传感器 (PA4 / ADC1_IN4) ============================= */
/* ADC1_IN4 (PA4) 与 55.5 Cycles 采样时间已由 Core/Src/adc.c MX_ADC1_Init 配置 */
#define ANGLE_ADC_HANDLE hadc1
#define ANGLE_ADC_SAMPLE_CNT 12U /* 单 5ms 周期连续采集 12 次，剔除最大/最小值后取平均 */
#define ANGLE_ADC_TIMEOUT_MS 2U
#define ANGLE_ADC_VREF 3.3f          /* ADC 参考电压 (传感器必须接板载 3.3V，严禁接 5V) */
#define ANGLE_ADC_MAX_COUNTS 4095.0f /* 12 位 ADC 满量程码值 */
#define ANGLE_ADC_CENTER_VAL 2047.5f /* 理论电中点参考码值，安装时应尽量使摆杆直立靠近此值 */

/* WDD35D4 有效电气行程与电气死区报警阈值 */
#define WDD35D4_ELECTRICAL_DEG 345.0f /* 传感器有效线性电气转角: 345° ± 2° (余下 ~15° 为死区) */
#define ANGLE_ADC_DEAD_LOW 25U        /* 接近 0V 电气死区边缘阈值 (<~2° 边界) */
#define ANGLE_ADC_DEAD_HIGH 4070U     /* 接近 3.3V 电气死区边缘阈值 */

/* 倾角极性、比例增益标定系数与一阶低通滤波参数 */
/* 倾角极性: 应保证向正向倾倒时 pendulum_angle_deg > 0，且电机正转朝倾倒方向追赶纠正 */
#define PENDULUM_ANGLE_SIGN (1.0f)
/* 增益微调系数: 默认 1.0f；若用 -30°/+30° 标准角度块标定，可调整此系数消除电气角公差 */
#define WDD35D4_GAIN_CORR (1.0f)
#define ANGLE_LPF_ALPHA 0.75f /* 角度低通滤波权重 (0~1，越大相位滞后越小) */
#define GYRO_LPF_ALPHA 0.28f  /* 差分角速度低通滤波权重 (抑制 1LSB 跳变经微分放大的毛刺) */
/* 安全保护与静态角度测试指标阈值 */
#define PENDULUM_FALL_ANGLE_DEG 38.0f    /* 运行中摆杆倾角超过 ±38° 判定失稳倾倒并急停所有电机 */
#define STATIC_ANGLE_DISPLAY_LIMIT 30.0f /* 竞赛静态测试范围: -30° ~ +30° (误差要求 <= 2°) */

/* ============================= 8 路数字灰度循迹传感器 ============================= */
/* 引脚从左到右排列: PA8, PC11, PD0, PD2, PD7, PB3, PB4, PB5；遇到黑线输出低电平 */
#define TRACK_BLACK_LEVEL GPIO_PIN_RESET
#define TRACK_SENSOR_NUM 8U

/* ============================= 视觉数字模块 (USART1) 与发挥部分绕行参数 ============================= */
/* USART1: PA9=TX, PA10=RX, 波特率由 CubeMX 配为 115200 8N1；
 * 数字帧格式 5 字节: 0xAA d1 d2 d3 0x55 (d1~d3=百/十/个位数值 0x00~0x09，非 ASCII) */
#define CAMERA_FRAME_HEAD 0xAAU
#define CAMERA_FRAME_TAIL 0x55U

/* 绕行轨迹参数：按车体 20×18cm、白纸 10×10cm、整块 100×100cm 白底设置
 * 流程：正常循迹识别到全白(白纸) -> 立即直线刹停等待数字识别 ->
 *       mod=0 直接直行压纸；mod=1/2 先沿原直线倒退留出转向净空，再矩形对称绕纸并回正锁定。 */
#define DETOUR_WHITE_CONFIRM_MS 30U      /* 连续全白消抖确认时间 (ms)，确认期间即直线减速刹停 */
#define DETOUR_WHITE_MAX_ERR 2.0f        /* 丢线前允许的最大 |line_error|，过滤偏出赛道边缘误触 */
#define DETOUR_CORNER_BLOCK_MS 500U      /* 检测到直角/横线后屏蔽全白停车的保护时间 (ms)，防 90° 弯误停 */
#define DETOUR_COOLDOWN_DIST_MM 500.0f   /* 单次绕行/过纸完成后再次允许全白停车的最小循迹里程 (mm) */
#define DETOUR_WAIT_DIGIT_TIMEOUT_MS 0U  /* 正常模式停车等待数字帧超时 (ms)，0=一直等待直到收到有效数字 */
#define DETOUR_PRE_DIGIT_TTL_MS 5000U    /* 遇全白前树莓派提前发来数字帧的有效保鲜时长 (ms)，适配单次发送 */
#define DETOUR_STOP_SETTLE_MS 200U       /* 正常模式纸前刹停最小稳停时长 (ms)，确保车体停稳后再倒退/起步 */
#define DETOUR_MOCK_WAIT_MS 1000U        /* 测试17 识别到全白后模拟视觉识别的停车时长 (ms) */
#define DETOUR_MOD0_MIN_MM 30.0f         /* mod=0 起步直行过纸至少走过此距离后再判定重新见黑线 (mm) */
#define DETOUR_BACKUP_MM 120.0f          /* mod=1/2 原地转向前的直线倒退距离 (mm)，使轮轴退至纸前净空区 */
#define DETOUR_BACKUP_SPEED_MM_S 100.0f  /* 倒退阶段目标速度 (mm/s)，保持平缓兼顾倒立摆稳定 */
#define DETOUR_PAPER_LEN_MM 100.0f       /* 白纸沿行进方向长度 (mm) */
#define DETOUR_LATERAL_MM 170.0f         /* 绕纸横向中心偏移: 纸半宽50 + 车半宽90 + 30mm余量 (mm) */
#define DETOUR_CLEAR_MM 150.0f           /* 纸前/纸后原地转向净空 (>= 车对角线半径134.5mm) */
#define DETOUR_SPEED_MM_S 150.0f         /* 绕行与找线速度 (mm/s) */
#define DETOUR_TURN_SPEED_MM_S 80.0f     /* 原地差速转向的轮速 (mm/s) */
#define DETOUR_TURN_MIN_SPEED_MM_S 35.0f /* 原地转向接近目标角时的最低轮速 (mm/s)，防过冲 */
#define DETOUR_TURN_SLOW_DEG 20.0f       /* 原地转向末端线性减速区间 (deg) */
#define DETOUR_TURN_TOL_DEG 2.0f         /* 转到位角度容差 (deg) */
#define DETOUR_WHEEL_BASE_MM 150.0f      /* 左右轮中心距(差速转向半径)，实车实测后修改 */
#define DETOUR_HEADING_KP 120.0f         /* 直行/倒退段航向保持比例 (mm/s per rad)，0=关闭航向修正 */
#define DETOUR_TURN_TIMEOUT_MS 2800U     /* 单次原地 90° 转向超时 (ms)，留足加速与减速余量 */
#define DETOUR_REJOIN_MIN_MM 40.0f       /* 垂直回线至少走过此距离后再允许压线触发，防刚转完误触 */
#define DETOUR_REJOIN_MAX_MM 250.0f      /* 垂直回线最大横移里程 (mm)，略大于 DETOUR_LATERAL_MM 防止冲出白底 */
#define DETOUR_SENSOR_OFFSET_MM 55.0f    /* 压线后补走的前伸距 (mm)，使左右轮轴中心落到黑线附近再原地回正 */
#define DETOUR_ALIGN_LOCK_DEG 35.0f      /* 原地回正阶段 |航向|<=此角度且中区 4 路压线即提前锁定交还循迹 */
#define TEST_DETOUR_MOD3 1U              /* 测试17 上电默认模拟识别的模3动作: 0直行/1左绕/2右绕 */

/* ============================= 默认控制参数与跑道规则参数 ============================= */
/* 旋转倒立摆串级外环：摆杆倾角 PID + 水平臂位置 P -> 输出电机目标转速 (counts/s) */
#define DEFAULT_UPRIGHT_KP 190.0f
#define DEFAULT_UPRIGHT_KI 1.3f
#define DEFAULT_UPRIGHT_KD 4.0f
/* 水平臂位置回中 Kp: >0 将摆臂拉回启动朝向; =0 允许沿滑环自由 360° 旋转 */
#define DEFAULT_ARM_POS_KP 1.5f
/* 外环位置-倾角耦合积分系数 (deg/count): >0 且 arm_pos_kp>0 时自动吸收静态零点偏移，0=关闭 */
#define DEFAULT_ARM_POS_ZERO_K 0.0008f

/* 旋转倒立摆串级内环：TIM8 编码器电机速度闭环 PI -> 输出 PWM (-10000~10000) */
#define DEFAULT_VELOCITY_KP 3.50f
#define DEFAULT_VELOCITY_KI 0.20f

/* 底盘循迹转向环 PD (输出为左右轮差速偏移量 mm/s) */
#define DEFAULT_TURN_KP -250.0f
#define DEFAULT_TURN_KD -1.0f
/* 转向极性: 若实际跑偏左时反而向右打方向，请将此宏改为 -1.0f */
#define TURN_OUTPUT_SIGN (1.0f)

/* 连续锐角/急弯开环自转参数（中间4路压线<=3且单侧最外路压线时触发：一轮正转 +220、另一轮反转 -180） */
#define SHARP_TURN_TIME_MS 1700U          /* 开环急弯自转持续时长 (ms)，按需调整此宏控制转弯角度；0=关闭 */
#define SHARP_TURN_FWD_SPEED_MM_S 220.0f  /* 开环急弯自转正转轮目标速度 (mm/s) */
#define SHARP_TURN_REV_SPEED_MM_S 50.0f  /* 开环急弯自转反转轮目标速度大小 (mm/s，实际输出为负) */
#define SHARP_TURN_COOLDOWN_MS 400U       /* 单次开环自转结束后的防连续误触发冷却时间 (ms) */

/* 默认零点、基础巡航速度与正方形赛道判定阈值 */
/* 本车实测摆杆竖直最高点原始角: ADC=1955 / 1.575V / raw=-7.79°，
 * 故把软件零点设为 -7.79°，闭环时 pendulum_angle_deg = raw - (-7.79) 在最高点正好为 0° */
#define DEFAULT_ZERO_ANGLE_DEG (-7.79f)
#define DEFAULT_BASE_SPEED_MM_S 220.0f
#define DEFAULT_LAP_DISTANCE_MM 2800.0f    /* 完赛固定里程阈值 (mm)，唯一完赛停车条件（可在 OLED 调参页在线微调） */
#define CORNER_DETECT_MIN_BITS 3U          /* 单侧 >=3 路黑线且对侧边缘白底视为直角特征（仅用于显示计数） */
#define CORNER_COOLDOWN_MS 600U            /* 同一直角拐角防重复计数冷却时间 (ms) */
#define LAP_FINISH_BRAKE_MS 180U           /* 到达固定里程后先底盘 0 速主动刹停时长 (ms)，再切断三路电机防惯性滑行 */

/* ============================= 片内 Flash 掉电保存参数区 ============================= */
/* STM32F103VET6 共 512KB Flash (256 页 × 2KB/页)，使用最后一页 0x0807F800 保存参数 */
#define FLASH_PARAM_PAGE_ADDR 0x0807F800U
#define FLASH_PARAM_MAGIC 0x584D3139UL /* 魔数校验标识 "XM19" */

/* 兼容部分编译器未默认导出 M_PI 的情形 */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#endif
/* __APP_CONFIG_H__ */
