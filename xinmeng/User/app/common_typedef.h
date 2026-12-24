/**
 * @file    common_typedef.h
 * @brief   跨层共享枚举与核心数据结构定义（app / mw / hal 三层统一数据契约）
 */
#ifndef __COMMON_TYPEDEF_H__
#define __COMMON_TYPEDEF_H__

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ================================ 系统状态与菜单枚举 ================================ */

/**
 * @brief 小车与倒立摆全局运行状态机
 */
typedef enum
{
    SYS_STATE_INIT = 0, /* 上电初始化与传感器初始校准阶段 */
    SYS_STATE_READY,    /* 待机状态：实时更新倾角与 OLED 显示，所有电机关闭 */
    SYS_STATE_RUNNING,  /* 闭环运行中：倒立摆平衡控制 + 循迹（或纯平衡模式） */
    SYS_STATE_STOP,     /* 手动按键/串口急停状态：电机关闭，仍保留传感器实时读取 */
    SYS_STATE_FALLEN,   /* 倒地保护停机：摆杆倾角超过 PENDULUM_FALL_ANGLE_DEG 触发 */
    SYS_STATE_FINISHED, /* 完赛自动停车：跑完一圈正方形黑线并停稳 */
    SYS_STATE_ERROR     /* 硬件故障：如角度传感器 ADC 采集持续异常 */
} sys_state_t;

/**
 * @brief OLED 三页交互界面编号
 */
typedef enum
{
    SCREEN_MODE_HOME = 0, /* 主页面：倾角、ADC 原值、运行状态、圈数/里程 */
    SCREEN_MODE_PARAMS,   /* 调参页面：在线修改 12 项控制参数及运行模式 */
    SCREEN_MODE_SENSOR    /* 调试页面：WDD35D4 原值/电压、轮速、TIM8 计数、8 路循迹状态 */
} screen_mode_t;

/**
 * @brief 发车运行模式选择
 */
typedef enum
{
    RUN_MODE_TRACK = 0, /* 正常循迹模式：倒立摆直立 + 差速循迹 + 直角/里程计圈停车 */
    RUN_MODE_BALANCE    /* 纯平衡调试模式：底盘左右轮锁零静止，仅原地调节倒立摆直立参数 */
} run_mode_t;

/**
 * @brief 4 个独立按键编号映射 (PC0~PC3)
 */
typedef enum
{
    KEY_1 = 0, /* PC0: 启动 / 急停 */
    KEY_2,     /* PC1: 页面切换 / 调参项切换 */
    KEY_3,     /* PC2: 参数增大 / 零点标定 / 模式切换 */
    KEY_4,     /* PC3: 参数减小 / 重载或保存参数到 Flash */
    KEY_NUM
} key_id_t;

/**
 * @brief 按键消抖后的实时物理状态
 */
typedef enum
{
    KEY_RELEASE = 0,
    KEY_SHORT_PRESS,
    KEY_LONG_PRESS
} key_state_t;

/* ================================ 传感器与滤波器结构 ================================ */

/**
 * @brief WDD35D4 摆杆角度传感器采样与微分滤波状态
 */
typedef struct
{
    uint16_t raw_adc;    /* 12 位 ADC 去极值采样均值 (0~4095) */
    float raw_voltage;   /* 换算电压值 (0~3.3V) */
    float raw_angle_deg; /* 未减 zero_angle_deg 前的原始机械倾角 (deg) */

    float pendulum_angle_deg; /* 减去 zero_angle_deg 后的有效摆杆倾角 (deg, 竖直为 0) */
    float pendulum_gyro_dps;  /* 角度相邻周期差分+低通滤波后的摆杆角速度 (deg/s) */
    uint8_t in_deadzone;      /* 1=处于电位器首尾约 15° 电气死区边缘 */
    uint8_t calibrated;       /* 1=上电 ADC 采样与角速度初值滤波已就绪 */
} attitude_state_t;

/**
 * @brief 8 路数字灰度循迹传感器解算状态
 */
typedef struct
{
    uint8_t bits;           /* 8 位采样掩码：bit7=最左(PB5) ... bit0=最右(PA8)，1 表示压黑线 */
    uint8_t active_count;   /* 当前同时压到黑线的传感器路数 (0~8) */
    float line_error;       /* 加权赛道偏差（负=车身偏右/黑线在左，正=车身偏左/黑线在右） */
    float last_valid_error; /* 最近一次有黑线时的偏差（用于短暂脱线时保持原转向） */
    uint8_t line_lost;      /* 1=全部 8 路均在白底，处于丢线状态 */
    uint8_t corner_dir;     /* 直角弯特征：0=无, 1=左直角, 2=右直角 */
    uint8_t cross_line;     /* 1=检测到横向起跑/终点全黑线特征 */
} track_state_t;

/**
 * @brief 通用一阶低通滤波器上下文
 */
typedef struct
{
    float alpha;      /* 当前样本权重 (0~1) */
    float prev_value; /* 上一次滤波输出 */
} low_pass_filter_t;

/* ================================ PID 与控制状态结构 ================================ */

/**
 * @brief 通用位置式 PID 控制器数据结构
 */
typedef struct
{
    float kp;               /* 比例系数 */
    float ki;               /* 积分系数 */
    float kd;               /* 微分系数 */

    float target;           /* 期望目标值 */
    float current;          /* 当前反馈值 */
    float error;            /* 本次误差 (target - current) */
    float error_prev;       /* 上次误差（用于计算微分增量） */
    float error_sum;        /* 误差积分累积和 */
    float integral_limit;   /* 积分抗饱和绝对值上限 */

    float output;           /* 本次限幅后的控制输出 */
    float output_max;       /* 输出上限 */
    float output_min;       /* 输出下限 */
} pid_controller_t;

/**
 * @brief 可通过按键/蓝牙调参并掉电保存至 Flash 的控制参数集合
 */
typedef struct
{
    float upright_kp;      /* 倒立摆外环直立 Kp (deg -> 目标电机转速 counts/s) */
    float upright_ki;      /* 倒立摆外环直立 Ki (deg*tick -> counts/s，补偿静差并维持角加速度) */
    float upright_kd;      /* 倒立摆外环阻尼 Kd (deg/s -> 目标电机转速 counts/s) */
    float arm_pos_kp;      /* 外环水平臂位置回中 Kp (counts -> counts/s，设为 0 则不拉回初始朝向) */
    float arm_pos_zero_k;  /* 外环位置-倾角耦合积分系数 (deg/count，>0 且 arm_pos_kp>0 时自动吸收静态零点偏移，0=关闭) */
    float velocity_kp;     /* 倒立摆内环 TIM8 电机速度闭环 Kp */
    float velocity_ki;     /* 倒立摆内环 TIM8 电机速度闭环 Ki */
    float turn_kp;         /* 循迹转向外环 Kp (line_error -> 左右轮差速 mm/s) */
    float turn_kd;         /* 循迹转向外环 Kd */
    float zero_angle_deg;  /* 摆杆机械直立零点偏移角 (deg) */
    float base_speed_mm_s; /* 循迹基础巡航线速度 (mm/s) */
    float lap_distance_mm; /* 跑道单圈目标总里程 (mm) */
} ctrl_params_t;

/**
 * @brief 控制环路实时观测量与执行输出记录
 */
typedef struct
{
    int16_t encoder_cnt_l;     /* 本 5ms 周期左轮编码器脉冲增量 (TIM2) */
    int16_t encoder_cnt_r;     /* 本 5ms 周期右轮编码器脉冲增量 (TIM4) */
    int16_t encoder_cnt_p;     /* 本 5ms 周期摆杆电机编码器脉冲增量 (TIM8) */
    int32_t pendulum_pos_cnt;  /* 摆杆电机相对启动时刻的累计脉冲位置 (TIM8) */
    float pendulum_target_cps; /* 串级外环下发的摆杆电机目标转速 (counts/s) */
    float pendulum_speed_cps;  /* TIM8 实测并低通滤波后的摆杆电机当前转速 (counts/s) */
    float angle_err_sum;       /* 外环倾角积分观测值 (s_angle_err_sum) */
    float vel_err_integral;    /* 内环速度积分观测值 (s_vel_err_integral) */
    float pos_zero_bias_deg;   /* 外环位置-倾角耦合偏置观测值 (deg) */

    float wheel_speed_l;    /* 左轮实时线速度 (mm/s) */
    float wheel_speed_r;    /* 右轮实时线速度 (mm/s) */
    float forward_speed;    /* 底盘左右轮平均前进线速度 (mm/s) */
    float odom_distance_mm; /* 发车后累计行进里程 (mm) */

    int32_t upright_pwm;  /* 外环直立输出调试观测值 (counts/s) */
    int32_t velocity_pwm; /* 内环速度闭环输出调试观测值 */
    int32_t turn_pwm;     /* 循迹差速转向偏移调试值 */
    int32_t motor_pwm_l;  /* 实际下发到底盘左轮的 PWM (-10000~10000) */
    int32_t motor_pwm_r;  /* 实际下发到底盘右轮的 PWM (-10000~10000) */
    int32_t motor_pwm_p;  /* 实际下发到倒立摆电机的 PWM (-10000~10000) */

    uint8_t corner_count; /* 已通过 90° 直角弯道计数 */
    uint32_t run_time_ms; /* 本轮发车累计运行时间 (ms) */
} pendulum_ctrl_state_t;

/* ================================ 系统全局运行状态 ================================ */

/**
 * @brief 系统全局状态、UI 状态与硬件诊断标志
 */
typedef struct
{
    volatile sys_state_t state;   /* 当前系统状态 (ISR 与主循环共同访问) */
    volatile run_mode_t run_mode; /* 当前发车模式 (循迹 / 纯平衡) */
    screen_mode_t screen_mode;    /* 当前 OLED 显示页面 */
    uint8_t param_select_idx;     /* 调参页光标选中的参数序号 (0~12) */

    volatile uint32_t tick_ms;      /* 主循环更新的系统毫秒时间戳 (HAL_GetTick) */
    volatile uint32_t ctrl_isr_cnt; /* TIM6 5ms 中断累计触发次数 (用于核查中断是否正常运行) */
    uint32_t buzzer_until_ms;       /* 蜂鸣器非阻塞响铃截止时间戳 */
    uint32_t led_blink_tick_ms;     /* LED 闪烁翻转节拍时间戳 */

    uint8_t sensor_fault;     /* 1=WDD35D4 角度传感器 ADC 采集故障 */
    uint8_t flash_loaded;     /* 1=开机时成功从片内 Flash 恢复过历史参数 */
    uint8_t flash_saved_flag; /* 1=最近一次参数修改已保存至 Flash (HOME 页显示 '*') */

    /* ===== 视觉数字识别结果 (USART1 帧 AA d1 d2 d3 55) ===== */
    uint8_t digit_valid; /* 1=已收到至少一帧有效三位数 */
    uint8_t digit_d1;    /* 百位 0~9 */
    uint8_t digit_d2;    /* 十位 0~9 */
    uint8_t digit_d3;    /* 个位 0~9 */
    uint8_t digit_mod3;  /* 三位数模 3 结果 0~2 */
} system_status_t;

#endif /* __COMMON_TYPEDEF_H__ */
