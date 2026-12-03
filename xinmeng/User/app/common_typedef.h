#ifndef __COMMON_TYPEDEF_H__
#define __COMMON_TYPEDEF_H__

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ================================ 系统与菜单状态 ================================ */

typedef enum
{
    SYS_STATE_INIT = 0,     /* 初始化与静止校准中 */
    SYS_STATE_READY,        /* 待机（实时检测并显示摆杆倾角，电机关闭） */
    SYS_STATE_RUNNING,      /* 倒立摆平衡 + 循迹运行中 */
    SYS_STATE_STOP,         /* 手动停止（电机关闭，倾角仍实时更新） */
    SYS_STATE_FALLEN,       /* 摆杆超限倾倒保护停机 */
    SYS_STATE_FINISHED,     /* 完成一圈循迹自动停车 */
    SYS_STATE_ERROR         /* 硬件故障（如 MPU6050 通信异常） */
} sys_state_t;

typedef enum
{
    SCREEN_MODE_HOME = 0,   /* 主界面：倾角、系统状态、圈数/路程 */
    SCREEN_MODE_PARAMS,     /* 调参界面：PID、零点、基础速度、运行模式 */
    SCREEN_MODE_SENSOR      /* 传感器调试界面：8路循迹、Pitch/Roll、编码器 */
} screen_mode_t;

typedef enum
{
    RUN_MODE_TRACK = 0,     /* 正常循迹模式：直立 + 速度 + 8路循迹 + 计圈停车 */
    RUN_MODE_BALANCE        /* 纯平衡模式：原地直立平衡，不循迹、不计圈、不自动停车 */
} run_mode_t;

typedef enum
{
    KEY_1 = 0,              /* PC0: 启动 / 急停 */
    KEY_2,                  /* PC1: 页面切换 / 调参项切换 */
    KEY_3,                  /* PC2: 参数+ / 零点校准 */
    KEY_4,                  /* PC3: 参数- / 保存Flash */
    KEY_NUM
} key_id_t;

typedef enum
{
    KEY_RELEASE = 0,
    KEY_SHORT_PRESS,
    KEY_LONG_PRESS
} key_state_t;

/* ================================ 传感器与滤波器 ================================ */

typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp_raw;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu6050_raw_t;

typedef struct
{
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    float pitch_deg;        /* 绕 Y 轴俯仰角 (deg) */
    float roll_deg;         /* 绕 X 轴横滚角 (deg) */
    float yaw_deg;          /* Z 轴积分偏航角 (deg) */

    float pendulum_angle_deg; /* 根据安装轴向与零偏算出的有效摆杆倾角 (deg) */
    float pendulum_gyro_dps;  /* 有效摆杆角速度 (deg/s) */
    uint8_t calibrated;       /* 静止零偏校准完成标志 */
} attitude_state_t;

typedef struct
{
    uint8_t bits;           /* bit7=最左(PB5) ... bit0=最右(PA8)，1=黑线 */
    uint8_t active_count;   /* 当前压黑线的传感器数量 */
    float line_error;       /* 循迹加权偏差（负=偏左需左转，正=偏右需右转） */
    float last_valid_error; /* 最近一次有效黑线偏差（丢线延续转向用） */
    uint8_t line_lost;      /* 1=全部传感器脱线（白底） */
    uint8_t corner_dir;     /* 0=无拐角, 1=左直角特征, 2=右直角特征 */
    uint8_t cross_line;     /* 1=检测到横向起跑/终点全黑线特征 */
} track_state_t;

typedef struct
{
    float alpha;
    float prev_value;
} low_pass_filter_t;

/* ================================ PID 与控制状态 ================================ */

typedef struct
{
    float kp;
    float ki;
    float kd;

    float target;
    float current;
    float error;
    float error_prev;
    float error_sum;
    float integral_limit;

    float output;
    float output_max;
    float output_min;
} pid_controller_t;

typedef struct
{
    float upright_kp;       /* 外环直立 Kp (deg -> 目标转速 counts/s) */
    float upright_ki;       /* 外环直立 Ki (deg*tick -> 目标转速 counts/s, 维持角加速度) */
    float upright_kd;       /* 外环直立 Kd (deg/s -> 目标转速 counts/s) */
    float arm_pos_kp;       /* 外环水平臂位置回中 Kp (counts -> counts/s, 0=自由360度) */
    float velocity_kp;      /* 内环 TIM8 电机速度闭环 Kp */
    float velocity_ki;      /* 内环 TIM8 电机速度闭环 Ki */
    float turn_kp;          /* 循迹转向环 Kp (line_error -> 轮速差 mm/s) */
    float turn_kd;          /* 循迹转向环 Kd */
    float zero_angle_deg;   /* 摆杆机械直立零点偏移 (deg) */
    float base_speed_mm_s;  /* 基础循迹目标速度 (mm/s) */
    float lap_distance_mm;  /* 一圈目标里程 (mm) */
} ctrl_params_t;

typedef struct
{
    int16_t encoder_cnt_l;      /* 本周期左轮编码器脉冲增量 (TIM2) */
    int16_t encoder_cnt_r;      /* 本周期右轮编码器脉冲增量 (TIM4) */
    int16_t encoder_cnt_p;      /* 本周期摆杆电机编码器脉冲增量 (TIM8) */
    int32_t pendulum_pos_cnt;   /* 摆杆电机累计脉冲位置 (TIM8) */
    float pendulum_target_cps;  /* 外环输出的目标电机转速 (counts/s) */
    float pendulum_speed_cps;   /* TIM8 实测电机转速 (counts/s, 滤波后) */

    float wheel_speed_l;        /* 左轮线速度 (mm/s) */
    float wheel_speed_r;        /* 右轮线速度 (mm/s) */
    float forward_speed;        /* 底盘平均前进线速度 (mm/s) */
    float odom_distance_mm;     /* 累计行进里程 (mm) */

    int32_t upright_pwm;        /* 外环直立输出调试值 (counts/s) */
    int32_t velocity_pwm;       /* 内环速度闭环输出调试值 */
    int32_t turn_pwm;           /* 循迹转向环差速输出 */
    int32_t motor_pwm_l;        /* 最终下发左轮 PWM (-10000~10000) */
    int32_t motor_pwm_r;        /* 最终下发右轮 PWM (-10000~10000) */
    int32_t motor_pwm_p;        /* 最终下发倒立摆电机 PWM (-10000~10000) */

    uint8_t corner_count;       /* 已通过直角弯计数 */
    uint32_t run_time_ms;       /* 本轮循迹运行计时 (ms) */
} pendulum_ctrl_state_t;

/* ================================ 系统全局状态 ================================ */

typedef struct
{
    volatile sys_state_t state;
    volatile run_mode_t run_mode;
    screen_mode_t screen_mode;
    uint8_t param_select_idx;

    volatile uint32_t tick_ms;       /* 系统毫秒计数 (SysTick/HAL_GetTick) */
    volatile uint32_t ctrl_isr_cnt;  /* 5ms 控制中断累计次数 */
    uint32_t buzzer_until_ms;        /* 蜂鸣器非阻塞响铃截止时间戳 */
    uint32_t led_blink_tick_ms;      /* LED 闪烁节拍时间戳 */

    uint8_t imu_fault;               /* 1=MPU6050 通信异常 */
    uint8_t flash_loaded;            /* 1=成功从 Flash 加载已保存参数 */
    uint8_t flash_saved_flag;        /* 最近一次保存 Flash 标志 */
} system_status_t;

#endif /* __COMMON_TYPEDEF_H__ */
