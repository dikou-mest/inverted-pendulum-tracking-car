/**
 * @file    app_system.h
 * @brief   应用层系统调度接口声明与全局运行对象导出
 */
#ifndef __APP_SYSTEM_H__
#define __APP_SYSTEM_H__

#include "common_typedef.h"
#include "main.h"

extern system_status_t g_sys_status;        /* 系统状态、模式、滴答计时及故障标志 */
extern ctrl_params_t g_ctrl_params;         /* PID、零点与巡航跑道可调参数 */
extern attitude_state_t g_attitude;         /* WDD35D4 摆杆角度、电压与差分角速度 */
extern track_state_t g_track;               /* 8 路灰度循迹采集与直角特征状态 */
extern pendulum_ctrl_state_t g_ctrl_state;  /* 编码器测速、里程计与各环 PWM 输出状态 */

/**
 * @brief 系统总初始化（加载 Flash 参数、外设初始化、启动 TIM6 5ms 控制中断）
 */
void system_init(void);

/**
 * @brief 主循环调度函数（按键响应、声光状态提示、蓝牙指令轮询、OLED 刷新）
 */
void system_update(void);

/**
 * @brief 请求启动闭环平衡与循迹控制（会检查传感器状态、死区及倾角安全范围）
 * @return 1=允许启动并切换至 SYS_STATE_RUNNING; 0=条件不满足被拒绝启动
 */
uint8_t system_request_start(void);

/**
 * @brief 立即请求停机并切换为手动停止状态 SYS_STATE_STOP
 */
void system_request_stop(void);

#endif /* __APP_SYSTEM_H__ */
