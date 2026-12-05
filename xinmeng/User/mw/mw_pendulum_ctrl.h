/**
 * @file    mw_pendulum_ctrl.h
 * @brief   倒立摆串级平衡控制与底盘差速循迹闭环中间件接口声明
 */
#ifndef __MW_PENDULUM_CTRL_H__
#define __MW_PENDULUM_CTRL_H__

#include "common_typedef.h"

/**
 * @brief 初始化控制模块（复位内部积分器、编码器计数值并停转所有电机）
 */
void mw_pendulum_ctrl_init(pendulum_ctrl_state_t *ctrl);

/**
 * @brief 重置运行时累计状态（发车前调用，清空位置、里程、积分累积与转角计数）
 */
void mw_pendulum_ctrl_reset(pendulum_ctrl_state_t *ctrl);

/**
 * @brief 5ms 固定周期控制单步更新（测速、里程计、直立外环/速度内环、循迹闭环、落杆与完赛停车保护）
 */
void mw_pendulum_ctrl_step_5ms(system_status_t *sys,
                               const ctrl_params_t *params,
                               const attitude_state_t *att,
                               const track_state_t *trk,
                               pendulum_ctrl_state_t *ctrl);

#endif /* __MW_PENDULUM_CTRL_H__ */
