/**
 * @file    mw_detour.h
 * @brief   发挥部分：全白纸前停车 + 数字模 3 绕行状态机接口（编码器航迹推算 + 倒退净空 + 差速转向）
 */
#ifndef __MW_DETOUR_H__
#define __MW_DETOUR_H__

#include "common_typedef.h"

/**
 * @brief 初始化/复位绕行状态机（清状态、冷却里程与累计附加里程，默认关闭模拟识别）
 */
void mw_detour_reset(void);

/**
 * @brief 配置全白停车后的模拟识别模式（供测试 17 使用；正常模式保持 enable=0）
 * @param enable  1=识别到全白停车 wait_ms 后自动执行 mod3；0=停车等待 mw_detour_trigger()
 * @param mod3    模拟模 3 动作: 0=直行压过, 1=左侧绕行, 2=右侧绕行
 * @param wait_ms 模拟识别停车等待时长 (ms)
 */
void mw_detour_set_mock(uint8_t enable, uint8_t mod3, uint32_t wait_ms);

/**
 * @brief 收到一帧视觉数字识别结果后调用；当车正停在白纸前 (DET_WAIT_DIGIT) 时触发对应动作
 * @param mod3 三位数模 3 结果: 0=直行压过, 1=左侧绕行, 2=右侧绕行
 */
void mw_detour_trigger(uint8_t mod3);

/**
 * @brief 5ms 控制步内推进绕行状态机
 * @param dl_mm       本拍左轮前进位移 (mm, 前向为正)
 * @param dr_mm       本拍右轮前进位移 (mm, 前向为正)
 * @param dt_s        本拍控制周期 (s)
 * @param trk         当前 8 路循迹状态
 * @param target_vl   [out] 绕行状态机要求左轮目标线速度 (mm/s)
 * @param target_vr   [out] 绕行状态机要求右轮目标线速度 (mm/s)
 * @return 1=绕行状态机接管底盘轮速目标, 0=仍由正常循迹 PD 控制
 */
uint8_t mw_detour_step(float dl_mm,
                       float dr_mm,
                       float dt_s,
                       const track_state_t *trk,
                       float *target_vl,
                       float *target_vr);

/**
 * @brief 绕行流程是否在占用中（含纸前停车等待数字阶段与倒退/绕纸/回正全流程）
 * @return 1=占用中（此时屏蔽直角弯计数/完赛判定）, 0=空闲
 */
uint8_t mw_detour_busy(void);

/**
 * @brief 获取当前绕行状态编号（调试用，0=IDLE）
 */
uint8_t mw_detour_get_state(void);

/**
 * @brief 获取历次绕行累计的“多余里程”(mm)，用于修正一圈里程判定
 */
float mw_detour_lap_extra_mm(void);

#endif /* __MW_DETOUR_H__ */
