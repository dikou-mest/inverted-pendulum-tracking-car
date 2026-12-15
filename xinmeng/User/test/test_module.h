/**
 * @file    test_module.h
 * @brief   分模块单元测试框架接口声明（仿 car_v1.0 的 debug.h / cyt4bb7_test 用法）
 * @note    使用方式：
 *          1. 在 app_config.h 中设置 APP_TEST_ENABLE = 1，并把 APP_TEST_TYPE 改为要跑的测试编号；
 *          2. 编译下载后主循环会每拍调用一次 app_test_run()，各测试函数内部用 static init_flag
 *             完成一次性初始化；测试日志同时输出到 USART1 (PA9=TX, 115200bps，测试主控制台，
 *             接 USB-TTL 查看) 与 USART2 (PA2/PA3, 230400bps，蓝牙日志镜像)，其中 TEST_UART
 *             的收发在 USART1 PA9/PA10 上完成；
 *          3. 测完把 APP_TEST_ENABLE 改回 0 即恢复整车正常模式（system_init + TIM6 5ms 闭环）。
 *
 *          单元测试模式下 main() 不会调用 system_init()，因此 TIM6 5ms 闭环中断不会启动，
 *          除 TEST_PIT_5MS / TEST_PENDULUM_CTRL 外不会自动驱动电机，避免与测试代码抢控制权。
 */
#ifndef __TEST_MODULE_H__
#define __TEST_MODULE_H__

#include "common_typedef.h"

/**
 * @brief 单元测试项目编号（与 app_config.h 中 APP_TEST_TYPE 的取值一一对应）
 */
typedef enum
{
    TEST_NONE = 0,             /* 正常整车模式（不执行单元测试） */
    TEST_UART = 1,             /* USART1 (PA9=TX, PA10=RX, 115200) 心跳 + 回显收发测试 */
    TEST_LED = 2,              /* 板载 LED (PB15) 闪烁测试 */
    TEST_KEY = 3,              /* 4 路独立按键 (PC0~PC3) 消抖与短/长按事件测试 */
    TEST_BUZZER = 4,           /* 有源蜂鸣器 (PA7，低电平触发) 间歇发声测试 */
    TEST_ANGLE_ADC = 5,        /* WDD35D4 角度传感器 PA4/ADC1_IN4 原值/电压/角度/死区测试 */
    TEST_ATTITUDE = 6,         /* 姿态解算：一阶低通倾角 + 差分角速度测试 */
    TEST_TRACK = 7,            /* 8 路数字灰度循迹位图/偏差/直角/横线识别测试 */
    TEST_ENCODER = 8,          /* TIM2/TIM4/TIM8 三路编码器增量与速度换算测试 */
    TEST_MOTOR = 9,            /* TB6612 三路电机 (左/右/摆) 正反转顺序测试 */
    TEST_OLED = 10,            /* 0.96 寸 SSD1306 OLED 显示测试 */
    TEST_FLASH = 11,           /* 片内 Flash 参数保存/读取/校验测试（自动备份并还原原参数） */
    TEST_PEND_SPEED_PID = 12,  /* 倒立摆电机 TIM8 速度内环 PI 闭环测试（FireWater 输出: 当前速度,目标速度,PWM） */
    TEST_WHEEL_SPEED_PID = 13, /* 底盘左右轮前馈 + PI 速度闭环（FireWater 6 通道: 左实际,左目标,左PWM,右实际,右目标,右PWM） */
    TEST_PENDULUM_CTRL = 14,   /* 倒立摆串级直立控制（仅摆杆通道，TIM6 5ms 中断，FireWater 6 通道输出） */
    TEST_PIT_5MS = 15,         /* TIM6 5ms (200Hz) 中断节拍与采样/控制调度链路测试 */
    TEST_TRACK_FOLLOW = 16     /* 底盘纯循迹闭环测试（车轮循迹，KEY1 启停，FireWater 8 通道输出） */
} test_type_t;

/**
 * @brief 单元测试统一入口：在主循环中反复调用，每次推进一步 type 指定的测试
 * @param type 测试项目编号（见 test_type_t）
 */
void app_test_run(test_type_t type);

#endif /* __TEST_MODULE_H__ */
