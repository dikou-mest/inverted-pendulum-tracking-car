# inverted-pendulum-tracking-car

第十九届“芯梦启航”高年级组智能小车类竞赛（一阶倒立摆循迹识别小车）代码仓库。

## 工程结构（三层架构）

- `xinmeng/Core/`：STM32CubeMX 生成的外设与启动框架（MCU：`STM32F103VET6`，`72 MHz`）
- `xinmeng/MDK-ARM/`：EIDE / Keil MDK 工程配置（`ARMCLANG 6`，`512 KB Flash / 64 KB RAM`）
- `xinmeng/User/app/`（应用层）：
  - `app_config.h`：引脚定义、机械参数、控制周期与默认 PID 参数
  - `common_typedef.h`：系统状态、菜单页面、传感器与控制状态结构体
  - `app_system.c/.h`：系统初始化、声光提示、按键处理、OLED 刷新与蓝牙指令调度
- `xinmeng/User/mw/`（中间层）：
  - `mw_interrupt.c/.h`：`TIM6` 5 ms（200 Hz）固定周期控制中断
  - `mw_attitude.c/.h`：WDD35D4 角度采集、一阶低通平滑与差分角速度滤波
  - `mw_pendulum_ctrl.c/.h`：旋转倒立摆串级控制（外环倾角 PID + 水平臂位置 P → 内环 `TIM8` 速度闭环 PI）及底盘差速循迹控制
  - `mw_pid.c/.h`：通用限幅 PID 控制器
- `xinmeng/User/hal/`（硬件抽象层）：
  - `hal_motor.c/.h`：TB6612 三路电机驱动（10 kHz PWM）
  - `hal_encoder.c/.h`：`TIM2` / `TIM4` / `TIM8` 正交编码器读取
  - `hal_angle.c/.h`：`ADC1_IN4 (PA4)` 轮趣 WDD35D4 角位移传感器过采样与去极值平均驱动
  - `hal_track.c/.h`：8 路数字灰度循迹、直角拐角与横线识别
  - `hal_oled.c/.h`：0.96 寸 SSD1306 软件 I2C 驱动与三页菜单显示
  - `hal_gpio.c/.h`：LED、低电平触发蜂鸣器、4 按键消抖扫描
  - `hal_uart.c/.h`：蓝牙串口 `USART2` 收发与调试指令解析
  - `hal_flash.c/.h`：片内 Flash 末页（`0x0807F800`）参数掉电保存
- `xinmeng/User/test/`（模块单元测试）：
  - `test_module.c/.h`：分模块硬件自检框架，统一入口 `app_test_run(test_type_t)`，仿 `car_v1.0` 的 `cyt4bb7_test(type)` 用法

## 硬件引脚分配

| 模块 | 引脚 / 外设 | 说明 |
| :--- | :--- | :--- |
| 底盘左轮（A 路） | `PA6 (TIM3_CH1)`, `PE10 (AIN1)`, `PB2 (AIN2)`, `PE9 (STBY)` | 编码器 `TIM2 (PA0/PA1)` |
| 底盘右轮（B 路） | `PE11 (TIM1_CH2)`, `PE14 (BIN1)`, `PE15 (BIN2)`, `PE9 (STBY)` | 编码器 `TIM4 (PD12/PD13)` |
| 倒立摆电机 | `PE13 (TIM1_CH3)`, `PD10 (AIN1)`, `PD9 (AIN2)`, `PD11 (STBY)` | 编码器 `TIM8 (PC6/PC7)` |
| 摆杆角位移传感器 | `PA4 (ADC1_IN4)` + `3.3V / GND` | 轮趣 WDD35D4（12 位 ADC，345° 有效行程） |
| 0.96 寸 OLED | `PB11 (SCL)`, `PB13 (SDA)` | 软件 I2C，`SSD1306 (0x78)` |
| 8 路数字循迹 | `PA8, PC11, PD0, PD2, PD7, PB3, PB4, PB5` | 从左到右排列（实车方向已倒序），黑线高电平 |
| 独立按键 | `PC0 (KEY1)`, `PC1 (KEY2)`, `PC2 (KEY3)`, `PC3 (KEY4)` | 上拉输入，低电平有效 |
| 蜂鸣器 / LED | `PA7 (蜂鸣器，低电平触发)`, `PB15 (LED)` | 启动与停车声光提示 |
| 蓝牙串口 | `PA2 (USART2_TX)`, `PA3 (USART2_RX)` | 波特率 `230400` |

## 按键与蓝牙调试说明

- **按键操作**：
  - `KEY1` 短按：启动 / 紧急停止
  - `KEY2` 短按：切换 OLED 页面（`HOME` / `PARAMS` / `SENSOR`）；`PARAMS` 页下长按切换待调参数项
  - `KEY3`：主页短按一键标定摆杆零点并清零里程、长按切换 `TRK`(循迹) / `BAL`(纯平衡不计圈)；调参页短按/长按增大参数
  - `KEY4`：主页短按从 Flash 重载参数；调参页短按减小参数；长按保存参数到 Flash
- **蓝牙指令（`USART2` 换行结尾）**：
  - `START` / `STOP` / `ZERO` / `SAVE`
  - `MODE=0`（循迹） / `MODE=1`（纯平衡）
  - `P1=` / `I1=` / `D1=` / `POS=` / `P2=` / `I2=` / `P3=` / `D3=` / `SPD=` / `TEL=1`

## 模块单元测试（`User/test/test_module.c`）

仿照 `car_v1.0` 的 `cyt4bb7_test(type)` 框架：在 `app_config.h` 中打开 `APP_TEST_ENABLE` 并填写 `APP_TEST_TYPE`，上电后 `main()` 会跳过 `system_init()`（**不启动 TIM6 5ms 闭环中断**），主循环每次调用一步 `app_test_run()`。测试日志（含按键事件日志）同时输出到 **USART1 (`PA9`=TX, `115200 8N1`，测试主控制台，接 USB-TTL 查看)** 与 USART2 (`PA2/PA3`, `230400`，蓝牙日志镜像)；`TEST_UART` 的收发表在 `USART1 PA9=TX / PA10=RX` 上完成。测试完毕把 `APP_TEST_ENABLE` 改回 `0` 即恢复整车正常模式。

| `APP_TEST_TYPE` | 枚举名 | 测试对象 | 测试内容 |
| :---: | :--- | :--- | :--- |
| 1 | `TEST_UART` | USART1 (PA9 TX / PA10 RX) | 115200 8N1：每 500ms 经 PA9 发心跳；轮询 PA10 逐字节回显到 PA9，收到整行抄送 USART2 日志 |
| 2 | `TEST_LED` | 板载 LED (PB15) | 250ms 翻转亮灭并打印状态 |
| 3 | `TEST_KEY` | 4 路按键 (PC0~PC3) | 5ms 扫描消抖，打印 `KEYx SHORT` / `KEYx LONG` 事件 |
| 4 | `TEST_BUZZER` | 蜂鸣器 (PA7) | 每 300ms 切换鸣响/静音 |
| 5 | `TEST_ANGLE_ADC` | WDD35D4 (PA4/ADC1_IN4) | 打印 12 次去极值平均 ADC、电压、机械角与死区标志 |
| 6 | `TEST_ATTITUDE` | `mw_attitude` | 5ms 更新并打印滤波倾角、差分角速度、ADC、死区 |
| 7 | `TEST_TRACK` | 8 路灰度循迹 | 打印位图、压线数、`line_error`、直角/横线/丢线标志 |
| 8 | `TEST_ENCODER` | TIM2/TIM4/TIM8 编码器 | 100ms 窗口累计脉冲并换算左右轮 mm/s 与摆杆 counts/s |
| 9 | `TEST_MOTOR` | TB6612 三路电机 | 依次驱动左/右/摆杆电机 +3000、-3000 各 0.6s 并停机循环，核查接线与极性 |
| 10 | `TEST_OLED` | SSD1306 OLED | 显示字符集样例并动态刷新计数器/运行秒数 |
| 11 | `TEST_FLASH` | 片内 Flash 末页 | 写入特征参数→回读逐字节比对→自动写回原备份（无旧记录则擦除页面），输出 PASS/FAIL |
| 12 | `TEST_PEND_SPEED_PID` | 摆杆电机速度内环 | TIM8 测速 + PI 闭环跟踪 1500 counts/s；按 FireWater 协议每拍输出 `当前速度,目标速度,PWM输出\n` 三通道（USART1 115200 / USART2 230400），可直接接 FireWater 看波形 |
| 13 | `TEST_WHEEL_SPEED_PID` | 底盘左右轮速度环 | 左右轮以 `DEFAULT_BASE_SPEED_MM_S` 做前馈 + PI 闭环；按 FireWater 协议逐拍输出 6 通道 `左实际,左目标,左PWM,右实际,右目标,右PWM\n`（USART1 115200 / USART2 230400） |
| 14 | `TEST_PENDULUM_CTRL` | 倒立摆串级直立控制 | 纯倒立摆平衡（仅摆杆通道、底盘锁零），用真实 TIM6 5ms 中断运行串级控制；按 FireWater 协议输出 6 通道 `内环目标,内环实际,内环PWM,外环目标角度,外环当前角度,外环输出\n`；倾倒自动停机并停发数据，**需先扶正摆杆再上电/复位** |
| 15 | `TEST_PIT_5MS` | TIM6 5ms 中断 | 启动真实 `mw_interrupt_init()`，每秒统计 ISR 次数（应 ≈200Hz）并打印实时倾角 |
| 16 | `TEST_TRACK_FOLLOW` | 底盘纯循迹闭环 | 8 路循迹 → 转向 PD → 左右轮差速 → 轮速前馈 PI；**默认暂停，KEY1 短按开始/急停**（LED 亮=运行）；不驱动摆杆；FireWater 8 通道 `偏差,转向差速,左目标,左实际,右目标,右实际,左PWM,右PWM\n`（每 5 拍一帧） |

> 注意：`TEST_MOTOR` / `TEST_WHEEL_SPEED_PID` 会驱动底盘轮，`TEST_PEND_SPEED_PID` / `TEST_PENDULUM_CTRL` 会驱动摆杆电机，测试前请架空车轮/摆杆或确认周围安全；`TEST_FLASH` 仅临时改写并自动恢复原参数。
