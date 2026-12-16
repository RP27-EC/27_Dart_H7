# RP27_Dart_H7：2027 镖架电控（妙板 DM-MC02 / STM32H723VGT6）

- 版本：固件版本宏 0.2.0 / Flash 参数布局 v4；文档对应 V1.8（2026-12-10，V1.4 新供弹勾镖流程、比赛降级、看门狗与 Flash 互斥、视觉接口预留；V1.5 灯与蜂鸣器精简；V1.6 每发预设表可从串口屏存 Flash；V1.7 力闭环多样本判定；V1.8 调参与舵机接管的安全修正、L/R 同步观测、栈溢出检查），详见 [CHANGELOG](CHANGELOG.md)。
- 来源：上层逻辑（Control / Module / Protocol / Device 的业务部分）原样来自 C 板工程 `code\C_BORAD\RP27_Dart` V0.7；底座是妙板模板 `code\RP27-Train_Template-DM-MC02`（模板本身没有改动）。C 板工程保留作对照；基地移动靶 `RP27_DartBase` 仍用 C 板。
- 状态：**已静态回读，Keil 全量编译 0 Error，host_check 通过（只能说明逻辑符合预期）。尚未烧录，没有任何实机验证。** 所有标"待标定"的参数都必须人工确认后才能上机。

> [!warning]
> **V1.5 起板载灯和蜂鸣器不再提示储能。** 灯只做心跳：无故障绿色闪、有故障红色闪；蜂鸣器只在上电响一次。储能、找零、待发、被拒看串口屏和 MemRW3，见 [遥控器手册](docs/遥控器手册.md) 第一章第 5 节。WS2812 会锁存最后颜色，灯停闪说明固件卡死。WS2812 时序按手册推算，**未用示波器实测**。

## 文档索引

| 文档 | 内容 | 妙板适用情况 |
|---|---|---|
| [首次上机调试教程](docs/首次上机调试教程.md) | **V1.0 首次上机主线**：接线检查、通信、方向零点、PID、测力标定、力闭环、Flash 保存、裁判与日志 | V1.0 新增，先读这篇 |
| [上机调试流程](docs/上机调试流程.md) | 首次上电到稳定发射的分步流程 | V1.5 心跳灯；接线、工具配置以本文为准 |
| [舵机电源板测试方案](docs/舵机电源板测试方案.md) | 两块 7.4V 舵机电源板：断电检查、空载、通道对应、同时启动掉压、堵转限流、发热；配 `MemRW3_舵机测试.json`（`g_servo_debug` 接管） | 新增，未执行；舵机标定前先做 |
| [布线物料清单](docs/布线物料清单.md) | 整机布线备料：供电、CAN1/CAN2、终端电阻、舵机、通信外设、测力、辅材和汇总数量 | 新增；线长待机械确认 |
| [外设联调测试](docs/外设联调测试.md) | 串口屏、日志板、2.4G、舵机 PA0、测力第 1 路：能不能用、在线怎么判；配 `MemRW3_外设联调.json` | 新增，未执行 |
| [撒放器保护与日志测试](docs/撒放器保护与日志测试.md) | 拒绝卸力、断力前送回、长按打开、锁住后关控、TF 日志的上机步骤和记录表 | 2026-12-16 新增，未执行 |
| [遥控器手册](docs/遥控器手册.md) | 遥控映射、指示灯、操作步骤 | 遥控映射不变；V1.5 灯与蜂鸣器已精简 |
| [状态机说明](docs/状态机说明.md) | 模式、储能规则、单发（含第 2～4 发送镖勾镖）与卸力状态表、比赛降级、视觉精瞄 | V1.4 更新 |
| [标定与测量](docs/标定与测量.md) | 待标定参数、零点、行程测量 | 适用 |
| [镖架调参教程](docs/镖架调参教程.md) | **三轴调参主线**（axis-tuning 方法）：方向、找零、速度环、位置环、提速、到位判定、验收、写回；调参命令字和判读规则 | V1.3 新增，调轴先读这篇 |
| [PID 调试指南](docs/PID调试指南.md) | 控制结构与 PID 原理、`g_dart_tune` 字段 | 适用；操作步骤以镖架调参教程为准 |
| [调试与调参](docs/调试与调参.md) | Ozone / MemRW3 配置 | 已改为 H7；C 板的 MemRW3 JSON 不能用。V1.0 新增 `MemRW3_测力与裁判.json`；V1.3 调参配置换成 `MemRW3_调参_Yaw/变力/上膛.json`（spec：`memrw3_spec_调参_*.json`） |
| [host_check/README.md](host_check/README.md) | 上位机纯逻辑检查 | 适用 |
| [CHANGELOG](CHANGELOG.md) | 修改记录、标定和调参记录 | — |

## Quick Start

需要：Keil MDK 5、ARMCC 5.06 update 7、Keil.STM32H7xx_DFP 4.1.3（本机已装），Target `DM-MC02`，芯片 STM32H723VGTx。

```powershell
& 'G:\Keil 5\Core\UV4\UV4.exe' -b 'G:\STM32_ALL\RM\code\damiao_board\RP27_Dart_H7\MDK-ARM\DM-MC02.uvprojx' -t DM-MC02 -j0 -o build.log
```

UV4 有告警时也返回退出码 1，以日志末尾的 `0 Error(s)` 为准。V1.8（2026-12-10）全量编译 0 Error 0 Warning。

产物：`MDK-ARM\DM-MC02\DM-MC02.axf`、`DM-MC02.hex`。烧录前**断开所有电机、舵机和 24V 负载**。Keil 下载设置保持 **Erase Sectors**（不要 Erase Full Chip），否则扇区 7 的 Flash 参数会被清掉。

重新编译后要重新生成 MemRW3 配置，命令见 [首次上机调试教程](docs/首次上机调试教程.md) 第 8 节。

## 1. 妙板资源分配（接扩展板，V1.1 串口重新分配）

扩展 IO 为 24 针（妙板说明书 V1.1 第 17 节）：9/11 UART9 PD15/PD14，13 PE14，15/17 UART8 PE0/PE1，19/21/23 SPI3 PC12/PC11/PC10，22/24 I2C PB8/PB9，8 脚 3V3，4/6 脚 5V，1/3/5/7 GND。扩展板丝印没有资料，接线前用万用表对通断。

| 资源 | 引脚 / 参数 | 用途 | 状态 |
|---|---|---|---|
| FDCAN1 经典帧 1 Mbps | PD0 RX / PD1 TX | 0x201 变力 3508（中间，电调 ID 1）、0x202 上膛 R 3508（右，ID 2）、0x203 上膛 L 3508（左，ID 3）；控制帧 0x200。2026-12-10 按实物电调 ID 改 | 已实现 |
| FDCAN2 经典帧 1 Mbps | PB5 RX / PB6 TX | 0x204 Yaw 2006（电调 ID 4） | 已实现 |
| FDCAN3 | PD12 / PD13 | 预留 | 不初始化 |
| TIM1_CH1 50 Hz，1 µs/计数 | PE9 | 撒放器 | 已实现，脉宽空钩已标定（锁止 500 / 释放 1041 µs），带簧待确认 |
| TIM1_CH3 | PE13 | 剪叉 A | 同上 |
| TIM2_CH1 | PA0 | 剪叉 B | 同上。与剪叉 A 不在同一定时器，相位不同步，实机看两侧是否同步动作 |
| TIM2_CH3 | PA2 | 储弹限位 | 同上 |
| SPI6_MOSI | PA7（SCK PA5 不用），内核时钟 HSE 24 MHz / 4 = 6 MHz | 板载 WS2812 状态灯 | 已实现，时序未实测 |
| TIM12_CH2 | PB15，4 kHz（PSC 29 / ARR 1999，按 240 MHz 推算） | 板载蜂鸣器 | 已实现，音调待实机确认 |
| UART5 | PD2 RX，100000，9 位偶校验 2 停止位 | DBUS 遥控 | 已实现。模板没开 RX 反相，推断板上有硬件反相，待上板确认 |
| USART1 | PA9 TX / PA10 RX，115200（3 针口，无 5V，耐 5V） | 裁判系统（电源管理模块 User 口，只接 GND/TX/RX） | V1.1 从 UART7 移来。解析 0x0001/0x0105/0x020A/0x0201，许可判定 `g_judge.deny` |
| UART7 | PE8 TX，115200（4 针 GH 口，带 5V；PE7 不接） | RP_Log 外置 TF 日志板（V 脚取 GH 口 5V） | V1.1 从 USART10 移来，只发不收。PE7/PE8 为 TT 脚不耐 5V，日志板不往主控发数据，无风险 |
| UART8 | PE1 TX / PE0 RX（扩展 IO 17/15 脚），115200 | DL20 2.4G 测试基地（扩展板串口 A，带 5V） | 比赛档自动关闭 |
| UART9 | PD15 / PD14（扩展 IO 9/11 脚） | 扩展板串口 B，备用 | 不初始化 |
| USART10 | PE3 TX / PE2 RX，115200（4 针 GH 口，带 5V，耐 5V） | 串口屏（屏端 XH2.54 4Pin，需 GH 转 XH 线） | V1.1 从 USART1 移来，屏 5V 直接取 GH 口 |
| GPIO 推挽 / 输入 | SCK PC10（23 脚）/ DOUT PC11（21 脚） | HX711 第 1 路 | V1.0 已实现，80 Hz 档，10 ms 轮询 |
| GPIO 推挽 / 输入 | SCK PE14（13 脚）/ DOUT PB9（24 脚） | HX711 第 2 路 | 同上。PB9 与摄像头 DCMI 共用，不要插摄像头；板上是否有上拉未查到 |
| Flash 扇区 7 | 0x080E0000，128 KB | 参数保存（测力标定、力闭环参数） | V1.0 已实现，256 字节一条记录，追加写，满了擦除 |
| USB OTG_HS（内置 FS PHY） | PA11 / PA12，CDC | 小电脑 / 视觉 | 帧格式 V0 预留（见下文“视觉接口”），`DART_VISION_ENABLE=0` 时不解析 |
| IWDG1 | 预分频 4，重装 4095，约 512 ms | 看门狗 | 本阶段不启用，`DART_IWDG_ENABLE=0` |
| PC15 | 5V_EN | 板载 5V 输出 | 上电即开 |
| PC14 / PC13 | OUT1_EN / OUT2_EN | 两路 24V 输出 | **V1.0 起上电即开**（`DART_BOARD_OUT24V_ENABLE=1`），见下方警告 |

> [!warning] 24 V 上电即开
> `Board_Power_Init` 在外设初始化之前打开 OUT1/OUT2。接在这两路上的电调随主控上电，但电机电流指令在遥控、状态机就绪前保持 0。拔插电调线前先断总电源。

**引脚选择依据与冲突检查**

- 优先用扩展 IO 上的独立引脚，不占 PWM 排针（舵机要用满 4 路）。
- 串口（V1.1，2026-11-17）：外部信号进主控的 RX 全部放在耐 5V 引脚上——裁判 USART1（PA10）、屏 USART10（PE2）、2.4G UART8（PE0）。不耐 5V 的 UART7 只给只收不发的 RP_Log。两个 GH 口实物都带 5V（电压未量），屏和日志板直接取电。
- UART8/UART9 是扩展 IO 上仅有的两路完整串口，扩展板都引出 4 针带 5V 口；2.4G 放 UART8，UART9 备用。
- HX711 选 FT 引脚（PC10/PC11/PE14/PB9），不用 TT 引脚；PC12 被 `MX_UART5_Init` 配成 UART5_TX，不能用。
- 已逐一核对：所选引脚与 FDCAN、舵机 PWM、DBUS、USART1/10、UART7、SPI6、蜂鸣器、电源使能、USB 均不重叠；SPI3、I2C 不初始化。
- 待实测：GH 口和扩展 IO 的 VCC 电压、PB9 上拉。

## 2. 代码结构与相对 C 板的改动

```
Application/
  ConfigLayer/   dart_config.h（板卡段、OUT24V 开关；V1.0 新增测力/力闭环/裁判/参数宏）、config_uart.c（UART5 遥控/USART1 裁判/UART8 2.4G/USART10 屏 路由）
  DriverLayer/   drv_can（FDCAN 经典帧）、drv_uart（ReceiveToIdle DMA）、drv_pwm（TIM1+TIM2 四路）、
                 drv_tim（TIM12 蜂鸣器）、drv_tick（TIM6 微秒）——全部按 H7 重写；drv_ws2812（SPI6，V0.9）；
                 drv_hx711（V1.0，来自 HX711_Test_H7）、drv_flash（V1.0，扇区 7 擦写）
  HardwareLayer/ RM_motor（去掉 arm_math.h，本地定义 PI）
  DeviceLayer/   dart_motor（句柄改 hfdcan1/2）、led（WS2812 单灯，V0.9）；V1.0：loadcell + loadcell_logic（双路测力）、
                 tf_log + log_text + RP_Log + rp_log_port（UART7 日志；log_text.h 为事件文字表）
  ProtocolLayer/ link24g_protocol（V1.0 改 UART8）；judge_protocol + judge_frame（V1.0 裁判解析与许可）
  ControlLayer/  dart_param（V1.0，Flash 参数载入/保存）；dart_fsm 接入力闭环钩子
  ModuleLayer/   force_ctrl（V1.0，力闭环纯逻辑）；tension 在单发中调用它
  AlgorithmLayer/ param_record（V1.0，参数记录 CRC32 与扫描）
  ModuleLayer/ ControlLayer/ TaskLayer/  其余逻辑不变；任务入口签名改为 void *（CMSIS-RTOS V2）
host_check/      上位机纯逻辑检查（HAL 桩改名 stm32h7xx_hal.h）
docs/            文档（工具配置已改为 H7）
```

- 依赖方向、单写者约束、中断只做解析，与 C 板相同。
- 初始化顺序（main.c USER CODE 2）：`Board_Power_Init` →（`DART_IWDG_ENABLE` 时）`MX_IWDG1_Init` → `MX_USB_DEVICE_Init` → `Dart_Motor_Init`（必须在 FDCAN 启动前）→ `DRIVER_Init`（串口 DMA 接收、舵机 PWM、蜂鸣器、FDCAN 过滤器与启动）→ `DEVICE_Init` → `Dart_App_Init`。
- 测力、裁判、日志、参数保存都在 CommunityTask（10 ms）里轮询，没有新增任务。
- 任务与 C 板相同：ControlTask（Realtime，1024 字）、MonitorTask（Realtime，512 字）、CommunityTask（High，512 字）、LedTask（AboveNormal，128 字）。FreeRTOS 沿用模板的 CMSIS-RTOS **V2**（计划 V2 写的是 V1，实际保留 V2，只改了任务入口签名）。

**驱动层行为变化（异常时机构会怎样）**

| 场景 | 行为 |
|---|---|
| FDCAN 发送 FIFO 满或 HAL 报错 | `CAN_SendData` 返回 `HAL_ERROR` 并计 `tx_fail`，不重试；电调收不到新指令时按电调自身超时处理，上层靠电机心跳超时判离线 |
| FDCAN Bus-Off | 计 `bus_off`，清 `CCCR.INIT` 重新接入；恢复前收不到反馈，电机判离线，状态机按离线故障处理 |
| 只接收 0x201～0x20B 标准 8 字节数据帧 | 其余帧在硬件过滤器拒收 |
| DBUS 帧长不是 18 字节 | 丢弃，不更新遥控；连续丢帧时遥控心跳超时判离线，进入安全模式 |
| 串口 ORE/FE/PE 错误 | HAL 中止本次接收，回调里计数并重启，丢弃不完整帧 |

## 3. CubeMX 差异（ioc 未修改）

以下改动都是手工改生成代码完成的（当时以为本机没有 CubeMX；实际装有 STM32CubeMX 6.18.1，`.ioc` 由 6.16.1 保存、固件包 FW_H7 V1.12.1，本机仓库只有 V1.13.0），`DM-MC02.ioc` 仍是模板原样。**第一次用 CubeMX 打开 ioc 时要逐项改成下表，再生成并比对**，否则生成会覆盖这些改动。

| 项目 | 模板 ioc | 现在的代码 | 文件 |
|---|---|---|---|
| HAL 时基 | TIM2 | TIM6 | `stm32h7xx_hal_timebase_tim.c`、`stm32h7xx_it.c`、`main.c` |
| TIM1 | 未用 | PWM CH1 PE9、CH3 PE13，PSC 239 / ARR 19999 | `tim.c/h` |
| TIM2 | 时基 | PWM CH1 PA0、CH3 PA2，PSC 239 / ARR 19999 | `tim.c/h` |
| PA0 / PA2 / PE9 / PE13 | 云台 PWM / 气泵 GPIO | 舵机 PWM，标签改为 SCISSOR_B / STOPPER / TRIGGER / SCISSOR_A | `main.h`、`gpio.c`、`tim.c` |
| UART5 / UART7 / USART10 RX DMA | Circular | Normal（ReceiveToIdle 每次重启） | `usart.c` |
| SPI2、USART2、UART9、FDCAN3 | 初始化 | 生成代码保留，`main.c` 不再调用初始化 | `main.c` |
| SPI6（WS2812） | 内核时钟 D3PCLK1，`MasterKeepIOState` 关 | 内核时钟 **HSE**（4 分频得 6 MHz）；`MasterKeepIOState` **开**（SPI 关闭后 MOSI 保持低）；`main.c` 调用 `MX_SPI6_Init` | `spi.c`、`main.c` |
| GPIO | 气泵输出、BMI088 中断、USART3 引脚 | 删除；保留电源使能、IMU 片选拉高、KEY、PC3 模拟开关 | `gpio.c` |
| USB_DEVICE CDC | 无 | OTG_HS 内置 FS PHY，时钟 HSI48，CRS 以 USB SOF 同步 | `USB_DEVICE/`、`Middlewares/ST/`、`main.c`（HSI48）、`usbd_conf.c` |
| IWDG1 | 无 | 预分频 4、重装 4095 | `iwdg.c/h` |
| UART8（V1.0） | 初始化，RX DMA Circular | `main.c` USER CODE 2 里调用 `MX_UART8_Init`（在 `MX_USB_DEVICE_Init` 之后）；RX DMA 改 **Normal** | `main.c`、`usart.c` |
| Flash 程序区（V1.0） | 1 MB | `DM-MC02.sct` 中 ER_IROM1 限到 0xE0000（896 KB），扇区 7 留给参数 | `.sct` |
| HAL 模块 | — | 开启 PCD、IWDG；补入对应 HAL 源文件 | `stm32h7xx_hal_conf.h`、`Drivers/` |
| FreeRTOS 任务 | 模板任务 | 四个任务同 C 板 | `freertos.c` |
| 栈溢出检查（V1.8） | 未开（`configCHECK_FOR_STACK_OVERFLOW` 未定义） | USER CODE 里定义为 2；钩子 `vApplicationStackOverflowHook` 在 `freertos.c` USER CODE Application，记任务名到 `g_stack_overflow_task` 后关中断停机。**CubeMX 里不要再勾这个选项**，否则宏重复定义 | `FreeRTOSConfig.h`、`freertos.c` |
| 中断 | 调用模板 `DRV_UART_IRQHandler` | 删除该调用；新增 `OTG_HS_IRQHandler` | `stm32h7xx_it.c` |
| 分散加载 | 由目标对话框生成 | 手写 `MDK-ARM\DM-MC02.sct`：RW/ZI、栈、堆全部放 AXI SRAM 0x24000000 | `.sct`、`.uvprojx` |
| 工程组 | 模板底盘/云台/IMU 文件 | 重建为镖架文件；移除 CMSIS-DSP RTE 组件（本机未装该包且无代码使用） | `.uvprojx` |

模板 `MX_DMA_Init` 把多数 UART DMA 流的中断优先级设为 0，`usbd_conf.c` 中 `OTG_HS_IRQn` 也是 0，都高于 FreeRTOS 可屏蔽上限 5。当前所有串口回调和 `Vision_Rx`（USB 接收，在 USB 中断里调用）只做拷贝、不调用 FreeRTOS API，所以没有改；以后在这些回调里加 RTOS 调用前，必须先把对应中断优先级改到数值 ≥5。

## 4. 待确认与后续工作

- [x] 指示灯：已定用板载 WS2812（2026-11-12）。待上板确认：颜色顺序、亮度（`DART_RGB_BRIGHTNESS=64`）、时序（示波器看 PA7）。
- [x] 电源：OUT1/OUT2 上电即开（2026-11-16 定）。5V_EN 上电即开。
- [x] 测力、力闭环、裁判、TF 日志、Flash 参数：V1.0 已实现代码（2026-11-16），**均未实机验证**。
- [ ] **GH 口、扩展 IO 的 VCC 电压**：决定 RP_Log 小板（V 脚要 5V）、DL20、HX711 的取电，需要万用表实测。
- [ ] **PB9 上拉**：原理图未查到 DCMI SDA 是否有上拉；HX711 第 2 路读数异常时先查这里。
- [x] **裁判串口电平**：V1.1 起裁判改到 USART1（PA9/PA10 耐 5V），3.3V 或 5V 电平都可以接。
- [ ] **"飞镖发射剩余时间"的含义**：是否等同发射窗口，联调时对照选手端确认，再定 `JUDGE_REQUIRE_REMAIN_TIME`。
- [ ] **力闭环参数**：`dir_sign`、`kp_cnt_per_n`、每发目标力都没有标定，`FORCE_MODE_DEFAULT=0`，目标力全 0（未配置会拒绝启动）。
- [ ] **舵机供电**：板载 5V 约 2 A 由多路共用，4 个舵机需要外接电源并与主控共地。
- [ ] DBUS 极性、蜂鸣器音调、四个 GH/3 针口的线序：上板确认。
- [ ] **看门狗（2026-11-29 定：调试阶段不开，联调时再开）**。2026 工程同样配置了但从未启用（`MX_IWDG_Init` 与喂狗均被注释）。开启前的 4 项代码已于 2026-12-12 完成（下面打勾），`DART_IWDG_ENABLE` 仍为 0；开启前还要定“比赛中重启”的处理，并做下面的上板验证：
  1. [x] **按任务存活喂狗**：ControlTask、CommunityTask 每周期报到，MonitorTask 每 100 ms（`DART_WDG_WINDOW_MS`）检查一次，两个都到才喂。看门狗关着时也统计，开启前先用 MemRW3 看 `g_wdg_stat.miss_cnt`：正常运行应一直为 0，`miss_mask` 说明谁缺席（1 控制、2 通信）。
  2. [x] **保存时临时放宽超时**（`Dart_Wdg_Long_Begin/End`）：平时约 0.5 s；保存参数（调试器写 `g_dart_param.save_req=1`，以及测试配置下的累计次数自动保存）前临时把 IWDG1 分频切到 64（约 8 s），保存完恢复。这样开看门狗后仍能写 Flash。
  3. [x] **复位原因记录**：上电读 RCC 复位标志存 `g_wdg_stat.reset_cause`；非上电复位记事件 `RESET`，屏“最近记录”显示“看门狗复位 / 欠压复位 / 软件复位 / 复位键复位”（下载程序后会出现一次“软件复位”，正常）。
  4. [x] **调试器暂停时冻结看门狗**（`__HAL_DBGMCU_FREEZE_IWDG1`，在 `main.c` 初始化看门狗前），打断点不被复位。
  - 上板验证（人工）：电调 CAN 失联后是否自行停输出；复位后撒放器保持锁止；人为制造一次控制任务卡死，确认能复位且日志有记录。
- [ ] 比赛前按下文“运行档位与比赛配置清单”切换。
- [ ] **上膛 L/R 同步门限（V1.8 只观测）**：R 是镜像输出、不闭环。台架往返时看 `g_loader_sync.diff_peak`，正常往返的峰值定下来后，再决定是否加“转速差超限报故障”。镜像符号配反时差值约为 2 倍 L 转速，第一次上电点动就能看出来。
- [ ] **栈余量（V1.8 开栈溢出检查）**：上机时在 Ozone 看各任务栈高水位，MonitorTask（2 KB）经 `Fault_Set → Log_Write` 栈占用较大；主栈 MSP 只有 1 KB（`startup_stm32h723xx.s`），中断可嵌套。停机后读 `g_stack_overflow_task` 看是哪个任务。
- [ ] **Flash 写入中途断电**：H7 Flash 带 ECC，保存的几毫秒内断电可能留下半写记录，上电扫描读到双位 ECC 错误时可能 HardFault，每次上电都卡住。恢复办法：J-Link 只擦扇区 7（0x080E0000～0x080FFFFF）后重新上电，参数回到宏默认值，测力标定需重新写入。代码暂未处理，见 CHANGELOG V1.8。
- [x] 累计测试次数已存 Flash（V1.2）；V1.4 起比赛配置不自动保存，只在测试配置下 SAFE 静置后自动存。
- [ ] **供弹标定**：剪叉/限位脉宽、`FEEDER_DROP_OPEN_MS`（每次只放一枚）、勾镖位置 `LOADER_POS_HOOK_PASS/HOOK_BACK` 都是占位值，标定后把 `DART_FEEDER_CALIBRATED` 置 1。开局剪叉槽是否预装第 2 发由 `DART_FEED_SLOT_PRELOAD` 决定（当前按用户 2026-11-28 答复为 1）。
- [ ] **视觉协议**：帧格式 V0 是电控侧预留，需与视觉组按同一版代码约定（单位、正方向、CRC 位置）后再启用 `DART_VISION_ENABLE`。
- [ ] 比赛 AUTO 模式（裁判开闸后自动释放）未实现；现在的四发是“连续上膛 + 每发人工释放”。
- [ ] 视觉精瞄已预留（V1.4）。串口屏已接通偏置应用与保存、总览、故障、记录、检查页、Yaw 与变力记位（屏协议 V5，未实机联调）；协议与测试步骤见 `Screen\README.md`。
- [ ] D-Cache 保持关闭；以后打开时，DMA 缓冲区要放进 MPU 非缓存区或做 Cache 维护。
- [ ] 用 CubeMX 按第 3 节同步 ioc 并比对。
- [ ] C 板工程第 3 节中的机械、四发等待办仍然有效，见 `code\C_BORAD\RP27_Dart\Readme.md`。

## 5. 上板验证顺序（人工）

按 [首次上机调试教程](docs/首次上机调试教程.md) 的阶段 A～G 进行。概要：

1. 只接 J-Link 和 USB：烧录（Erase Sectors），看 USB 枚举；`g_dart_param.load_result` 为 7（空扇区）。
2. 遥控、四台电机在线（24 V 上电即开，机构脱开）。
3. 舵机先拆舵臂，量 PE9 / PE13 / PA0 / PA2 的脉宽。
4. HX711 两路 `online=1`、`rate_hz` 约 88；标定已在台面完成并存 Flash（2026-12-06），**装机后不再去皮**（绳上始终有预紧力），见教程 6.1。
5. USART1 接裁判看 `g_judge.frames_ok`；UART8 接 DL20 与基地联调；UART7 接 RP_Log 看 TF 卡文件；USART10 接串口屏。
6. 方向、零点、PID（见教程第 4、5 节）。
7. 位置模式空跑单发，再按教程第 6 节打开力闭环。
8. SAFE 下写 `g_dart_param.save_req=1` 保存参数，重新上电确认 `load_result=1`。

## 2.4G 测试基地（DART_LINK24G_ENABLE）

协议、命令、调试变量 `g_link24g_ctrl` / `g_link24g_base` 与 C 板版完全相同，见 `code\C_BORAD\RP27_Dart\Readme.md` 的同名章节。妙板上的区别只有接线：V1.0 起改到 UART8，DL20 TXD 接 PE0（UART8_RX，扩展 IO 15 脚），RXD 接 PE1（UART8_TX，17 脚），115200。`DL20_LinkTest_H7` 仍用 UART7。链路可以先用 `code\damiao_board\DL20_LinkTest_H7` 单独测通。

## 运行档位与比赛配置清单（`dart_config.h`）

换档**只改 `DART_RUN_MODE` 一个宏**，重新编译、烧录。总览页顶栏显示当前档位（调试 / 训练 / 彩排 / 比赛，需屏工程第八版），系统页版本号后面也有英文档位。

| 自动跟随的开关 | 调试 `DART_RUN_DEBUG`（默认） | 训练 `DART_RUN_TRAIN` | 比赛 `DART_RUN_MATCH` |
|---|---|---|---|
| 调参接口 `g_dart_tune`、舵机接管 `g_servo_debug` | 开 | 关 | 关 |
| 2.4G 靶台 `DART_LINK24G_ENABLE` | 开 | 开 | 关 |
| 裁判许可 | 旁路 | 旁路 | **检查** |
| 测力、视觉失败（`DART_DEGRADE_ENABLE`） | 中止并报故障 | 中止并报故障 | **降级继续发** |
| 累计次数自动写 Flash | 开 | 开 | 关 |

- **赛前彩排**：训练档再把 `DART_TRAIN_REHEARSAL` 置 1，失败处理与比赛相同，但不检查裁判。用完改回 0。
- **换到训练、比赛档之前**：调试档里 `g_dart_tune.par_dirty[0..2]` 三项都要为 0，否则没写回 `dart_config.h` 的 PID、到位、找零参数会回到旧宏值。
- **比赛档的编译检查**：裁判未启用、2.4G 没关、降级没开、`DART_FEEDER_CALIBRATED=0`（只能打第 1 发）都会编译报错。看门狗、撒放器标定完成后再补进检查。
- **不随档位变化，要单独处理**：`DART_IWDG_ENABLE`（联调后置 1，先完成第 4 节 4 项待办）、`DART_VISION_ENABLE`（协议约定并联调后再开）。

## 视觉接口（预留，V0）

USB CDC，全部小端。帧格式定义在 `Application/ProtocolLayer/vision_frame.h`，参考 2026 年的格式。2026 年源码中结构体把 CRC8 放在第 1 字节，校验代码却按第 2 字节算，两者不一致；V0 统一按第 2 字节。**与视觉组约定之前不要启用。**

| 方向 | 长度 | 内容 |
|---|---|---|
| 视觉 → 主控 | 10 B | 0 SOF 0xA5、1 seq、2 CRC8（字节 0～1）、3～6 `yaw_err_deg`（float，deg，正号 = Yaw 逻辑正向）、7 目标状态（0 丢失 / 1 找到）、8～9 CRC16（字节 0～7） |
| 主控 → 视觉 | 16 B，20 ms 一帧 | 0 SOF、1 seq、2 CRC8、3 模式、4 单发步骤、5 下一发、6 闸门（judge_gate_e）、7 目标（judge_target_e）、8 精瞄状态、9 保留、10～13 当前 Yaw deg、14～15 CRC16 |

调试变量 `g_vision`：在线、最近偏差、有效帧计数、CRC 错误、回传成功/忙次数。精瞄逻辑见 [状态机说明](docs/状态机说明.md) 3.2。

## Git

本目录是 Git 仓库，远程为 https://github.com/RP27-EC/27_Dart_H7 （私有）。
