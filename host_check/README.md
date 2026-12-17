# host_check：上位机纯逻辑检查

- 用途：在 PC 上检查 `Application/ControlLayer/dart_fsm.c` 的状态机判定。覆盖内容包括模式映射、SAFE 受控回退、人工卸力、自动找零、启动被拒和 PID 调参接口。
- 边界：
  - 机构、设备、协议都由 `fakes.c` 中的假实现替代；
  - 固件源码不为检查做任何改动，本目录也不加入 `.uvprojx`；
  - 结果只说明"逻辑符合预期"，**不代表功能已验证或实机通过**。
- 依赖：本机已有的 gcc（`C:\ClionToolchains\mingw64\bin\gcc.exe`），不需要安装任何东西。

## 运行

在 `code\damiao_board\RP27_Dart_H7` 目录下执行（gcc 不在 PATH 时先把 `C:\ClionToolchains\mingw64\bin` 加进 PATH）：

```powershell
gcc -std=c99 -Wall -I host_check/overlay -I host_check/stubs -I Application/ConfigLayer -I Application/ControlLayer -I Application/ModuleLayer -I Application/DeviceLayer -I Application/ProtocolLayer host_check/check_fsm.c host_check/fakes.c Application/ControlLayer/dart_fsm.c Application/ControlLayer/dart_tune.c -o host_check/check_fsm.exe
```

```powershell
.\host_check\check_fsm.exe
```

`host_check/overlay/dart_config.h` 是覆盖层：先包含固件的 `dart_config.h`，再把 `DART_FEEDER_CALIBRATED` 视为 1，并给供弹舵机换成互不相同的脉宽，这样第 2～4 发的送镖勾镖流程才能在上位机走通。固件配置不受影响。`-I host_check/overlay` 必须放在 `-I Application/ConfigLayer` 前面。

比赛降级分支（`DART_DEGRADE_ENABLE=1`）要单独编一次，在上面的命令里加 `-DDART_DEGRADE_ENABLE=1`，输出改名为 `check_fsm_degrade.exe` 再运行。

供弹未标定（人工装镖反复单发）也单独编一次：加 `-DHOST_FEEDER_UNCAL`，输出改名为 `check_fsm_uncal.exe`，2026-12-17 通过 62 项。

串口屏文字表与最近事件环（`screen_text.h`、`tf_log.c`）：

```powershell
gcc -std=c99 -Wall -I host_check/stubs_log -I host_check/stubs -I Application/ConfigLayer -I Application/ControlLayer -I Application/ModuleLayer -I Application/DeviceLayer -I Application/ProtocolLayer host_check/check_screen_text.c Application/DeviceLayer/tf_log.c -o host_check/check_screen_text.exe
```

日志事件文字（`log_text.h`），路径参数同上一条；MinGW 默认的 `snprintf` 截断时不补 `\0`，必须加 `-D__USE_MINGW_ANSI_STDIO=1`：

```powershell
gcc -std=c99 -Wall -D__USE_MINGW_ANSI_STDIO=1 -I host_check/stubs_log -I host_check/stubs -I Application/ConfigLayer -I Application/ControlLayer -I Application/ModuleLayer -I Application/DeviceLayer -I Application/ProtocolLayer host_check/check_log_text.c -o host_check/check_log_text.exe
```

Yaw 丝杠换算、找零方向与旧 Flash 参数迁移（`stubs_param/` 把参数扇区换成内存数组）：

```powershell
gcc -std=c99 -Wall -Wno-int-to-pointer-cast -I host_check/stubs_param -I host_check/stubs_log -I host_check/stubs -I Application/ConfigLayer -I Application/ControlLayer -I Application/ModuleLayer -I Application/DeviceLayer -I Application/ProtocolLayer -I Application/AlgorithmLayer host_check/check_yaw.c Application/ModuleLayer/yaw.c Application/ModuleLayer/mech_axis.c Application/ControlLayer/dart_param.c Application/AlgorithmLayer/param_record.c -o host_check/check_yaw.exe
```

转速反馈毛刺过滤：

```powershell
gcc -std=c99 -Wall -I Application/DeviceLayer host_check/check_speed_glitch.c -o host_check/check_speed_glitch.exe
```

各运行档位也可单独编：训练 `-DDART_RUN_MODE=1`，彩排再加 `-DDART_TRAIN_REHEARSAL=1`，比赛 `-DDART_RUN_MODE=2 -DDART_FEEDER_CALIBRATED=1`（不加后者应编译报错）。

V1.4 新增供弹模块检查（真实 `feeder.c`，舵机为假实现）和视觉帧检查：

```powershell
gcc -std=c99 -Wall -I host_check/overlay -I host_check/stubs -I Application/ConfigLayer -I Application/ModuleLayer -I Application/DeviceLayer -I Application/DriverLayer host_check/check_feeder.c Application/ModuleLayer/feeder.c -o host_check/check_feeder.exe
```

```powershell
gcc -std=c99 -Wall -I host_check/stubs -I Application/ProtocolLayer -I Application/AlgorithmLayer host_check/check_vision.c Application/ProtocolLayer/vision_frame.c Application/AlgorithmLayer/crc.c -o host_check/check_vision.exe
```

通用轴（mech_axis.c）的检查：超时按距离计算、RAM 软限位、点动超前、保持卡死、离线覆盖故障。

```powershell
gcc -std=c99 -Wall -I host_check/stubs -I Application/ConfigLayer -I Application/ModuleLayer host_check/check_axis.c Application/ModuleLayer/mech_axis.c -o host_check/check_axis.exe
```

```powershell
.\host_check\check_axis.exe
```

2.4G 帧协议（`link24g_frame.h`）的检查：CRC、往返编解码、拆包粘包、重同步、错误帧丢弃。

```powershell
gcc -std=c99 -Wall -I Application/ProtocolLayer host_check/check_link24g.c -o host_check/check_link24g.exe
```

```powershell
.\host_check\check_link24g.exe
```

V1.0 新增四项（测力、力闭环、裁判帧、Flash 参数记录），都只编译纯逻辑文件，不需要 fakes：

```powershell
gcc -std=c99 -Wall -I Application/ModuleLayer host_check/check_force_ctrl.c Application/ModuleLayer/force_ctrl.c -o host_check/check_force_ctrl.exe
```

```powershell
gcc -std=c99 -Wall -I Application/DeviceLayer host_check/check_loadcell.c Application/DeviceLayer/loadcell_logic.c -o host_check/check_loadcell.exe
```

```powershell
gcc -std=c99 -Wall -I host_check/stubs -I Application/ProtocolLayer -I Application/AlgorithmLayer host_check/check_judge.c Application/ProtocolLayer/judge_frame.c Application/AlgorithmLayer/crc.c -o host_check/check_judge.exe
```

```powershell
gcc -std=c99 -Wall -I Application/AlgorithmLayer host_check/check_param.c Application/AlgorithmLayer/param_record.c -o host_check/check_param.exe
```

V1.1 新增串口屏帧检查（`screen_frame.h`，纯头文件）：

```powershell
gcc -std=c99 -Wall -I Application/ProtocolLayer host_check/check_screen.c -o host_check/check_screen.exe
```

V1.3 新增调参接口检查（真实 `dart_tune.c` + `mech_axis.c`，电机用一阶惯性模型，限位用硬墙模拟）：

```powershell
gcc -std=c99 -Wall -I host_check/stubs -I Application/ConfigLayer -I Application/ControlLayer -I Application/ModuleLayer host_check/check_tune.c Application/ControlLayer/dart_tune.c Application/ModuleLayer/mech_axis.c -o host_check/check_tune.exe
```

V1.8 新增舵机调试接管检查（真实 `servo.c`，PWM 为假实现；只在调试档编译）：

```powershell
gcc -std=c99 -Wall -I host_check/stubs -I Application/ConfigLayer -I Application/DeviceLayer -I Application/DriverLayer host_check/check_servo.c Application/DeviceLayer/servo.c -o host_check/check_servo.exe
```

逐个运行生成的 exe。退出码为 0 表示全部通过。生成的 exe 是临时文件，用完后删除。

| 检查 | 项数（2026-11-16） | 覆盖 |
|---|---|---|
| check_fsm | 调试 148（2026-12-17，降级分支 151）；其余档位 2026-12-16 为训练 138 / 彩排 141 / 比赛 141，未重跑 | 状态机；收机同时回变力和 Yaw；按拉力拒绝卸力与长按打开、锁止状态下断力前先送回、连发保持打开；V1.9 找零后变力、Yaw 自动去记忆点（只一次、等找零回 home、无预设不动、调参期间等待）；V1.0 增加力闭环钩子（取消、冻结、F小记录、失败转故障）；V1.2 释放一发累计计数 +1；V1.3 调参命令字的模式门控、退出、上膛储能拒绝、参数截断；V1.4 第 2～4 发送镖勾镖顺序、储弹放行次数、勾镖段/放行中止后的恢复与不重复放行、视觉精瞄等待/失败/目标变化重瞄、力环与视觉降级 |
| check_feeder | 22（2026-11-28） | 供弹三动作、放行后立即挡回、中止挡回与确认、发序规则 |
| check_screen_text | 126（2026-12-17） | 屏上文字表非空、GB2312 合法、一行放得下，表长与枚举一致；拒绝原因选字；事件文字越界保护；最近事件环 |
| check_log_text | 78（2026-12-17） | 日志文字表长与枚举一致、拒绝与故障逐项顺序；整行格式；越界参数与截断 |
| check_yaw | 28（2026-12-17） | mm 换算、从最右往左找零的方向与时限、软限位、点动不误报堵转、预设表、记位与被拒条件；Flash V4 角度记录迁移到 V5 |
| check_speed_glitch | 9（2026-12-16） | 转速拼字节单帧过滤：实测片段、真实阶跃与急加速最多晚一帧、边界值 |
| check_vision | 7（2026-11-28） | 视觉帧往返、垃圾字节重同步、粘包拆包、CRC8/CRC16 错误丢弃、回传帧字段位置 |
| check_tune | 43（2026-12-10） | 未找零点动与速度统计、单轴找零回 home、GOTO 统计、往返计数与停止、参数截断与找零方向固定、卸力与退出、上膛 MID 保护和储能变化即停；V1.8 未写回计数 `par_dirty`、上膛越过 MID 或未找零拒绝卸力；越过 MID 的 GOTO 按 `move_rpm` 限速、上限 `LOADER_TUNE_SLOW_MAX`；在线最高转速 `par[].speed_max` 截断到 `*_SPEED_HARD_MAX`、默认限速跟随 |
| check_servo | 8（2026-12-10） | 调试接管角度初值等于上电脉宽、安全档内接管、已储能不接管撒放器、离开安全档清 enable 且回到安全档不自动恢复 |
| check_axis | 47（2026-12-17） | 通用轴；V0.3 到位保持死区；V0.4 故障转保持；V0.6 摇杆停住后的保持死区；V0.7 停稳冻结积分（带静摩擦模型） |
| check_link24g | 全部通过 | 2.4G 帧 |
| check_force_ctrl | 33 | 单向逼近、超调回退、稳定计时、漂移重调、各类失败、参数拒绝、NaN；V1.7 去极值均值、尖峰注入（调节/稳定/就绪三阶段）、出带确认、持续偏离仍修正 |
| check_loadcell | 36 | 换算与方向、未标定/未去皮、饱和、卡低、超时、双路一致性、平均与标定、峰峰值与采样率统计、已标定通道去皮/标定加锁 |
| check_judge | 16 | 粘包半包、CRC 错误重同步、0x0001/0x020A/0x0105/0x0201 解码、许可判定 |
| check_param | 21 | CRC32、槽封装、版本/长度校验、半写槽跳过、写满、位翻转回退；V1.2 V2 记录后追加 V3（布局升级兼容）、自动保存时机（静置、失败退避、tick 回绕） |
| check_screen | 23（2026-12-16） | CRC16-Modbus 标准值、与屏端字节一致（含记位、撤销固定帧）、0x10 往返（含负数）、CRC/长度错误、粘包与垃圾字节、半截帧重同步 |

## 维护

- `dart_fsm.c` 新增了对其他模块的调用时，要在 `fakes.c` 中补上对应的假实现。
- `stubs/` 中的头文件只用于隔离 HAL 和 CAN 依赖；字段要和固件中的同名结构保持一致。
- V1.5（2026-11-28）：灯语精简为心跳灯，`led_rule.c` 与 `check_led_rule` 一并删除；check_fsm 第 5 组的提示音检查改为检查启动被拒原因和步骤。
- 妙板移植（2026-11-11）：HAL 桩改名为 `stubs/stm32h7xx_hal.h`，检查用例和被测源码都没有改动。当天结果：check_fsm 53 项、check_axis 13 项、check_link24g 全部通过。
