# RP27 镖架串口屏工程

屏幕：淘晶驰 TJC4827T143_011，480×272。接主控（妙板）USART1，115200 8N1，屏 5V 另接并共地。

| 文件 | 说明 |
| --- | --- |
| `RP27_Dart_Screen.HMI` | 屏工程，由脚本生成，可用 USART HMI 打开、编译、下载 |
| `images/NN_*.png` | 13 张背景图（常态与按下态），编号即图片 ID |
| `tools/layout.py` | 版面：控件名、坐标、字体、配色，两个脚本共用 |
| `tools/render_bg.py` | 渲染背景图（中文标签、卡片、RP 队标都画在图里） |
| `tools/build_hmi.py` | 不经编辑器直接生成 `.HMI` |
| `tools/rp_logo_mask.png` | RP 队标蒙版，取自《深圳大学RobotPilots战队 总章程V8.0》封面 |

## 状态

- 已完成：`.HMI` 结构自检。容器表、main.HMI 和 8 个页面的校验都能复算；13 张图片解码后与 PNG 逐像素一致。
- 已完成：2026-11-17 由人工用 USART HMI 打开，8 页全部加载，编译 0 错误。
- 未做：模拟器逐项点测（导航、键盘输入、各帧内容）。
- 未下载到屏，主控侧协议尚未实现（`screen_protocol.c` 仍是桩）。

## 重新生成

依赖：Python 3、Pillow、numpy（本机已有），Windows 字体 msyh/msyhbd/DIN Next LT Pro。

```powershell
cd G:\STM32_ALL\RM\code\damiao_board\RP27_Dart_H7\Screen\tools
python render_bg.py
python build_hmi.py        # 可选参数：[26工程.HMI] [输出路径]
```

`build_hmi.py` 默认从 `G:\STM32_ALL\RM\code\26_code\uart_cotrol.HMI` 取字库、控件模板和系统键盘页，也可以把路径作为第一个参数传入。

- 改控件坐标或名字：改 `layout.py`，然后两个脚本都要重跑。
- 改事件代码：改 `build_hmi.py` 里对应的 `build_*` 函数。
- 也可以直接在编辑器里改 `.HMI`；编辑器保存以后，再运行脚本会覆盖编辑器里的改动。

NOTE: HMI 格式是从样本逆向出来的，没有官方文档。页面校验只在已知的 32 组“长度 + 控件数”上能算（`PAGE_D` 表）。只对上长度、控件数不同的页面，编辑器打开时会直接丢弃。脚本分两步把每页补到表里的一组：

- 追加空变量控件 `pad0`、`pad1`……，把控件数补够；
- 追加 `//---` 注释行，把长度补够。

这两种补位都不参与逻辑，不要删。表里没有合适组合时，脚本会报错。

## 页面

| ID | 页面 | 内容 |
| --- | --- | --- |
| 0 | start | 开机进度条，约 1.7 s 后进 main |
| 1 | main | 总览：机构状态、故障、已发数、两路拉力、裁判/遥控/电机/测力状态、6 个导航 |
| 2 | shot | 四发参数：Yaw、变力位置、目标拉力 |
| 3 | mech | 上膛位置与速度、变力零位 |
| 4 | feed | 扳机、剪叉 A/B、储弹限位舵机，每个两档脉宽 |
| 5 | force | 实时测力，力控模式、反馈来源、目标带，去皮 |
| 6 | keybdB | 系统数字键盘（沿用 26 工程，只改配色） |
| 7 | sys | 固件/参数版本、上电载入、最近保存、保存次数、保存到 Flash（需二次确认） |

图片 ID：0 start，1/2 main，3/4 shot，5/6 mech，7/8 feed，9/10 force，11/12 sys（偶数为按下态，start 除外）。

字库 ID（沿用 26 工程）：0 = 24px 黑体 GB2312 全字库，1 = 24px ASCII，3 = 16px ASCII，4 = 12px ASCII；2 是 16px 子集，不要用。

## 屏 → 主控

帧格式：`A6 | CMD | LEN | 载荷 | CRC16`。

- LEN 是载荷字节数。
- 载荷是 int32 小端。
- CRC16-Modbus（初值 0xFFFF），覆盖 A6 到载荷末尾，低字节在前。

| CMD | 触发 | 载荷 |
| --- | --- | --- |
| 0x01 页面/读取 | 进入 main；导航按钮；各页“读取” | 1 字节页面 ID |
| 0x02 心跳 | main、force 页每 1 s | 1 字节页面 ID |
| 0x10 发射参数 | shot“应用” | 12×int32：Yaw1–4（×100）、位置1–4（计数）、拉力1–4（N×10） |
| 0x11 上膛 | mech“应用” | 6×int32：回升位、快段终点、下拉锁止位、变力零位（计数）、快速、慢速（rpm） |
| 0x12 舵机 | feed“应用” | 8×int32：扳机锁止/释放、剪叉A接/放、剪叉B接/放、储弹挡住/放行（μs） |
| 0x13 力控 | force“应用” | 3×int32：模式（0 位置，1 力闭环）、反馈（0 均值，1 测力1，2 测力2）、目标带（N×10） |
| 0x20 动作 | sys 二次确认保存；force 去皮 | 1×int32：1 保存 Flash，2 去皮 |

- 进入参数页的 0x01 帧只由导航按钮发送。从键盘返回不会重发，所以草稿不会被主控回读覆盖。
- “应用”只把参数发给主控，参数是否写进 RAM 由主控决定；要写 Flash，在 sys 页保存。
- 单位与缩放是界面约定，主控实现时须逐项核对，并做范围检查。

## 主控 → 屏

发送 TJC 文本指令，GB2312 编码，每条以 `FF FF FF` 结尾。参数页输入框和状态控件都是全局控件，不在该页时也能写入。

```text
lk=3                         每次状态推送都写；屏上每秒减 1，减到 0 显示 NO LINK
main.t_state.txt="待机"       main.t_fault.txt="--"    main.n_shot.val=2
main.x_f1.val=1234           main.x_f2.val=1230       （N×10）
main.t_judge.txt="OK"        main.t_rc.txt / t_motor.txt / t_lc.txt
shot.x_y1.val=…  shot.n_p1.val=…  shot.x_f1.val=…     （1–4）
mech.n_lup.val=…  n_lmid / n_ldn / n_thome / n_lfast / n_lslow
feed.n_s1a.val=…  n_s1b … n_s4b
force.x_c1.val / x_c2.val / x_avg.val   force.t_lcs.txt="OK"
force.va_mode.val=0   force.va_fb.val=0   force.x_tol.val=50
sys.t_fw.txt="V0.7"  sys.n_pv.val=1  sys.t_load.txt="OK"  sys.t_save.txt="--"  sys.n_sc.val=0
<页>.t_msg.txt="已应用"       应用/保存结果提示
```

force 页按钮的文字由屏上的定时器根据 `va_mode` 和 `va_fb` 刷新，主控只需写这两个变量。

## 首次验收（人工）

1. 用 USART HMI 打开工程，逐页检查画面并编译，确认 0 错误。
2. 在模拟器里点导航、键盘输入、“应用”，看串口输出是否与上表的帧一致。
3. 下载到屏，接主控前先用 USB-TTL 抓帧，核对 CRC。
