/**
 ******************************************************************************
 * @file    dart_config.h
 * @author  RobotPilots 镖架电控
 * @brief   27 镖架编译开关、硬件映射与全部待标定参数
 * @version V0.1
 * @date    2026-11-02
 ******************************************************************************
 * @attention
 *  1. 本文件只放宏和参数，不放可执行逻辑；被 Module/Control 层引用。
 *  2. 标注 "待标定" 的数值均沿用 26 源码或为占位值，未经新机构实测，
 *     上机前必须由人工逐项确认方向、行程与脉宽。
 *  3. 位置单位统一为电机转子编码器累计计数(count，8192/转)，
 *     速度单位为电调反馈转子转速(rpm)，输出单位为电调原始电流指令(raw)。
 *
 * Copyright 2026 RobotPilots
 *
 * 修改日志：
 *  V0.1 2026-11-02 首版，从 26 工程迁移参数初值
 *  V0.8 2026-11-11 主控移植妙板 DM-MC02(STM32H723)：串口、舵机定时器、
 *                  蜂鸣器改到妙板资源；2.4G 改占 UART7；新增板卡段
 *  V0.9 2026-11-12 指示灯改用板载 WS2812(SPI6)，单灯按优先级显示
 *  V1.0 2026-11-16 接扩展板重新分配引脚：2.4G 移到 UART8，裁判独占 UART7；
 *                  接入 HX711 测力、力闭环、裁判解析、RP_Log 日志、
 *                  Flash 参数保存；24V 输出上电即开
 *  V1.1 2026-11-17 串口重新分配：裁判 UART7->USART1，串口屏 USART1->USART10，
 *                  RP_Log USART10->UART7；进主控的 RX 全部用耐 5V 引脚
 *  V1.2 2026-11-17 累计测试次数：按释放计，回到 SAFE 后自动存 Flash，
 *                  参数布局版本 2->3(兼容载入 V2 记录)
 *  V1.4 2026-11-28 新供弹流程(剪叉送镖、上膛勾镖、储弹放行)；比赛降级；
 *                  看门狗与 Flash 写入互斥；视觉协议与 Yaw 精瞄预留
 *  V1.5 2026-11-28 指示灯改为心跳灯(绿/红 1Hz 闪)，蜂鸣器只留上电提示音
 *  V1.6 2026-11-29 Yaw/变力每发预设表存 Flash，串口屏 sys 页可保存；
 *                  参数布局版本 3->4(兼容载入 V3/V2 记录)
 *  V1.7 2026-11-29 力闭环按一组样本的去极值均值判定，出带需连续确认
 ******************************************************************************
 */
#ifndef __DART_CONFIG_H
#define __DART_CONFIG_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* 板卡：妙板 DM-MC02 / STM32H723VGT6 + 24 针扩展 IO(说明书第 17 节) ------
 * FDCAN1 PD0/PD1   经典 CAN 1Mbps：0x201 变力、0x202 上膛R、0x203 上膛L
 * FDCAN2 PB5/PB6   经典 CAN 1Mbps：0x204 Yaw
 * UART5  PD2 RX    DBUS 遥控(PC12 被 UART5_TX 复用，不接线)
 * USART1 PA9/PA10  裁判系统(3 针口，耐 5V)
 * UART7  PE8 TX    RP_Log TF 日志板(4 针 GH 带 5V；PE7 TT 脚不接)
 * UART8  PE1/PE0   2.4G DL20，扩展 IO 17/15 脚，仅测试
 * UART9  PD15/PD14 扩展板备用口，扩展 IO 9/11 脚，不初始化
 * USART10 PE3/PE2  串口屏(4 针 GH 带 5V，耐 5V)
 * USB CDC          小电脑
 * TIM1_CH1 PE9 撒放器 / TIM1_CH3 PE13 剪叉A
 * TIM2_CH1 PA0 剪叉B  / TIM2_CH3 PA2  储弹限位
 * TIM12_CH2 PB15 蜂鸣器；SPI6_MOSI PA7 板载 WS2812
 * 测力1 HX711：SCK PC10 / DOUT PC11(扩展 IO 23/21 脚)
 * 测力2 HX711：SCK PE14 / DOUT PB9 (扩展 IO 13/24 脚)
 * 内部 Flash 扇区 7(0x080E0000，128KB)存参数，程序区限 896KB(见 sct)
 */
/* WARNING: 上电即打开 PC14/PC13 两路 24V 输出(OUT1/OUT2)，接在这两个口上的
 * 电调会随主控上电；电机输出仍为 0，需状态机或调参接口使能才会转。
 * 电调改从分电板取电时可改回 0。 */
#define DART_BOARD_OUT24V_ENABLE     (1)    /* 1:上电开 24V OUT1/2 */

/* 版本 ----------------------------------------------------------------------*/
#define DART_FW_VERSION              (0x00000200U)  /* 固件版本 0.2.0 */
#define DART_PARAM_VERSION           (5U)           /* Flash 参数布局版本，5 起 Yaw 存 mm */

/* 编译开关 ------------------------------------------------------------------*/
#define DART_FOOLPROOF_TWO_STEP      (0U)   /* 两步：储能/释放分开 */
#define DART_FOOLPROOF_DUAL_INPUT    (1U)   /* 双控件：拨轮+右摇杆 */
#define DART_FOOLPROOF_MODE          DART_FOOLPROOF_TWO_STEP

/* 供弹：开局第 1 发在滑块上；第 2~4 发由剪叉送镖、上膛勾镖 */
#define DART_FEED_SLOT_PRELOAD       (1)    /* 1:开局剪叉槽预装第2发 */
/* 0 时按人工装镖：打完发序不加，一直用第 1 发预设单发，连发关闭 */
#ifndef DART_FEEDER_CALIBRATED
#define DART_FEEDER_CALIBRATED       (0)    /* 1:供弹脉宽与勾镖位已标定 */
#endif

/* 运行档位：换档只改 DART_RUN_MODE，下面的开关自动跟随 ----------------------
 *   调试：调参与舵机接管开，裁判不检查，失败即中止
 *   训练：调参与舵机接管关，裁判不检查，失败即中止；赛前彩排再把
 *         DART_TRAIN_REHEARSAL 置 1，失败处理与比赛相同
 *   比赛：调参与舵机接管、2.4G 关，裁判许可生效，失败降级继续发
 * WARNING: 上场前必须为 DART_RUN_MATCH，总览页右上角应显示“比赛”。 */
#define DART_RUN_DEBUG               (0)    /* 调试档 */
#define DART_RUN_TRAIN               (1)    /* 训练档 */
#define DART_RUN_MATCH               (2)    /* 比赛档 */
#ifndef DART_RUN_MODE
#define DART_RUN_MODE                (DART_RUN_DEBUG) /* 当前档位 */
#endif
#ifndef DART_TRAIN_REHEARSAL
#define DART_TRAIN_REHEARSAL         (0)    /* 1:赛前彩排，仅训练档 */
#endif
#define DART_DEBUG_IF_ENABLE         (DART_RUN_MODE == DART_RUN_DEBUG) /* 调参/舵机接管 */
#define DART_JUDGE_BYPASS            (DART_RUN_MODE != DART_RUN_MATCH) /* 裁判许可旁路 */

/* 比赛降级：测力/力闭环失败改用该发位置表，视觉失败改用预设角，继续发；
 * 电机离线、轴故障、未找零仍禁止发射。比赛档与彩排开启，调试、训练
 * 档保持"失败即中止"以便暴露问题。 */
#ifndef DART_DEGRADE_ENABLE
#define DART_DEGRADE_ENABLE          ((DART_RUN_MODE == DART_RUN_MATCH) || \
                                      (DART_TRAIN_REHEARSAL != 0)) /* 1:降级继续发 */
#endif

#define DART_IWDG_ENABLE             (0)    /* 看门狗，人工验证后再开 */
/* NOTE: 擦 Flash 扇区时 CPU 停顿(典型 1.1 s，最大 2.2 s)。保存期间看门狗临时
 * 切到 64 分频(约 8 s)，保存完恢复；放宽后的超时不够时禁止写(返回 10)。 */
#define DART_IWDG_TIMEOUT_MS         (512U) /* LSI 32k/4 分频×4096，同 CubeMX */
#define DART_IWDG_SAVE_TIMEOUT_MS    (8192U)/* 保存时 64 分频×4096 */
#define DART_FLASH_STALL_MAX_MS      (2200U)/* 擦扇区最长停顿 ms */
#define DART_FLASH_WRITE_SAFE        ((DART_IWDG_ENABLE == 0) || \
                                      (DART_IWDG_SAVE_TIMEOUT_MS > (DART_FLASH_STALL_MAX_MS + 500U)))
/* 喂狗：每个窗口内控制、通信任务都跑过才喂；超时约 512 ms，
 * 窗口须长于通信周期 10 ms，并远小于超时 */
#define DART_WDG_WINDOW_MS           (100U) /* 存活检查窗口 ms */
#define DART_AUTO_ZERO_ENABLE        (1)    /* 方向已实测，自动找零 */
#define DART_AUTO_PRESET_ENABLE      (1)    /* 找零后变力、Yaw 自动去记忆点 */
#define DART_BUZZER_ENABLE           (0)    /* 1:板载蜂鸣器提示音，暂关 */

/* 模块开关：视觉帧格式与视觉组约定前保持 0 */
#define DART_JUDGE_ENABLE            (1)    /* 裁判解析 USART1 */
#define DART_VISION_ENABLE           (0)    /* 小电脑 USB CDC，协议待约定 */
#define DART_SCREEN_ENABLE           (1)    /* 串口屏 USART10 */
#define DART_LINK24G_ENABLE          (DART_RUN_MODE != DART_RUN_MATCH) /* 2.4G，比赛关 */
#define DART_LOADCELL_ENABLE         (1)    /* 双路 HX711 测力 */
#define DART_TF_LOG_ENABLE           (1)    /* RP_Log 日志 UART7 */
#define DART_PARAM_STORE_ENABLE      (1)    /* Flash 扇区 7 存参数 */

/* 累计测试次数(屏总览页“源于 xxx/7000 次的测试”) -----------------------
 * 每次释放 +1；SAFE 且电机无输出时自动存 Flash，只存计数，不会把 RAM 中
 * 未保存的测力/力闭环参数一起写进去。 */
#define SHOT_TOTAL_SAVE_DELAY_MS     (3000U)   /* 计数变化后静置再存 ms */
#define SHOT_TOTAL_RETRY_MS          (30000U)  /* 自动保存失败后重试 ms */
/* NOTE: 比赛配置不自动写 Flash，避免赛中 SAFE 间隙擦扇区停顿 */
#define SHOT_TOTAL_AUTOSAVE_ENABLE   (DART_RUN_MODE != DART_RUN_MATCH) /* 1:自动保存计数 */

/* 测力 HX711 x2：A 通道增益 128，CommunityTask 10ms 查询 ----------------*/
#define LOADCELL_TIMEOUT_MS          (200U)    /* 无新样本判离线 ms */
#define LOADCELL_AVG_NUM             (80U)     /* 去皮/标定平均样本数 */
#define LOADCELL_FORCE_MAX_N         (490.0f)  /* 50kg 量程，超出判饱和 */
#define LOADCELL_FB_SEL_DEFAULT      (0U)      /* 0双路均值 1仅CH1 2仅CH2 */
#define LOADCELL_CONS_ABS_N          (5.0f)    /* 双路差绝对允许 N，待标定 */
#define LOADCELL_CONS_REL            (0.05f)   /* 双路差相对允许，待标定 */
/* NOTE: 绳与滑轮摩擦使两路不等，实测静止最大约 20 N 属正常；超过只在屏上提醒 */
#define LOADCELL_NOTE_DIFF_N         (25.0f)   /* 屏提醒两路差 N，占位 */
#define LOADCELL_UNLOCK_KEY          (0xA5U)   /* 已标定通道去皮/标定解锁码 */
#define LOADCELL_TARE_MAX_N          (5.0f)    /* 去皮时允许最大力 N，占位 */

/* 力闭环：锁止后微调预紧，全部待标定 ---------------------------------------
 * NOTE: 目标力或增益为 0 视为未配置，力闭环拒绝启动，单发停在 AIM_TENSION
 * 并报 FAULT_FORCE_LOOP；默认 FORCE_MODE_DEFAULT=0 不启用。 */
#define FORCE_MODE_DEFAULT           (0U)      /* 0位置模式 1力闭环 */
#define FORCE_SHOT_TARGET_N_TABLE    { 0.0f, 0.0f, 0.0f, 0.0f } /* 每发目标力 N */
#define FORCE_TOL_N                  (2.0f)    /* 目标带半宽 N */
#define FORCE_HOLD_DRIFT_N           (4.0f)    /* 就绪后允许漂移 N */
#define FORCE_KP_CNT_PER_N           (0.0f)    /* 修正 count/N，0=未标定 */
#define FORCE_STEP_MAX_CNT           (20000)   /* 单次修正上限 count */
#define FORCE_TRIM_MAX_CNT           (300000)  /* 累计修正上限 count */
#define FORCE_BACKOFF_CNT            (20000)   /* 超调回退附加量 count */
#define FORCE_BACKOFF_MAX            (3U)      /* 超调回退次数上限 */
#define FORCE_RELOCK_MAX             (3U)      /* 就绪后重调次数上限 */
#define FORCE_DIR_SIGN               (1)       /* +1:位置增大力增大，待标定 */
#define FORCE_SETTLE_MS              (500U)    /* 目标带内持续 ms */
#define FORCE_MOVE_SETTLE_MS         (300U)    /* 每次修正后静置 ms */
#define FORCE_ADJUST_TIMEOUT_MS      (15000U)  /* 单次调节最长 ms */
#define FORCE_HOLD_MAX_MS            (30000U)  /* 就绪最长保持 ms */
#define FORCE_SAMPLE_FRESH_MS        (100U)    /* 样本新鲜度 ms */
#define FORCE_AVG_NUM                (6U)      /* 每次判定样本数 1~8 */
#define FORCE_TRIM_SPEED             (300.0f)  /* 修正限速 rpm */

/* 裁判系统(2027 通信协议 V1.0.0，USART1 115200) ---------------------------*/
#define JUDGE_ONLINE_TIMEOUT_MS      (1000U)   /* 无有效帧判离线 ms */
#define JUDGE_STATUS_FRESH_MS        (2500U)   /* 0x0001(1Hz)新鲜度 ms */
#define JUDGE_DART_CMD_FRESH_MS      (1000U)   /* 0x020A(3Hz)新鲜度 ms */
#define JUDGE_DART_INFO_FRESH_MS     (2500U)   /* 0x0105(1Hz)新鲜度 ms */
#define JUDGE_REQUIRE_REMAIN_TIME    (1)       /* 1:要求发射剩余时间>0，待联调 */

/* 2.4G 测试基地(DL20，UART8 115200) -------------------------------------*/
#define LINK24G_RESEND_MS            (60U)  /* 未回执重发间隔 ms */
#define LINK24G_MAX_TRIES            (15U)  /* 单条命令最多发送次数 */
#define LINK24G_ONLINE_TIMEOUT_MS    (500U) /* 状态超时判离线 ms */
#define LINK24G_TX_TIMEOUT_MS        (5U)   /* 单帧阻塞发送超时 ms */
#define LINK24G_PING_PERIOD_MS       (200U) /* 空闲心跳周期 ms */

/* 视觉(USB CDC)：帧格式见 vision_frame.h，V0 为预留，须与视觉组同版约定 ----
 * 精瞄：Yaw 先到预设角，再按每个新帧的误差修正，连续收敛后锁定修正量；
 * 修正量对后续各发有效，裁判选定目标变化时清零。 */
#define VISION_OFFLINE_MS            (200U)    /* 无有效帧判离线 ms，待定 */
#define VISION_TX_PERIOD_MS          (20U)     /* 状态回传周期 ms */
#define VISION_TARGET_MASK           (1UL << 3)/* 用视觉的目标，bit=judge_target_e */
#define VISION_UNKNOWN_TARGET_ON     (0)       /* 1:无裁判目标信息仍用视觉 */
/* 视觉误差为角度，丝杠为 mm：按设计 18° 对应约 90mm 推算，未实测 */
#define YAW_MM_PER_DEG               (5.0f)
#define YAW_VISION_CALIBRATED        (0)       /* 1:YAW_MM_PER_DEG 与正方向已实测 */
#define YAW_VISION_GAIN              (0.5f)    /* 每帧修正=误差×增益，待调 */
#define YAW_VISION_TOL_DEG           (0.25f)   /* 收敛带 deg，26 值单位待核 */
#define YAW_VISION_OK_FRAMES         (10U)     /* 连续收敛帧数，26 值 */
#define YAW_VISION_TIMEOUT_MS        (2000U)   /* 精瞄超时 ms，26 值 */
#define YAW_VISION_STEP_MAX_DEG      (0.5f)    /* 单帧修正上限 deg，占位 */
#define YAW_VISION_TRIM_MAX_DEG      (3.0f)    /* 累计修正上限 deg，占位 */

/* 通用 ----------------------------------------------------------------------*/
#define DART_SHOT_MAX                (4U)   /* 每局最多装 4 镖 */
#define DART_CTRL_PERIOD_MS          (1U)   /* 控制任务周期 */
#define DART_MONITOR_PERIOD_MS       (1U)   /* 监控任务周期 */
#define DART_COMMUNITY_PERIOD_MS     (10U)  /* 外设轮询周期 */
#define DART_LED_PERIOD_MS           (50U)  /* 指示灯周期 */
#define DART_LED_BLINK_MS            (500U) /* 心跳亮/灭各 ms */
#define DART_RGB_BRIGHTNESS          (64U)  /* WS2812 亮度 0~255 */

/* CAN 映射 ------------------------------------------------------------------*/
/* CAN1：上膛 L/R 与变力，控制帧 0x200 的 0~5 字节 */
/* NOTE: 2026-12-10 按实物电调 ID：变力 1、右 2、左 3 */
#define DART_CAN_ID_LOADER_L         (0x203U)  /* 左侧电调 ID 3 */
#define DART_CAN_ID_LOADER_R         (0x202U)  /* 右侧电调 ID 2 */
#define DART_CAN_ID_TENSION          (0x201U)  /* 中间变力电调 ID 1 */
/* CAN2：Yaw 2006，电调 ID 保持 4，控制帧 0x200 的 6~7 字节 */
#define DART_CAN_ID_YAW              (0x204U)
#define DART_CAN_TX_ID_GROUP_LOW     (0x200U)  /* ID1~4 控制帧 */

#define DART_MOTOR_OFFLINE_CNT       (100U) /* 心跳计数上限，1ms/次 */

/* 输出限幅(raw) -------------------------------------------------------------*/
#define DART_3508_OUT_MAX            (16000.0f)  /* 正式值，首调用 3000 */
#define DART_2006_OUT_MAX            (9000.0f)   /* 正式值，首调用 2000 */

/* 舵机 PWM(µs)：TIM1/TIM2 1MHz 计数，周期 20ms ----------------------------*/
#define DART_SERVO_PULSE_MIN         (500U)   /* 舵机绝对下限 */
#define DART_SERVO_PULSE_MAX         (2500U)  /* 舵机绝对上限 */

/* 撒放器 TIM1_CH1 PE9：270° 舵机，脉宽 = 500 + 角度/270*2000。
 * NOTE: 2026-12-15 空钩标定，带簧实扣后还需确认 */
#define TRIGGER_PULSE_LOCK           (500U)   /* 锁止 0°，已在脉宽下限 */
#define TRIGGER_PULSE_RELEASE        (1041U)  /* 释放(打开) 73° */
#define TRIGGER_SETTLE_MS            (500U)   /* 舵机动作等待 ms：73° 按标称 0.23s/60° 约 280，留约 1.8 倍，带簧待实测 */

/* 供弹三舵机(剪叉 A/B + 储弹限位)，脉宽与时间均为占位，待标定。
 * NOTE: 第 2~4 发：剪叉降下送镖 -> 上膛越过镖 -> 回勾 -> 剪叉升起 -> 下拉；
 * 剪叉升起后限位放行一枚落入剪叉槽，随即挡回，防止下一枚跟着落下。 */
#define FEEDER_LIFT_A_PULSE_HOME     (1500U)  /* 剪叉A 升起(接镖位，初始) */
#define FEEDER_LIFT_A_PULSE_DOWN     (1500U)  /* 剪叉A 降下(送镖到导轨) */
#define FEEDER_LIFT_B_PULSE_HOME     (1500U)  /* 剪叉B 升起(接镖位，初始) */
#define FEEDER_LIFT_B_PULSE_DOWN     (1500U)  /* 剪叉B 降下(送镖到导轨) */
#define FEEDER_STOP_PULSE_LOCK       (1500U)  /* 限位 挡住 */
#define FEEDER_STOP_PULSE_OPEN       (1500U)  /* 限位 放行 */
#define FEEDER_LIFT_MOVE_MS          (600U)   /* 剪叉升降等待 ms，待实测 */
#define FEEDER_DROP_OPEN_MS          (200U)   /* 限位放行保持 ms，占位 */
#define FEEDER_DROP_CLOSE_MS         (300U)   /* 限位挡回等待 ms，占位 */

/* 上膛双 3508(CAN1 L 0x203 / R 0x202) -------------------------------------*/
/* NOTE: 2026-12-10 空载实测：手推验证 R=-L 镜像正确，往下(锁止端)为正；
 *       找零 3 次零点差 40 count；手推到底 1244619 count(已含余量)。
 *       上膛断电可被反推，停住须靠电机拉住。MID/DOWN 须挂拉簧后标定。 */
#define LOADER_DIR_SIGN              (1)       /* 实测：往下锁止端为正 */
#define LOADER_R_MIRROR_SIGN         (-1.0f)   /* 实测：R 输出=-L */
#define LOADER_ZERO_SPEED            (-1000.0f)/* 堵转找零转速 rpm */
#define LOADER_ZERO_OUT_MAX          (4000.0f) /* 找零电流限幅 raw */
#define LOADER_ZERO_SPD_KP           (1.0f)    /* 找零速度环，26 值 */
#define LOADER_ZERO_SPD_KI           (0.1f)
#define LOADER_ZERO_SPD_IMAX         (10000.0f)
#define LOADER_STALL_OUT_MIN         (1000.0f) /* 26：|指令|≥1000 */
#define LOADER_STALL_SPEED_MAX       (10.0f)   /* 26：转速≤10 rpm */
#define LOADER_POS_UP                (20000)   /* 回升位=找零后回转量 count，待确认 */
#define LOADER_POS_MID               (260000)  /* 实测约28万碰到滑台，留2万；滑台加长后 */
#define LOADER_POS_DOWN              (1235500) /* 实测：滑台加长后目视对齐，锁后约135N，实扣过 */
#define LOADER_POS_CATCH             (LOADER_POS_DOWN) /* 卸力接住位 count，同锁止位；实测接得住 */
/* 勾镖：越过剪叉送下的镖再回勾；占位=UP(不动)，实测后填写 */
#define LOADER_POS_HOOK_PASS         (LOADER_POS_UP)   /* 越过镖位 count，待实测 */
#define LOADER_POS_HOOK_BACK         (LOADER_POS_UP)   /* 回勾位 count，待实测 */
#define LOADER_SPEED_HOOK            (LOADER_SPEED_SLOW) /* 勾镖段限速 rpm */
#define LOADER_POS_MIN               (0)       /* 软限位下限 */
#define LOADER_POS_MAX               (1235500) /* 用户确认不能再往下；同锁止位 */
#define LOADER_SPEED_FAST            (7500.0f) /* 空程转速 rpm */
#define LOADER_SPEED_HARD_MAX        (LOADER_SPEED_FAST) /* 调参最高速上限 rpm */
#define LOADER_SPEED_SLOW            (1200.0f) /* 接住/勾镖慢速 rpm */
/* NOTE: 下拉只用于 MID->DOWN；接住锁止滑台、勾镖仍用 SLOW，避免撞击 */
#define LOADER_SPEED_PULL            (4000.0f) /* 实调：带载1.69s，不冲过 */
#define LOADER_TUNE_SLOW_MAX         (4000.0f) /* 调参越MID限速上限 rpm */
#define LOADER_ARRIVE_ERR            (400.0f)  /* 到位误差 count */
#define LOADER_ARRIVE_SPEED          (20.0f)   /* 到位转速 rpm */
#define LOADER_ARRIVE_HOLD_MS        (20U)     /* 到位持续 */
/* NOTE: 实测停住后积分反复推动：空载误差 ±58、带簧最多 95 count；
 *       带内停稳即冻结积分(不松手)，2 倍带宽须 < ARRIVE_ERR */
#define LOADER_FREEZE_BAND           (100)     /* 停稳冻结误差带 count */
#define LOADER_ZERO_TIMEOUT_MS       (15000U)  /* 底到顶 1000rpm 约 9 s */
#define LOADER_MOVE_TIMEOUT_MS       (6000U)   /* 运动超时下限，实际按距离放大 */
#define LOADER_HOLD_STALL_ERR        (20000)   /* 保持卡死判定误差 count，待确认 */
#define LOADER_JOG_LEAD_MAX          (50000)   /* 点动最大超前 count，待确认 */
#define LOADER_JOG_GAIN              (0.5f)    /* 点动增益，满杆≈2400rpm */

/* 变力 3508 丝杆(CAN1 0x201) ----------------------------------------------*/
#define TENSION_CNT_PER_MM           (110592)  /* 实测 count/mm */
/* NOTE: 2026-12-10 实测：1:27 减速、导程 2 mm，221184 count/输出圈，
 *       110592 count/mm。零点为上端硬限位(放松端)，往下为逻辑正向(拉紧)。
 *       找零转速越快零点越深(500→1500 rpm 约深 0.35 mm)，
 *       故找零转速与推力定下后不要再改，改了须重测零点和行程。 */
#define TENSION_DIR_SIGN             (1)       /* 实测：往下拉紧为正 */
#define TENSION_ZERO_SPEED           (-1500.0f)/* 实调，往上撞硬限位 */
#define TENSION_ZERO_OUT_MAX         (2500.0f) /* 实调，须 > 堵转门限 */
#define TENSION_ZERO_SPD_KP          (1.0f)    /* 找零速度环，26 值 */
#define TENSION_ZERO_SPD_KI          (0.1f)
#define TENSION_ZERO_SPD_IMAX        (20000.0f)/* 实调，ki×imax>门限 */
#define TENSION_STALL_OUT_MIN        (2000.0f) /* 26：|指令|≥2000 */
#define TENSION_STALL_SPEED_MAX      (10.0f)   /* 26：转速≤10 rpm */
#define TENSION_POS_HOME             (4786247) /* 26 值，发射位占位 */
#define TENSION_ZERO_BACKOFF         (650000)  /* 实调，零点下 5.9 mm */
#define TENSION_POS_MIN              (TENSION_CNT_PER_MM) /* 零点下1mm，不顶死 */
#define TENSION_POS_MAX              (18323680)/* 实调，零点下 16.6 cm */
#define TENSION_SPEED_MAX            (8000.0f) /* 实调：2.25s，9000冲过 */
/* NOTE: 机械确认丝杆可提速；3508 24V 空载转子约 9000 rpm */
#define TENSION_SPEED_HARD_MAX       (9000.0f) /* 调参最高速上限 rpm */
#define TENSION_ARRIVE_ERR           (3000.0f) /* 到位误差 count */
#define TENSION_ARRIVE_SPEED         (100.0f)  /* 到位转速 rpm */
#define TENSION_ARRIVE_HOLD_MS       (50U)     /* 到位持续 */
#define TENSION_ZERO_TIMEOUT_MS      (120000U) /* 底到顶 1500rpm 约 90 s */
#define TENSION_MOVE_TIMEOUT_MS      (8000U)   /* 运动超时下限，实际按距离放大 */
#define TENSION_HOLD_STALL_ERR       (20000)   /* 保持卡死判定误差 count，待确认 */
/* NOTE: 丝杆自锁，到位后误差≤死区即松开输出；2 倍死区须 < ARRIVE_ERR */
#define TENSION_HOLD_BAND            (1000)    /* 松开死区 count≈9 µm */
#define TENSION_JOG_LEAD_MAX         (50000)   /* 点动最大超前 count，待确认 */
#define TENSION_JOG_GAIN             (1.65f)   /* 满杆≈8000rpm，实调上限 */

/* 平 Yaw 2006(CAN2 0x204) -------------------------------------------------*/
#define YAW_DIR_SIGN                 (-1)      /* 零点在最右，往左为正 */
#define YAW_CNT_PER_MM               (73728.0f)/* 8192*36/4，丝杠导程 4mm */
/* NOTE: 2026-12-16 实调：同参数连续 3 次零点差 0.055 mm；1500 rpm 比 500
 *       深约 0.5 mm，找零转速与电流上限定下后不要再改 */
#define YAW_ZERO_SPEED               (-2000.0f)/* 实调，往最右撞限位 */
#define YAW_ZERO_OUT_MAX             (2500.0f) /* 实调，须 > 堵转门限 */
#define YAW_ZERO_SPD_KP              (1.0f)    /* 找零速度环，26 值 */
#define YAW_ZERO_SPD_KI              (0.1f)
#define YAW_ZERO_SPD_IMAX            (10000.0f)
#define YAW_STALL_OUT_MIN            (1000.0f) /* 26：|指令|≥1000 */
#define YAW_STALL_SPEED_MAX          (50.0f)   /* 26：转速≤50 rpm */
/* NOTE: 2026-12-16 手转两端：6730172 / 6606101 count = 91.3 / 89.6 mm，
 * 图纸 89 mm；碰停位置差 1.7 mm，限位按短的留量；10 mm 已用尺核对 */
#define YAW_MM_MIN                   (2.0f)    /* 软限位 mm，离右端 2mm */
#define YAW_MM_MAX                   (87.0f)   /* 软限位 mm，离左端约 2.6mm */
#define YAW_MM_CENTER                (44.5f)   /* 软限位中点 mm */
#define YAW_ZERO_BACKOFF_MM          (5.0f)    /* 找零后回退到 mm，软限位内留 3mm */
#define YAW_SPEED_MAX                (8000.0f) /* 实调，50mm 3.7s，冲过<1um */
#define YAW_SPEED_HARD_MAX           (YAW_SPEED_MAX) /* 调参最高速上限 rpm */
#define YAW_ARRIVE_ERR               (737.0f)  /* 到位误差 count≈0.01mm，待调 */
#define YAW_ARRIVE_SPEED             (50.0f)   /* 到位转速 rpm */
#define YAW_ARRIVE_HOLD_MS           (100U)    /* 到位持续 */
#define YAW_ZERO_TIMEOUT_MS          (40000U)  /* 最左到最右约 25s，留 0.6 倍 */
#define YAW_MOVE_TIMEOUT_MS          (5000U)   /* 运动超时下限，实际按距离放大 */
#define YAW_HOLD_STALL_ERR           (5000)    /* 保持卡死误差≈0.07mm，<点动超前 */
#define YAW_JOG_LEAD_MAX             (40000)   /* 点动超前≈0.54mm，≥满杆转速/kp */
/* 摇杆按平方给速度：满杆 14.5mm/s≈7830rpm，半杆 3.6，一成 0.15 */
#define YAW_JOG_MM_PER_MS            (-0.0145f)/* 满杆 mm/ms，右推往右 */

/* PID(26 源码初值：外环 位置->转速，内环 转速->电流) ---------------------*/
#define LOADER_POS_KP                (0.2f)    /* 实调，0.3 起冲过，0.4 冲 6000 */
#define LOADER_SPD_KP                (12.0f)   /* 实调，26 值 18 停住抖 */
#define LOADER_SPD_KI                (0.1f)    /* 实调，0.45 超调 45% */
#define LOADER_SPD_IMAX              (100000.0f)/* 实调，积分顶1万≥带载1.3倍 */
#define TENSION_POS_KP               (0.3f)
#define TENSION_SPD_KP               (10.0f)
#define TENSION_SPD_KI               (0.1f)
#define TENSION_SPD_IMAX             (10000.0f)
#define YAW_POS_KP                   (0.2f)    /* 实调，26 值 0.4 */
#define YAW_SPD_KP                   (13.0f)   /* 实调，pos_kp 0.4 时 5、8 会持续抖 */
#define YAW_SPD_KI                   (0.2f)
#define YAW_SPD_IMAX                 (10000.0f)

/* 堵转持续时间(26：连续 100 次，1ms 调用) -------------------------------*/
#define STALL_HOLD_MS                (100U)    /* 持续时间 ms */

/* 释放许可保持带：曾到位后，发射时允许的偏离(待标定) --------------------*/
#define YAW_FIRE_HOLD_ERR            (2212.0f) /* ≈0.03mm，到位带 3 倍 */
#define YAW_FIRE_HOLD_SPEED          (100.0f)  /* rpm */
#define TENSION_FIRE_HOLD_ERR        (9000.0f) /* count，到位带 3 倍 */
#define TENSION_FIRE_HOLD_SPEED      (200.0f)  /* rpm */
#define LOADER_FIRE_HOLD_ERR         (2000.0f) /* count，离滑台仍远 */
#define LOADER_FIRE_HOLD_SPEED       (100.0f)  /* rpm */

/* 蜂鸣器：TIM12_CH2 PB15，240MHz/(PSC+1)/(ARR+1=2000) ---------------------
 * NOTE: 定时器时钟按 APB1=120MHz 推算为 240MHz，音调以实机为准。 */
#define BUZZER_PSC                   (29U)     /* 4kHz */
#define BUZZER_PWM                   (1000U)   /* 占空比 50% */

/* 单发时序 ------------------------------------------------------------------*/
#define SHOT_FIRE_SETTLE_MS          (800U)    /* 释放后等待出膛 */
#define SHOT_STEP_TIMEOUT_MS         (10000U)  /* 非运动步骤超时 */
#define MANUAL_RELEASE_CONFIRM_MS    (3000U)   /* 卸力二次确认窗口 */

/* 开机/手动防误开兜底：测力有效且拉力达到此值视为滑台扣在底部 --------------
 * NOTE: 实测在顶最高约 70 N(变力 12.7 cm)，锁止位最低约 111 N(变力在顶)，
 *       取中间值；两路差大或断一路按较大的一路判断；全断且未证实没扣着时须再拨一次。换拉簧或重标测力后须重测。 */
#define HOOK_FORCE_MIN_N             (90.0f)   /* ≥此值视为滑台扣住 N */
/* NOTE: 挂绳、变力最松时实测最低约 36 N，低于 20 N 说明没挂绳或传感器脱落，
 *       读数不能证明没扣住。20 为占位，换绳或重标测力后须重看。 */
#define HOOK_FORCE_TRUST_N           (20.0f)   /* <此值视为测力不可信 N */
#define HOOK_CLEAR_HOLD_MS           (1000U)   /* 拉力低持续多久才算没扣 ms */
#define HOOK_CONFIRM_MIN_MS          (1000U)   /* 测力断：两拨最短间隔 ms */
#define HOOK_CONFIRM_MAX_MS          (10000U)  /* 测力断：第二拨有效期 ms */

/* 受控回退与人工卸力(待标定) -----------------------------------------------*/
#define LOADER_SPEED_RETREAT         (800.0f)  /* 回退/卸力送回限速 rpm */
#define LOADER_SPEED_RETREAT_SINGLE  (400.0f)  /* 单侧电机回退限速 rpm，待确认 */
#define LOADER_SINGLE_HOLD_MAX_MS    (5000U)   /* 单侧电机保持上限，超时自动回退 */
#define UNLOAD_REDUCE_TENSION        (0)       /* 1:卸力前先降预紧 */
#define TENSION_POS_UNLOAD           (TENSION_POS_HOME) /* 卸力预紧位 count，占位 */
#define UNLOAD_OPEN_HOLD_MS          (300U)    /* 开锁后电机接住等待 */

/* 遥控 ----------------------------------------------------------------------*/
#define RC_WHEEL_TRIG_THRESH         (500)     /* 拨轮触发阈值 */
#define RC_WHEEL_RELEASE_THRESH      (100)     /* 拨轮回中阈值 */
#define RC_STICK_DEADBAND            (30)      /* 摇杆死区 */
#define RC_STICK_CONFIRM_THRESH      (600)     /* 双控件确认阈值 */
#define RC_STICK_FULL                (660.0f)  /* 摇杆满量程 */
#define RC_WHEEL_UP_SIGN             (-1)      /* 上拨为负，待实物确认 */

/* 每发预设(待人工标定) ----------------------------------------------------*/
/* Yaw 丝杠位置 mm(零点最右)，下标 0~3 对应第 1~4 发；占位为中点 */
#define YAW_SHOT_MM_TABLE            { YAW_MM_CENTER, YAW_MM_CENTER, \
                                       YAW_MM_CENTER, YAW_MM_CENTER }
/* 变力目标位置 count，下标 0~3 对应第 1~4 发 */
#define TENSION_SHOT_POS_TABLE       { TENSION_POS_HOME, TENSION_POS_HOME, \
                                       TENSION_POS_HOME, TENSION_POS_HOME }

/* 配置保护 ----------------------------------------------------------------*/
#if (DART_RUN_MODE != DART_RUN_DEBUG) && (DART_RUN_MODE != DART_RUN_TRAIN) && \
    (DART_RUN_MODE != DART_RUN_MATCH)
#error "DART_RUN_MODE 只能是调试、训练、比赛三档之一"
#endif
#if (DART_TRAIN_REHEARSAL != 0) && (DART_RUN_MODE != DART_RUN_TRAIN)
#error "赛前彩排 DART_TRAIN_REHEARSAL 只能在训练档打开"
#endif
#if (DART_VISION_ENABLE != 0) && (YAW_VISION_CALIBRATED == 0)
#error "启用视觉前须实测 YAW_MM_PER_DEG 与正方向(YAW_VISION_CALIBRATED=1)"
#endif
#if (DART_RUN_MODE == DART_RUN_MATCH)
#if (DART_JUDGE_ENABLE == 0)
#error "比赛档必须启用裁判系统"
#endif
#if (DART_LINK24G_ENABLE != 0)
#error "比赛档必须关闭 2.4G 基地同步"
#endif
#if (DART_DEGRADE_ENABLE == 0)
#error "比赛档必须开启失败降级"
#endif
#if (DART_FEEDER_CALIBRATED == 0)
#error "比赛档要求供弹已标定(DART_FEEDER_CALIBRATED=1)，否则只能打第 1 发"
#endif
#endif

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  浮点绝对值，替代 rp_math.h 中会与 stdlib 冲突的 abs 宏
 */
static inline float Dart_Abs_F(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
 * @brief  浮点限幅
 */
static inline float Dart_Clamp_F(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

/**
 * @brief  判断 now 是否已超过 start 后 span 毫秒(兼容计数回绕)
 */
static inline bool Dart_Time_Elapsed(uint32_t now, uint32_t start, uint32_t span)
{
    return (uint32_t)(now - start) >= span;
}

#endif /* __DART_CONFIG_H */
