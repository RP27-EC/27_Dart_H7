/**
 ******************************************************************************
 * @file    dart_fsm.h
 * @author  RobotPilots 镖架电控
 * @brief   整机模式仲裁 + 单发状态机(唯一的机构请求发起者)
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  模式(S1，向 2026 看齐)：上 MANUAL / 中 SEMI_AUTO / 下 SAFE；AUTO(裁判驱动)仅预留。
 *  单发：IDLE -> LOAD_PREP -> [FEED_LOWER -> HOOK_PASS -> HOOK_BACK -> FEED_RAISE]
 *        -> LOAD_MID -> LOAD_DOWN -> LOCK -> LOAD_RETURN -> AIM_TENSION
 *        -> ARMED -> FIRING -> RESET -> IDLE
 *  方括号为第 2~4 发的送镖勾镖段：剪叉降下把镖送到导轨，上膛下行越过镖
 *  再回勾让镖挂上滑块，剪叉升起；进入 LOAD_MID 时若储弹处还有镖，
 *  并行放行一枚进剪叉槽(每发最多一次)。连续上膛(S2 中)即四发骨架。
 *  1. 防呆(两步)：拨轮第一次上拨启动储能流程，到 ARMED 后再次上拨才释放；
 *     流程中的上拨被忽略，不缓存。双控件模式下释放还需右竖摇杆推满。
 *  2. 拨轮下拨 / 离开 SEMI_AUTO / 关控：流程中止为 ABORTED，机构保持，
 *     撒放器不动作；恢复须重新上拨，不会自动重放击发。
 *  3. 储能状态 energy：上电默认 RELEASED(不再要求开机长按 3 秒确认)。
 *     兜底：撒放器未打开且测力有效、拉力 >= HOOK_FORCE_MIN_N(疑似扣在底部重启)时，
 *     禁止直接启动/直接开锁/收机/调上膛，改走 3 秒内双拨卸力；两路差大或断一路时按较大的一路判断。
 *     上电后拉力低持续 1 s 即证实没扣着(hook_ok)，之后测力断了也不拦；
 *     两路都断且未证实时：半自动须隔 1~10 s 再拨一次才启动，手动单拨不开锁，只能双拨卸力。
 *     半自动锁止置 STORED；锁止步骤中止或带锁点动上膛置 UNKNOWN。
 *     可能储能时不允许直接打开撒放器，走卸力流程(接住 -> 开锁 -> 限速送回)。
 *  4. 送镖勾镖段或储弹放行被中止后不自动重做：S2 上位上拨被拒(FEED_BROKEN)；
 *     S2 下位上拨表示人工已把镖挂上滑块，从剪叉升起继续。
 *  8. 比赛降级(DART_DEGRADE_ENABLE)：力环失败改用该发位置表，视觉精瞄失败
 *     改用预设角，记 degrade_mask 与日志后继续；关闭时报故障并中止。
 *  5. 上电后第一次离开 SAFE 时，对未找零的轴自动堵转找零(每次上电仅一次)；
 *     拨轮下拨(手动 S2 上)或拨回 SAFE 可取消。
 *  6. 进入 SAFE 时若上膛不在 UP(撒放器无反馈，锁止只按时间推定，不作依据)，
 *     先限速把上膛送回 UP 再清零输出；上膛故障/L 离线/未找零时无法回退。
 *     回退时长由轴按距离计算超时，不再使用固定时限。
 *  7. 上膛仅 R 离线(单侧)：中止流程，L 原地保持；拨回 SAFE 立即单侧低速回退，
 *     其它模式下保持超过 LOADER_SINGLE_HOLD_MAX_MS 自动回退。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DART_FSM_H
#define __DART_FSM_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  整机模式
 */
typedef enum {
    DART_MODE_SAFE = 0,    /* 电机无输出，舵机保持 */
    DART_MODE_MANUAL,      /* 单机构调试 */
    DART_MODE_SEMI_AUTO,   /* 遥控触发单发流程 */
    DART_MODE_AUTO,        /* 预留：裁判驱动 */
} dart_mode_e;

/**
 * @brief  单发步骤
 */
typedef enum {
    SHOT_IDLE = 0,       /* 空闲 */
    SHOT_LOAD_PREP,      /* 撒放器释放、上膛回 UP */
    SHOT_FEED_LOWER,     /* 剪叉降下送镖(第2~4发) */
    SHOT_HOOK_PASS,      /* 上膛下行越过镖 */
    SHOT_HOOK_BACK,      /* 上膛回勾，镖挂上滑块 */
    SHOT_FEED_RAISE,     /* 剪叉升起 */
    SHOT_LOAD_MID,       /* 上膛快速到 MID */
    SHOT_LOAD_DOWN,      /* 上膛慢速到 DOWN */
    SHOT_LOCK,           /* 撒放器锁止 */
    SHOT_LOAD_RETURN,    /* 上膛回 UP */
    SHOT_AIM_TENSION,    /* Yaw 与变力到位(可含视觉) */
    SHOT_ARMED,          /* 待发，等待第二步 */
    SHOT_FIRING,         /* 已释放，等待出膛 */
    SHOT_RESET,          /* 撒放器回锁止 */
    SHOT_ABORTED,        /* 已中止，等待恢复 */
    SHOT_STEP_NUM,       /* 步骤总数 */
} shot_step_e;

/**
 * @brief  储能状态(软件推定)
 */
typedef enum {
    ENERGY_UNKNOWN = 0,  /* 未确认(锁止中止/带锁点动等) */
    ENERGY_RELEASED,     /* 未储能/已释放(上电默认) */
    ENERGY_STORED,       /* 已锁止储能 */
} energy_state_e;

/**
 * @brief  启动单发被拒原因位
 */
typedef enum {
    START_DENY_NOT_ZEROED   = (1UL << 0),  /* 未找零 */
    START_DENY_ENERGY_UNKNOWN = (1UL << 1),/* 储能状态未确认 */
    START_DENY_ENERGY_STORED = (1UL << 2), /* 已储能，只能恢复或人工释放 */
    START_DENY_MAGAZINE     = (1UL << 3),  /* 4 发已打完 */
    START_DENY_FAULT        = (1UL << 4),  /* 存在故障 */
    START_DENY_MOTOR        = (1UL << 5),  /* 电机离线 */
    START_DENY_BUSY         = (1UL << 6),  /* 供弹执行中 */
    START_DENY_FEED_BROKEN  = (1UL << 7),  /* 供弹中途中止，需人工处理 */
    START_DENY_FEED_UNCAL   = (1UL << 8),  /* 本发需供弹但未标定 */
    START_DENY_HOOK_ASK     = (1UL << 9),  /* 测力断且未证实没扣着，看过再拨 */
} start_deny_e;

/**
 * @brief  比赛降级位(本发)
 */
typedef enum {
    DART_DEGRADE_FORCE  = (1U << 0),  /* 力环失败改位置表 */
    DART_DEGRADE_VISION = (1U << 1),  /* 视觉失败改预设角 */
} dart_degrade_e;

/**
 * @brief  人工卸力步骤
 */
typedef enum {
    UNLOAD_IDLE = 0,     /* 未进行 */
    UNLOAD_TENSION,      /* 变力降到卸力预紧位(可选) */
    UNLOAD_CATCH,        /* 上膛快速到 MID(接触点前) */
    UNLOAD_CATCH_SLOW,   /* 上膛慢速到接住位，顶住滑台 */
    UNLOAD_OPEN,         /* 撒放器释放，电机承力 */
    UNLOAD_RETURN,       /* 上膛限速送回 UP */
} unload_step_e;

/**
 * @brief  人工卸力、长按打开撒放器被拒原因位
 */
typedef enum {
    UNLOAD_DENY_NOT_ZEROED = (1UL << 0),  /* 上膛未找零 */
    UNLOAD_DENY_MOTOR      = (1UL << 1),  /* 上膛电机离线 */
    UNLOAD_DENY_FAULT      = (1UL << 2),  /* 上膛/变力故障 */
    UNLOAD_DENY_TENSION    = (1UL << 3),  /* 需降预紧但变力未找零 */
    UNLOAD_DENY_NOT_HOOKED = (1UL << 4),  /* 拉力低，滑台未扣住 */
    OPEN_DENY_HOOKED       = (1UL << 5),  /* 长按打开：拉力高，疑似扣住 */
    OPEN_DENY_FORCE_BAD    = (1UL << 6),  /* 长按打开：测力无效或过期 */
    OPEN_DENY_NOT_UP       = (1UL << 7),  /* 长按打开：上膛未找零或不在 UP */
} unload_deny_e;

/**
 * @brief  状态机对外可读信息
 */
typedef struct {
    dart_mode_e    mode;             /* 当前模式 */
    shot_step_e    step;             /* 当前步骤 */
    shot_step_e    abort_step;       /* 中止后恢复入口 */
    uint32_t       step_tick;        /* 进入当前步骤 ms */
    uint8_t        shot_no;          /* 下一发序号 1~4，5=空 */
    uint8_t        shots_released;   /* 本次上电释放次数 */
    energy_state_e energy;           /* 储能推定 */
    bool           batch_active;     /* 连续上膛(四发骨架) */
    bool           output_enabled;   /* 允许电机输出 */
    uint32_t       last_fire_deny;   /* 最近释放拒绝原因 */
    uint32_t       last_start_deny;  /* 最近启动拒绝原因 */
    uint32_t       manual_release_tick; /* 人工释放首拨 ms */
    bool           manual_release_pending; /* 卸力首拨待确认 */
    bool           retreat_active;   /* SAFE 受控回退中 */
    uint32_t       retreat_tick;     /* 回退开始 ms */
    unload_step_e  unload_step;      /* 人工卸力步骤 */
    uint32_t       unload_tick;      /* 进入当前卸力步骤 ms */
    uint32_t       last_unload_deny; /* 最近卸力拒绝原因 */
    bool           hook_ok;          /* 本次上电已证实滑台没扣着 */
    uint32_t       hook_clear_tick;  /* 拉力低起始 ms */
    bool           hook_ask;         /* 测力断，等看过再拨 */
    uint32_t       hook_ask_tick;    /* 首拨 ms */
    bool           auto_zero_done;   /* 本次上电已自动找零 */
    bool           preset_pending;   /* 变力找零后待去记忆点 */
    bool           yaw_preset_pending; /* Yaw 找零后待去记忆点 */
    uint8_t        drop_shot;        /* 已放行储弹的发序，0=无 */
    uint8_t        manual_feed_act;  /* 手动单测下一动作 */
    uint8_t        degrade_mask;     /* 本发降级位 */
    bool           aim_vision;       /* 本发用视觉精瞄 */
    uint32_t       aim_epoch;        /* 瞄准时的修正 epoch */
} dart_fsm_t;

/* Exported functions --------------------------------------------------------*/
void Dart_Fsm_Init(void);
void Dart_Fsm_Step(uint32_t now);
const dart_fsm_t *Dart_Fsm_Get(void);

#endif /* __DART_FSM_H */
