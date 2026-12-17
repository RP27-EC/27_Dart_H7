/**
 * @file    fakes.h
 * @brief   host_check 假模块的可控状态，供 check_fsm.c 设置场景
 */
#ifndef __HOST_FAKES_H
#define __HOST_FAKES_H

#include <string.h>
#include "dart_fsm.h"
#include "rc_cmd.h"
#include "fault.h"
#include "fire_gate.h"
#include "loader.h"
#include "tension.h"
#include "yaw.h"
#include "trigger.h"
#include "feeder.h"
#include "tf_log.h"
#include "dart_tune.h"
#include "loadcell.h"

extern rc_cmd_t        g_rc;
extern mech_axis_t     g_loader_axis;
extern int             g_loader_pos;
extern int             g_loader_target;
extern float           g_loader_last_speed;
extern bool            g_auto_arrive;
extern trigger_state_e g_trigger;
extern bool            g_trigger_lock_instant;
extern bool            g_motor_online;
extern bool            g_single_side;
extern uint32_t        g_single_side_tick;
extern uint32_t        g_fault_mask;
extern int             g_trigger_release_cnt;
extern int             g_trigger_lock_cnt;     /* 撒放器锁止动作次数 */
extern int             g_zero_req_cnt[3];      /* 上膛/变力/Yaw 找零请求次数 */
extern int             g_link_sync_cnt;        /* 2.4G 出镖同步次数 */
extern uint8_t         g_link_sync_shot;       /* 最近同步的发序 */
extern int             g_shot_inc_cnt;         /* 累计计数 +1 次数 */
extern bool            g_force_failed;         /* 力闭环失败 */
extern int             g_force_cancel_cnt;     /* 力环取消次数 */
extern int             g_force_freeze_cnt;     /* 力环冻结次数 */
extern int             g_force_small_cnt;      /* F小 记录次数 */
extern bool            g_feeder_instant;       /* 供弹动作立即完成 */
extern feeder_status_e g_feeder;               /* 供弹状态 */
extern int             g_feeder_act_cnt[FEEDER_ACT_NUM]; /* 各动作请求次数 */
extern int             g_force_fallback_cnt;   /* 力环降级次数 */
extern int             g_yaw_req_cnt;          /* Yaw 每发请求次数 */
extern bool            g_aim_wanted;           /* 本发需要视觉 */
extern yaw_aim_e       g_aim_state;            /* 精瞄状态 */
extern uint32_t        g_aim_epoch;            /* 修正 epoch */
#define STEP_LOG_MAX   (64)
extern shot_step_e     g_step_log[STEP_LOG_MAX]; /* 步骤切换序列 */
extern int             g_step_log_n;           /* 序列长度 */
extern int             g_park_log_n;           /* 收机日志条数 */
extern int32_t         g_park_last;            /* 最近收机日志 arg */
extern bool            g_preset_valid;         /* 变力预设表已设置 */
extern int             g_yaw_preset_n;         /* Yaw 去记忆点请求次数 */
extern uint8_t         g_yaw_preset_shot;      /* Yaw 最近请求的发序 */
extern int             g_preset_req_n;         /* 去记忆点请求次数 */
extern uint8_t         g_preset_last_shot;     /* 最近请求的发序 */
extern int             g_preset_log_n;         /* 去记忆点日志条数 */
extern int32_t         g_preset_log_last;      /* 最近日志 arg */

extern bool            g_force_ch2_dead;       /* 只断第 2 路 */
extern bool            g_force_valid;          /* 测力反馈有效 */
extern float           g_force_diff_n;         /* 两路差 N，非 0 时按差超限判无效 */
extern float           g_force_n;              /* 反馈力 N */
extern uint32_t        g_force_stamp;          /* 样本时刻 ms */

void Fakes_Reset(void);

#endif
