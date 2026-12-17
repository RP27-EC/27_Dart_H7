/**
 * @file    fakes.c
 * @brief   host_check 假模块：替代 dart_fsm.c 依赖的机构/设备/协议接口
 * @note    只模拟状态机判断所需的最小行为，不模拟物理过程与时序。
 *          位置用 loader_pos_e 粗粒度表示；g_auto_arrive=true 时请求的目标立即到位。
 */
#include "fakes.h"

/* ---------- 可控假状态 ---------- */
rc_cmd_t       g_rc;
mech_axis_t    g_loader_axis;
mech_axis_t    g_tension_axis;
mech_axis_t    g_yaw_axis;
int            g_loader_pos = LOADER_AT_UP;      /* 当前位置 */
int            g_loader_target = LOADER_AT_UP;   /* 请求目标 */
float          g_loader_last_speed = 0.0f;       /* 最近请求限速 */
bool           g_auto_arrive = true;             /* 目标立即到位 */
trigger_state_e g_trigger = TRIGGER_LOCKED;
bool           g_trigger_lock_instant = true;    /* 锁止立即完成 */
bool           g_motor_online = true;
bool           g_single_side = false;            /* 上膛仅 R 离线 */
uint32_t       g_single_side_tick = 0U;
uint32_t       g_fault_mask = 0U;
feeder_status_e g_feeder = FEEDER_IDLE;
int            g_trigger_release_cnt = 0;        /* 撒放器释放请求次数 */
int            g_trigger_lock_cnt = 0;           /* 撒放器锁止动作次数 */
int            g_zero_req_cnt[3];
int            g_link_sync_cnt = 0;
uint8_t        g_link_sync_shot = 0U;
int            g_shot_inc_cnt = 0;              /* 累计计数 +1 次数 */
bool           g_force_failed = false;          /* 力闭环失败 */
int            g_force_cancel_cnt = 0;
int            g_force_freeze_cnt = 0;
int            g_force_small_cnt = 0;
bool           g_feeder_instant = true;         /* 供弹动作立即完成 */
int            g_feeder_act_cnt[FEEDER_ACT_NUM]; /* 各供弹动作请求次数 */
int            g_force_fallback_cnt = 0;        /* 力环降级次数 */
int            g_yaw_req_cnt = 0;               /* Yaw 每发请求次数 */
bool           g_aim_wanted = false;            /* 本发需要视觉 */
yaw_aim_e      g_aim_state = YAW_AIM_IDLE;      /* 精瞄状态 */
uint32_t       g_aim_epoch = 0U;                /* 修正 epoch */
shot_step_e    g_step_log[STEP_LOG_MAX];        /* 步骤切换序列 */
int            g_step_log_n = 0;                /* 序列长度 */
int            g_park_log_n = 0;                /* 收机日志条数 */
int32_t        g_park_last = -1;                /* 最近收机日志 arg */
bool           g_preset_valid = false;          /* 变力预设表已设置 */
int            g_yaw_preset_n = 0;              /* Yaw 去记忆点请求次数 */
uint8_t        g_yaw_preset_shot = 0U;          /* Yaw 最近请求的发序 */
int            g_preset_req_n = 0;              /* 去记忆点请求次数 */
uint8_t        g_preset_last_shot = 0U;         /* 最近请求的发序 */
int            g_preset_log_n = 0;              /* 去记忆点日志条数 */
int32_t        g_preset_log_last = -1;          /* 最近日志 arg */
float          g_force_diff_n = 0.0f;           /* 两路差 N，非 0 时按差超限判无效 */
bool           g_force_ch2_dead = false;        /* 只断第 2 路 */
bool           g_force_valid = true;            /* 测力反馈有效 */
float          g_force_n = 50.0f;               /* 反馈力 N，默认滑台在顶未扣住 */
uint32_t       g_force_stamp = 0U;              /* 样本时刻 ms */

/* 调参接口截断参数时要读配置限幅与找零方向 */
static const mech_axis_cfg_t s_fake_loader_cfg = { .out_max = 16000.0f, .speed_max = 7500.0f, .zero_speed = -1000.0f };
static const mech_axis_cfg_t s_fake_tension_cfg = { .out_max = 16000.0f, .speed_max = 6000.0f, .zero_speed = -1500.0f };
static const mech_axis_cfg_t s_fake_yaw_cfg = { .out_max = 9000.0f, .speed_max = 8000.0f, .zero_speed = -2500.0f };

void Fakes_Reset(void)
{
    memset(&g_rc, 0, sizeof(g_rc));
    memset(&g_loader_axis, 0, sizeof(g_loader_axis));
    memset(&g_tension_axis, 0, sizeof(g_tension_axis));
    memset(&g_yaw_axis, 0, sizeof(g_yaw_axis));
    g_loader_axis.cfg = &s_fake_loader_cfg;
    g_tension_axis.cfg = &s_fake_tension_cfg;
    g_yaw_axis.cfg = &s_fake_yaw_cfg;
    g_loader_axis.zeroed = true;
    g_tension_axis.zeroed = true;
    g_yaw_axis.zeroed = true;
    g_loader_axis.status = MECH_AXIS_DISABLED;
    g_tension_axis.status = MECH_AXIS_DISABLED;
    g_yaw_axis.status = MECH_AXIS_DISABLED;
    g_loader_pos = LOADER_AT_UP;
    g_loader_target = LOADER_AT_UP;
    g_loader_last_speed = 0.0f;
    g_auto_arrive = true;
    g_trigger = TRIGGER_LOCKED;
    g_trigger_lock_instant = true;
    g_motor_online = true;
    g_single_side = false;
    g_single_side_tick = 0U;
    g_fault_mask = 0U;
    g_feeder = FEEDER_IDLE;
    g_trigger_release_cnt = 0;
    g_trigger_lock_cnt = 0;
    memset(g_zero_req_cnt, 0, sizeof(g_zero_req_cnt));
    g_link_sync_cnt = 0;
    g_link_sync_shot = 0U;
    g_shot_inc_cnt = 0;
    g_force_failed = false;
    g_force_cancel_cnt = 0;
    g_force_freeze_cnt = 0;
    g_force_small_cnt = 0;
    g_feeder_instant = true;
    memset(g_feeder_act_cnt, 0, sizeof(g_feeder_act_cnt));
    g_force_fallback_cnt = 0;
    g_yaw_req_cnt = 0;
    g_aim_wanted = false;
    g_aim_state = YAW_AIM_IDLE;
    g_aim_epoch = 0U;
    g_step_log_n = 0;
    g_park_log_n = 0;
    g_park_last = -1;
    g_preset_valid = false;
    g_yaw_preset_n = 0;
    g_yaw_preset_shot = 0U;
    g_preset_req_n = 0;
    g_preset_last_shot = 0U;
    g_preset_log_n = 0;
    g_preset_log_last = -1;
    g_force_valid = true;
    g_force_ch2_dead = false;
    g_force_diff_n = 0.0f;
    g_force_n = 50.0f;
    g_force_stamp = 0U;
}

/* ---------- 测力 ---------- */
void Loadcell_Get_Feedback(lc_fb_t *fb)
{
    memset(fb, 0, sizeof(*fb));
    fb->valid = g_force_valid ? 1U : 0U;
    fb->reason = g_force_valid ? (uint8_t)LC_FB_OK : (uint8_t)LC_FB_CH1_BAD;
    fb->force_n = g_force_n;
    fb->f1_n = g_force_n + 0.5f * g_force_diff_n;
    fb->f2_n = g_force_n - 0.5f * g_force_diff_n;
    if (g_force_valid && g_force_ch2_dead) {
        fb->valid = 0U;
        fb->reason = (uint8_t)LC_FB_CH2_BAD;
        fb->force_n = 0.0f;
    } else if (g_force_valid && (g_force_diff_n != 0.0f)) {
        fb->valid = 0U;
        fb->reason = (uint8_t)LC_FB_MISMATCH;
        fb->force_n = 0.0f;
    }
    fb->stamp_ms = g_force_stamp;
}

/* g_force_valid=false 表示两路都断 */
bool Loadcell_Get(uint8_t ch, loadcell_sample_t *sample)
{
    memset(sample, 0, sizeof(*sample));
    sample->force_n = g_force_n + ((ch == 0U) ? 0.5f : -0.5f) * g_force_diff_n;
    sample->stamp_ms = g_force_stamp;
    sample->valid = g_force_valid && !((ch == 1U) && g_force_ch2_dead);
    return sample->valid;
}

/* ---------- 遥控 ---------- */
const rc_cmd_t *Rc_Cmd_Get(void) { return &g_rc; }

/* ---------- 电机 ---------- */
bool Dart_Motor_Is_Online(dart_motor_id_e id) { (void)id; return g_motor_online; }
bool Dart_Motor_All_Online(void) { return g_motor_online; }

/* ---------- 通用轴 ---------- */
static bool Axis_Can_Move(const mech_axis_t *axis)
{
    return axis->zeroed && (axis->status != MECH_AXIS_DISABLED) &&
           (axis->status != MECH_AXIS_FAULT) && (axis->status != MECH_AXIS_ZEROING);
}
void Mech_Axis_Enable(mech_axis_t *axis) { if (axis->status == MECH_AXIS_DISABLED) axis->status = MECH_AXIS_HOLD; }
void Mech_Axis_Disable(mech_axis_t *axis) { if (axis->status != MECH_AXIS_FAULT) axis->status = MECH_AXIS_DISABLED; }
void Mech_Axis_Clear_Fault(mech_axis_t *axis) { if (axis->status == MECH_AXIS_FAULT) axis->status = MECH_AXIS_DISABLED; }
bool Mech_Axis_Recover_Hold(mech_axis_t *axis)
{
    if ((axis->status != MECH_AXIS_FAULT) || (axis->err == MECH_AXIS_ERR_OFFLINE) || !axis->zeroed) return false;
    axis->err = MECH_AXIS_ERR_NONE;
    axis->status = MECH_AXIS_HOLD;
    return true;
}
void Mech_Axis_Hold(mech_axis_t *axis)
{
    if ((axis->status == MECH_AXIS_DISABLED) || (axis->status == MECH_AXIS_FAULT)) return;
    axis->status = MECH_AXIS_HOLD;
    if (axis == &g_loader_axis) g_loader_target = g_loader_pos;
}
bool Mech_Axis_Request_Zero(mech_axis_t *axis, uint32_t now)
{
    (void)now;
    if ((axis->status == MECH_AXIS_DISABLED) || (axis->status == MECH_AXIS_FAULT)) return false;
    g_zero_req_cnt[(axis == &g_loader_axis) ? 0 : ((axis == &g_tension_axis) ? 1 : 2)]++;
    axis->status = MECH_AXIS_ZEROING;
    return true;
}
void Mech_Axis_Jog(mech_axis_t *axis, int32_t delta) { (void)axis; (void)delta; }
bool Mech_Axis_Tune_Speed(mech_axis_t *axis, float speed_rpm, float out_max)
{
    (void)out_max;
    if ((axis->status == MECH_AXIS_DISABLED) || (axis->status == MECH_AXIS_FAULT) ||
        (axis->status == MECH_AXIS_ZEROING)) return false;
    axis->tune_speed = speed_rpm;
    axis->status = MECH_AXIS_TUNE_SPEED;
    return true;
}
bool Mech_Axis_Is_Ready(const mech_axis_t *axis) { return axis->zeroed && g_auto_arrive; }
bool Mech_Axis_Request_Move(mech_axis_t *axis, int32_t target, float speed_limit, uint32_t now)
{
    (void)now;
    if (!Axis_Can_Move(axis)) return false;
    axis->status = MECH_AXIS_MOVING;
    axis->target = target;
    if (axis == &g_loader_axis) {
        g_loader_last_speed = speed_limit;
        g_loader_target = (target == LOADER_POS_UP) ? LOADER_AT_UP :
                          (target == LOADER_POS_MID) ? LOADER_AT_MID : LOADER_AT_DOWN;
    }
    return true;
}

bool Mech_Axis_Request_Home(mech_axis_t *axis, uint32_t now)
{
    return Mech_Axis_Request_Move(axis, axis->home_pos, 0.0f, now);
}

/* ---------- 上膛 ---------- */
mech_axis_t *Loader_Axis(void) { return &g_loader_axis; }
bool Loader_Request_Pos(loader_pos_e pos, uint32_t now)
{
    static const int32_t pos_tab[] = { LOADER_POS_UP, LOADER_POS_MID, LOADER_POS_DOWN, LOADER_POS_CATCH,
                                       LOADER_POS_HOOK_PASS, LOADER_POS_HOOK_BACK };
    static const float spd_tab[] = { LOADER_SPEED_FAST, LOADER_SPEED_FAST, LOADER_SPEED_PULL, LOADER_SPEED_SLOW,
                                     LOADER_SPEED_HOOK, LOADER_SPEED_HOOK };
    if (!Mech_Axis_Request_Move(&g_loader_axis, pos_tab[pos], spd_tab[pos], now)) return false;
    g_loader_target = (int)pos;   /* 按预设编号记录，CATCH 与 DOWN 数值相同也能区分 */
    return true;
}
bool Loader_Is_At(loader_pos_e pos) { return g_loader_axis.zeroed && (g_loader_pos == (int)pos); }
bool Loader_Is_Single_Side(void) { return g_single_side; }
uint32_t Loader_Single_Side_Tick(void) { return g_single_side_tick; }
bool Loader_Is_Ready_At(loader_pos_e pos)
{
    if (g_auto_arrive && (g_loader_target == (int)pos) &&
        ((g_loader_axis.status == MECH_AXIS_MOVING) || (g_loader_axis.status == MECH_AXIS_ARRIVED))) {
        g_loader_pos = (int)pos;
        g_loader_axis.status = MECH_AXIS_ARRIVED;
    }
    return (g_loader_axis.status == MECH_AXIS_ARRIVED) && (g_loader_pos == (int)pos) &&
           (g_loader_target == (int)pos);
}

/* ---------- 变力 / Yaw ---------- */
mech_axis_t *Tension_Axis(void) { return &g_tension_axis; }
bool Tension_Request_Shot(uint8_t shot_no, uint32_t now) { (void)shot_no; (void)now; return g_tension_axis.zeroed; }
bool Tension_Has_Preset(void) { return g_preset_valid; }
bool Tension_Request_Preset(uint8_t shot_no, uint32_t now)
{
    (void)now;
    if (!g_tension_axis.zeroed || !g_preset_valid) return false;
    g_preset_req_n++;
    g_preset_last_shot = shot_no;
    g_tension_axis.status = MECH_AXIS_MOVING;
    return true;
}
bool Tension_Is_Ready(void) { return g_auto_arrive && !g_force_failed; }
bool Tension_Force_Failed(void) { return g_force_failed; }
void Tension_Force_Cancel(void) { g_force_cancel_cnt++; }
bool Tension_Force_Fallback(uint32_t now) { (void)now; g_force_fallback_cnt++; g_force_failed = false; return true; }
void Tension_Force_Freeze(uint32_t now) { (void)now; g_force_freeze_cnt++; }
void Tension_Force_Note_Small(void) { g_force_small_cnt++; }
mech_axis_t *Yaw_Axis(void) { return &g_yaw_axis; }
bool Yaw_Request_Shot(uint8_t shot_no, uint32_t now) { (void)shot_no; (void)now; g_yaw_req_cnt++; return g_yaw_axis.zeroed; }
bool Yaw_Request_Preset(uint8_t shot_no, uint32_t now)
{
    (void)now;
    if (!g_yaw_axis.zeroed || !g_preset_valid) return false;
    g_yaw_preset_n++;
    g_yaw_preset_shot = shot_no;
    g_yaw_axis.status = MECH_AXIS_MOVING;
    return true;
}
bool Yaw_Aim_Wanted(void) { return g_aim_wanted; }
bool Yaw_Aim_Start(uint32_t now) { (void)now; g_aim_state = YAW_AIM_RUN; return true; }
void Yaw_Aim_Cancel(void) { g_aim_state = YAW_AIM_IDLE; }
yaw_aim_e Yaw_Aim_Get(void) { return g_aim_state; }
uint32_t Yaw_Aim_Epoch(void) { return g_aim_epoch; }
bool Yaw_Is_Ready(void) { return g_auto_arrive; }
void Yaw_Jog_Mm(float delta_mm) { (void)delta_mm; }

/* ---------- 撒放器 ---------- */
trigger_state_e Trigger_Get_State(void) { return g_trigger; }
void Trigger_Request_Lock(uint32_t now)
{
    (void)now;
    if ((g_trigger == TRIGGER_LOCKED) || (g_trigger == TRIGGER_LOCKING)) return;
    g_trigger_lock_cnt++;
    g_trigger = g_trigger_lock_instant ? TRIGGER_LOCKED : TRIGGER_LOCKING;
}
void Trigger_Request_Release(uint32_t now)
{
    (void)now;
    if ((g_trigger == TRIGGER_RELEASED) || (g_trigger == TRIGGER_RELEASING)) return;
    g_trigger = TRIGGER_RELEASED;
    g_trigger_release_cnt++;
    if (g_force_n >= HOOK_FORCE_MIN_N) {
        g_force_n = 50.0f;  /* 模拟释放后拉力回落 */
    }
}

/* ---------- 供弹 ---------- */
void Feeder_Ack(void) { if ((g_feeder == FEEDER_DONE) || (g_feeder == FEEDER_ABORTED)) g_feeder = FEEDER_IDLE; }
bool Feeder_Request(feeder_act_e act, uint32_t now)
{
    (void)now;
    if ((act >= FEEDER_ACT_NUM) || (g_feeder != FEEDER_IDLE)) return false;
    g_feeder_act_cnt[act]++;
    g_feeder = g_feeder_instant ? FEEDER_DONE : FEEDER_RUNNING;
    return true;
}
/* 与 feeder.c 相同的发序规则 */
bool Feeder_Shot_Needs_Feed(uint8_t shot_no) { return (shot_no >= 2U) && (shot_no <= DART_SHOT_MAX); }
bool Feeder_Shot_Needs_Drop(uint8_t shot_no)
{
    return (shot_no >= (uint8_t)(1U + DART_FEED_SLOT_PRELOAD)) && (shot_no < DART_SHOT_MAX);
}
bool Feeder_Request_Home(uint32_t now)
{
    (void)now;
    if (g_feeder == FEEDER_RUNNING) return false;
    g_feeder = FEEDER_IDLE;
    return true;
}
void Feeder_Abort(void) { if (g_feeder == FEEDER_RUNNING) g_feeder = FEEDER_ABORTED; }
feeder_status_e Feeder_Get_Status(void) { return g_feeder; }

/* ---------- 故障 / 许可 / 日志 ---------- */
void Fault_Set(fault_code_e code) { g_fault_mask |= (1UL << code); }
void Fault_Clear_Latched(void) { g_fault_mask &= ~FAULT_LATCHED_MASK; }
uint32_t Fault_Get_Mask(void) { return g_fault_mask; }
fire_gate_result_t Fire_Gate_Check(bool mode_ok, bool confirm_ok)
{
    fire_gate_result_t r;
    r.allow = mode_ok && confirm_ok;
    r.deny_mask = r.allow ? 0U : 1U;
    return r;
}
bool Log_Event(log_event_e code, int32_t arg)
{
    if (code == LOG_EVT_PARK) {
        g_park_log_n++;
        g_park_last = arg;
    }
    if (code == LOG_EVT_PRESET) {
        g_preset_log_n++;
        g_preset_log_last = arg;
    }
    /* 记录步骤切换序列，供流程顺序检查 */
    if ((code == LOG_EVT_SHOT_STEP) && (g_step_log_n < STEP_LOG_MAX)) {
        g_step_log[g_step_log_n++] = (shot_step_e)arg;
    }
    return false;
}

force_ctrl_t g_force_ctrl;
bool Log_Write(log_level_e level, const char *file, int line, const char *fmt, ...)
{
    (void)level;
    (void)file;
    (void)line;
    (void)fmt;
    return false;
}

/* ---------- 2.4G ---------- */
void Link24g_Notify_Shot(uint8_t shot_no) { g_link_sync_cnt++; g_link_sync_shot = shot_no; }
void Dart_Param_Shot_Inc(void) { g_shot_inc_cnt++; }
