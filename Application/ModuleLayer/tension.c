/**
 ******************************************************************************
 * @file    tension.c
 * @author  RobotPilots 镖架电控
 * @brief   变力机构实现
 * @version V0.1
 * @date    2026-11-02
 ******************************************************************************
 * @attention
 *  找零仿照 26 国赛：独立速度环(kp1 ki0.1)以固定转速顶向限位，
 *  指令电流与转速满足阈值持续 100ms 判为堵转，零点=堵转点，再移动到 home。
 *  NOTE: 机械曾建议非拨弹板传动尽量不撞限位，已按用户决定保留堵转找零；
 *  如需改人工零点，将 zero_mode 改为 MECH_AXIS_ZERO_MANUAL。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "tension.h"
#include "loadcell.h"
#include "tf_log.h"
#include "dart_motor.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/
static const mech_axis_cfg_t s_tension_cfg = {
    .motor_id            = DART_MOTOR_TENSION,
    .dir_sign            = TENSION_DIR_SIGN,
    .out_max             = DART_3508_OUT_MAX,
    .speed_max           = TENSION_SPEED_MAX,
    .pos_min             = TENSION_POS_MIN,
    .pos_max             = TENSION_POS_MAX,
    .zero_mode           = MECH_AXIS_ZERO_STALL,
    .zero_speed          = TENSION_ZERO_SPEED,
    .zero_out_max        = TENSION_ZERO_OUT_MAX,
    .zero_spd_kp         = TENSION_ZERO_SPD_KP,
    .zero_spd_ki         = TENSION_ZERO_SPD_KI,
    .zero_spd_imax       = TENSION_ZERO_SPD_IMAX,
    .zero_timeout_ms     = TENSION_ZERO_TIMEOUT_MS,
    .home_after_zero     = true,
    .home_pos            = TENSION_ZERO_BACKOFF,
    .arrive_err          = TENSION_ARRIVE_ERR,
    .arrive_speed        = TENSION_ARRIVE_SPEED,
    .arrive_hold_ms      = TENSION_ARRIVE_HOLD_MS,
    .move_timeout_ms     = TENSION_MOVE_TIMEOUT_MS,
    .hold_stall_err      = TENSION_HOLD_STALL_ERR,
    .jog_lead_max        = TENSION_JOG_LEAD_MAX,
    .stall_check_in_move = true,
    .stall_out_min       = TENSION_STALL_OUT_MIN,
    .stall_speed_max     = TENSION_STALL_SPEED_MAX,
    .stall_hold_ms       = STALL_HOLD_MS,
    .hold_on_fault       = false,
    .pos_kp              = TENSION_POS_KP,
    .hold_band           = TENSION_HOLD_BAND,
    .spd_kp              = TENSION_SPD_KP,
    .spd_ki              = TENSION_SPD_KI,
    .spd_imax            = TENSION_SPD_IMAX,
};

/* 每发基准位置 count，下标 0~3 对应第 1~4 发；上电取配置表或 Flash，屏可改 */
static int32_t s_tension_shot_pos[DART_SHOT_MAX] = TENSION_SHOT_POS_TABLE;
static int32_t s_tension_all_pos;   /* 四发整体偏置 count */
static bool    s_preset_set;        /* 预设表被设置过(非占位值) */

static mech_axis_t s_tension_axis;

/* 力闭环运行量 */
static bool     s_force_used;      /* 本发启用了力闭环 */
static bool     s_force_fallback;  /* 本发力环失败已降级 */
static uint8_t  s_force_shot;      /* 本发发序 */
static int32_t  s_force_base;      /* 本发基准位置 count */
static bool     s_small_valid;     /* F小 已记录 */
static float    s_small_n;         /* F小 N */

/* Exported variables --------------------------------------------------------*/
volatile force_cfg_t g_force_cfg;   /* 力闭环配置 */
force_ctrl_t g_force_ctrl;          /* 力环对象 */
force_shot_rec_t g_force_rec;       /* 最近一发记录 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  默认配置(全部来自 dart_config.h，待标定)
 */
static void Tension_Force_Cfg_Default(void)
{
    static const float s_target[DART_SHOT_MAX] = FORCE_SHOT_TARGET_N_TABLE;
    uint8_t i;

    g_force_cfg.mode = FORCE_MODE_DEFAULT;
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        g_force_cfg.target_n[i] = s_target[i];
    }
    g_force_cfg.trim_speed          = FORCE_TRIM_SPEED;
    g_force_cfg.p.tol_n             = FORCE_TOL_N;
    g_force_cfg.p.hold_drift_n      = FORCE_HOLD_DRIFT_N;
    g_force_cfg.p.kp_cnt_per_n      = FORCE_KP_CNT_PER_N;
    g_force_cfg.p.step_max_cnt      = FORCE_STEP_MAX_CNT;
    g_force_cfg.p.trim_max_cnt      = FORCE_TRIM_MAX_CNT;
    g_force_cfg.p.backoff_cnt       = FORCE_BACKOFF_CNT;
    g_force_cfg.p.backoff_max       = FORCE_BACKOFF_MAX;
    g_force_cfg.p.relock_max        = FORCE_RELOCK_MAX;
    g_force_cfg.p.dir_sign          = FORCE_DIR_SIGN;
    g_force_cfg.p.settle_ms         = FORCE_SETTLE_MS;
    g_force_cfg.p.move_settle_ms    = FORCE_MOVE_SETTLE_MS;
    g_force_cfg.p.adjust_timeout_ms = FORCE_ADJUST_TIMEOUT_MS;
    g_force_cfg.p.hold_max_ms       = FORCE_HOLD_MAX_MS;
    g_force_cfg.p.fresh_ms          = FORCE_SAMPLE_FRESH_MS;
    g_force_cfg.p.avg_num           = FORCE_AVG_NUM;
}

/**
 * @brief  力环是否被外部接管(目标被改或轴不在可控状态)
 */
static bool Tension_Force_Overridden(void)
{
    const mech_axis_t *axis = &s_tension_axis;

    if ((axis->status != MECH_AXIS_MOVING) && (axis->status != MECH_AXIS_ARRIVED) &&
        (axis->status != MECH_AXIS_HOLD)) {
        return true;
    }
    return axis->target != (s_force_base + g_force_ctrl.trim);
}

/**
 * @brief  力环周期推进
 */
static void Tension_Force_Step(uint32_t now)
{
    lc_fb_t lfb;
    force_fb_t fb;
    int32_t trim = 0;

    if (!s_force_used || !Force_Ctrl_Is_Active(&g_force_ctrl)) {
        return;
    }
    if (Tension_Force_Overridden()) {
        Force_Ctrl_Abort(&g_force_ctrl, FORCE_ERR_AXIS);
        return;
    }
    Loadcell_Get_Feedback(&lfb);
    fb.valid = (lfb.valid != 0U);
    fb.force_n = lfb.force_n;
    fb.seq = lfb.seq;
    fb.stamp_ms = lfb.stamp_ms;
    if (Force_Ctrl_Step(&g_force_ctrl, &fb, Mech_Axis_Is_Ready(&s_tension_axis), now, &trim)) {
        if (!Mech_Axis_Request_Move(&s_tension_axis, s_force_base + trim, g_force_cfg.trim_speed, now)) {
            Force_Ctrl_Abort(&g_force_ctrl, FORCE_ERR_AXIS);
        }
    }
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  变力机构初始化
 */
void Tension_Init(void)
{
    Mech_Axis_Init(&s_tension_axis, &s_tension_cfg);
    Tension_Force_Cfg_Default();
    Force_Ctrl_Reset(&g_force_ctrl);
    memset(&g_force_rec, 0, sizeof(g_force_rec));
    s_force_used = false;
    s_force_fallback = false;
    s_small_valid = false;
}

/**
 * @brief  周期计算：先算轴，再推进力环(修正下一周期生效)
 * @param  now 当前时刻 ms
 */
void Tension_Step(uint32_t now)
{
    Mech_Axis_Step(&s_tension_axis, now);
    Tension_Force_Step(now);
}

/**
 * @brief  取得变力轴对象
 */
mech_axis_t *Tension_Axis(void)
{
    return &s_tension_axis;
}

/**
 * @brief  请求运动到第 shot_no 发的预紧位置
 * @param  shot_no 发序 1~4
 * @retval false 发序非法或轴不接受
 */
bool Tension_Request_Shot(uint8_t shot_no, uint32_t now)
{
    int32_t base;
    force_param_t p;
    float target_n;

    if ((shot_no == 0U) || (shot_no > DART_SHOT_MAX)) {
        return false;
    }
    /* 每发从基准位重新开始，旧修正不继承 */
    Force_Ctrl_Cancel(&g_force_ctrl);
    s_force_fallback = false;
    base = s_tension_shot_pos[shot_no - 1U] + s_tension_all_pos;
    if (!Mech_Axis_Request_Move(&s_tension_axis, base, 0.0f, now)) {
        s_force_used = false;
        return false;
    }
    s_force_shot = shot_no;
    s_force_base = base;
    s_force_used = (g_force_cfg.mode == 1U);
    if (s_force_used) {
        p = g_force_cfg.p;
        target_n = g_force_cfg.target_n[shot_no - 1U];
        /* 参数非法时锁存 FAULT/PARAM，由单发流程中止并报故障 */
        (void)Force_Ctrl_Start(&g_force_ctrl, &p, target_n, now);
    }
    return true;
}

/**
 * @brief  变力已到位稳定；启用力闭环时还须力就绪
 */
bool Tension_Is_Ready(void)
{
    if (!Mech_Axis_Is_Ready(&s_tension_axis)) {
        return false;
    }
    return !s_force_used || Force_Ctrl_Is_Ready(&g_force_ctrl);
}

/**
 * @brief  发射时变力就绪(保持带)；启用力闭环时还须力就绪
 */
bool Tension_Is_Fire_Ready(void)
{
    if (!Mech_Axis_Is_Ready_Band(&s_tension_axis, TENSION_FIRE_HOLD_ERR, TENSION_FIRE_HOLD_SPEED)) {
        return false;
    }
    return !s_force_used || Force_Ctrl_Is_Ready(&g_force_ctrl);
}

/**
 * @brief  本发力闭环累计修正量
 * @retval 位置修正 count；未启用力闭环时为 0
 */
int32_t Tension_Force_Trim(void)
{
    return s_force_used ? g_force_ctrl.trim : 0;
}

/**
 * @brief  本发力闭环是否失败(单发流程据此中止)
 */
bool Tension_Force_Failed(void)
{
    return s_force_used && (g_force_ctrl.state == FORCE_ST_FAULT);
}

/**
 * @brief  力环失败后降级为位置模式：回到本发基准位，本发不再追力
 * @param  now 当前时刻 ms
 * @retval false 本发未启用力环，或轴不接受运动请求
 * @note   只在比赛降级(DART_DEGRADE_ENABLE)时由单发流程调用；
 *         力环失败原因保留在 g_force_ctrl.err，逐发记录 mode=2。
 */
bool Tension_Force_Fallback(uint32_t now)
{
    if (!s_force_used) {
        return false;
    }
    Force_Ctrl_Cancel(&g_force_ctrl);
    s_force_used = false;
    s_force_fallback = true;
    return Mech_Axis_Request_Move(&s_tension_axis, s_force_base, 0.0f, now);
}

/**
 * @brief  取消力闭环(单发中止时调用)，轴由调用方保持
 */
void Tension_Force_Cancel(void)
{
    Force_Ctrl_Cancel(&g_force_ctrl);
}

/**
 * @brief  上膛前(滑台在前端)记录 F小，只记录不参与判定
 * @note   NOTE: 滑台前端是否等于有效行程终点须机械确认
 */
void Tension_Force_Note_Small(void)
{
    lc_fb_t lfb;

    Loadcell_Get_Feedback(&lfb);
    s_small_valid = (lfb.valid != 0U);
    s_small_n = s_small_valid ? lfb.force_n : 0.0f;
}

/**
 * @brief  释放前冻结力环，生成并记录逐发力记录
 * @param  now 释放时刻 ms
 */
void Tension_Force_Freeze(uint32_t now)
{
    lc_fb_t lfb;
    force_shot_rec_t *rec = &g_force_rec;

    Loadcell_Get_Feedback(&lfb);
    memset(rec, 0, sizeof(*rec));
    rec->shot_no = s_force_shot;
    rec->mode = s_force_used ? 1U : (s_force_fallback ? 2U : 0U);
    rec->state = (uint8_t)g_force_ctrl.state;
    rec->err = (uint8_t)g_force_ctrl.err;
    rec->small_valid = s_small_valid ? 1U : 0U;
    rec->f_small_n = s_small_n;
    rec->end_valid = lfb.valid;
    rec->f_end_n = (lfb.valid != 0U) ? lfb.force_n : 0.0f;
    rec->f1_n = lfb.f1_n;
    rec->f2_n = lfb.f2_n;
    rec->pos = s_tension_axis.pos;
    if (s_force_used) {
        rec->target_n = g_force_ctrl.target_n;
        rec->f0_n = g_force_ctrl.have_f0 ? g_force_ctrl.f0_n : 0.0f;
        rec->trim = g_force_ctrl.trim;
        rec->backoffs = g_force_ctrl.backoffs;
        rec->relocks = g_force_ctrl.relocks;
        if (Force_Ctrl_Is_Ready(&g_force_ctrl)) {
            rec->ready_to_fire_ms = now - g_force_ctrl.ready_ms;
        }
    }
    Force_Ctrl_Freeze(&g_force_ctrl);
    s_small_valid = false;
    /* 力以 0.01N 整数记录；括号内为有效标志，0 表示该值不可信 */
    (void)Log_Printf(LOG_LVL_INFO,
                     "\xE7\xAC\xAC%u\xE5\x8F\x91\xE5\x8A\x9B(0.01N)\xEF\xBC\x9A%s \xE7\x8A\xB6\xE6\x80\x81%u \xE9\x94\x99\xE8\xAF\xAF%u \xE7\x9B\xAE\xE6\xA0\x87%ld \xE4\xB8\x8A\xE8\x86\x9B\xE5\x89\x8D%ld(%u) \xE5\xBE\xAE\xE8\xB0\x83\xE5\x89\x8D%ld "  /* 第%u发力(0.01N)：%s 状态%u 错误%u 目标%ld 上膛前%ld(%u) 微调前%ld  */
                     "\xE9\x87\x8A\xE6\x94\xBE%ld(%u) \xE4\xB8\x80\xE8\xB7\xAF%ld \xE4\xBA\x8C\xE8\xB7\xAF%ld \xE4\xBF\xAE\xE6\xAD\xA3%ld \xE4\xBD\x8D\xE7\xBD\xAE%ld \xE5\x9B\x9E\xE9\x80\x80%u \xE9\x87\x8D\xE8\xB0\x83%u \xE5\xB0\xB1\xE7\xBB\xAA%lums",  /* 释放%ld(%u) 一路%ld 二路%ld 修正%ld 位置%ld 回退%u 重调%u 就绪%lums */
                     rec->shot_no, (rec->mode == 1U) ? "\xE5\x8A\x9B\xE7\x8E\xAF" : (rec->mode == 2U) ? "\xE9\x99\x8D\xE7\xBA\xA7" : "\xE4\xBD\x8D\xE7\xBD\xAE",  /* 力环 | 降级 | 位置 */
                     rec->state, rec->err,
                     (long)(rec->target_n * 100.0f), (long)(rec->f_small_n * 100.0f), rec->small_valid,
                     (long)(rec->f0_n * 100.0f), (long)(rec->f_end_n * 100.0f), rec->end_valid,
                     (long)(rec->f1_n * 100.0f), (long)(rec->f2_n * 100.0f),
                     (long)rec->trim, (long)rec->pos, rec->backoffs, rec->relocks,
                     (unsigned long)rec->ready_to_fire_ms);
}

/**
 * @brief  导出可保存的力闭环配置
 */
void Tension_Get_Force_Cfg(force_cfg_t *cfg)
{
    *cfg = g_force_cfg;
}

/**
 * @brief  读每发基准位置与整体偏置
 * @param  pos     输出：第 1~4 发基准位置 count
 * @param  all_pos 输出：整体偏置 count
 */
void Tension_Get_Shot_Table(int32_t pos[DART_SHOT_MAX], int32_t *all_pos)
{
    uint8_t i;

    for (i = 0U; i < DART_SHOT_MAX; i++) {
        pos[i] = s_tension_shot_pos[i];
    }
    *all_pos = s_tension_all_pos;
}

/**
 * @brief  检查一组基准位置与整体偏置是否都在当前软限位内(不写入)
 * @param  pos     第 1~4 发基准位置 count
 * @param  all_pos 整体偏置 count
 * @retval false 任一发 基准+偏置 越限
 */
bool Tension_Check_Shot_Table(const int32_t pos[DART_SHOT_MAX], int32_t all_pos)
{
    uint8_t i;
    int64_t sum;

    for (i = 0U; i < DART_SHOT_MAX; i++) {
        sum = (int64_t)pos[i] + (int64_t)all_pos;
        if ((sum < (int64_t)s_tension_axis.pos_min) || (sum > (int64_t)s_tension_axis.pos_max)) {
            return false;
        }
    }
    return true;
}

/**
 * @brief  改写每发基准位置与整体偏置(RAM；存 Flash 见 dart_param)
 * @param  pos     第 1~4 发基准位置 count
 * @param  all_pos 整体偏置 count
 * @retval false 任一发 基准+偏置 超出当前软限位，整组不改
 * @note   只改下一次 Tension_Request_Shot 的目标，不会让轴立即运动
 */
bool Tension_Set_Shot_Table(const int32_t pos[DART_SHOT_MAX], int32_t all_pos)
{
    uint8_t i;

    if (!Tension_Check_Shot_Table(pos, all_pos)) {
        return false;
    }
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        s_tension_shot_pos[i] = pos[i];
    }
    s_tension_all_pos = all_pos;
    s_preset_set = true;
    return true;
}

/**
 * @brief  预设表是否被设置过(Flash 载入、串口屏写入或示教)
 * @retval false 仍是配置表占位值
 */
bool Tension_Has_Preset(void)
{
    return s_preset_set;
}

/**
 * @brief  只按位置去第 shot_no 发的基准位(不启动力闭环)
 * @param  shot_no 发序 1~4
 * @retval false 发序非法、预设未设置或轴不接受
 * @note   用于上电找零后自动预紧；单发流程仍走 Tension_Request_Shot
 */
bool Tension_Request_Preset(uint8_t shot_no, uint32_t now)
{
    if ((shot_no == 0U) || (shot_no > DART_SHOT_MAX) || !s_preset_set) {
        return false;
    }
    Force_Ctrl_Cancel(&g_force_ctrl);
    s_force_used = false;
    return Mech_Axis_Request_Move(&s_tension_axis,
                                  s_tension_shot_pos[shot_no - 1U] + s_tension_all_pos, 0.0f, now);
}

/**
 * @brief  把当前位置记为基准(扣除整体偏置，只改 RAM)
 * @param  shot_no 1~4 只记该发；0 四发都记为当前位置
 * @retval tension_teach_e，非 OK 时未改动
 * @note   失能(安全档)也受理：丝杆自锁，编码器仍在线即位置可信。
 *         调用方须保证单发流程空闲；存 Flash 另走保存
 */
tension_teach_e Tension_Teach_Shot(uint8_t shot_no)
{
    int32_t pos[DART_SHOT_MAX];
    int32_t all_pos;
    uint8_t i;
    const mech_axis_t *ax = &s_tension_axis;

    if (shot_no > DART_SHOT_MAX) {
        return TENSION_TEACH_RANGE;
    }
    if (!Dart_Motor_Is_Online(DART_MOTOR_TENSION)) {
        return TENSION_TEACH_OFFLINE;
    }
    if (!ax->zeroed) {
        return TENSION_TEACH_NOT_ZEROED;
    }
    if ((ax->status != MECH_AXIS_HOLD) && (ax->status != MECH_AXIS_ARRIVED) &&
        (ax->status != MECH_AXIS_DISABLED)) {
        return TENSION_TEACH_MOVING;
    }
    Tension_Get_Shot_Table(pos, &all_pos);
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        if ((shot_no == 0U) || (shot_no == (uint8_t)(i + 1U))) {
            pos[i] = ax->pos - all_pos;
        }
    }
    return Tension_Set_Shot_Table(pos, all_pos) ? TENSION_TEACH_OK : TENSION_TEACH_RANGE;
}

/**
 * @brief  载入保存的力闭环配置(调度器启动前)
 */
void Tension_Apply_Force_Cfg(const force_cfg_t *cfg)
{
    g_force_cfg = *cfg;
    if (g_force_cfg.mode > 1U) {
        g_force_cfg.mode = 0U;
    }
}
