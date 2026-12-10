/**
 ******************************************************************************
 * @file    dart_tune.c
 * @author  RobotPilots 镖架电控
 * @brief   调参接口实现：命令字、点动/往返任务、在线参数截断下发
 * @version V0.4
 * @date    2026-12-10
 ******************************************************************************
 * @attention
 *  1. 由 dart_fsm.c 每控制周期调用 Dart_Tune_Run；非手动模式传 manual_mode=false，
 *     此时只下发参数并拒绝命令，已接管则退出。
 *  2. 只调用 Mech_Axis_* 接口，不直接写电机；输出仍由各机构 Step 计算。
 *  3. 退出(Dart_Tune_Stop)只在接管中执行一次，不会打断随后状态机发起的回退。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "dart_tune.h"
#include "loader.h"
#include "tension.h"
#include "yaw.h"

/* Private macro -------------------------------------------------------------*/
#define TUNE_PAR_DEFAULT(PFX, SPMAX) {                  \
    .pos_kp          = PFX##_POS_KP,                    \
    .spd_kp          = PFX##_SPD_KP,                    \
    .spd_ki          = PFX##_SPD_KI,                    \
    .spd_imax        = PFX##_SPD_IMAX,                  \
    .arrive_err      = PFX##_ARRIVE_ERR,                \
    .arrive_speed    = PFX##_ARRIVE_SPEED,              \
    .arrive_hold_ms  = PFX##_ARRIVE_HOLD_MS,            \
    .zero_speed      = PFX##_ZERO_SPEED,                \
    .zero_out_max    = PFX##_ZERO_OUT_MAX,              \
    .zero_kp         = PFX##_ZERO_SPD_KP,               \
    .zero_ki         = PFX##_ZERO_SPD_KI,               \
    .zero_imax       = PFX##_ZERO_SPD_IMAX,             \
    .stall_out_min   = PFX##_STALL_OUT_MIN,             \
    .stall_speed_max = PFX##_STALL_SPEED_MAX,           \
    .speed_max       = SPMAX,                           \
}

/* Exported variables --------------------------------------------------------*/
/* 调试器写入的调参控制块；固件写只读字段并清零 cmd */
volatile dart_tune_t g_dart_tune = {
    .enable = 0U,
    .axis = TUNE_AXIS_YAW,
    .cmd = TUNE_CMD_NONE,
    .goto_pos = 0,
    .move_rpm = 0.0f,
    .jog_rpm = 0.0f,
    .jog_out_max = 3000.0f,
    .jog_ms = 500U,
    .pp_a = 0,
    .pp_b = 0,
    .pp_dwell_ms = 500U,
    .par = {
        TUNE_PAR_DEFAULT(LOADER, LOADER_SPEED_FAST),
        TUNE_PAR_DEFAULT(TENSION, TENSION_SPEED_MAX),
        TUNE_PAR_DEFAULT(YAW, YAW_SPEED_MAX),
    },
};

/* Private variables ---------------------------------------------------------*/
#if DART_TUNE_ENABLE
static uint32_t s_job_tick;      /* 点动起始 / 往返到端点时刻 ms */
static bool     s_pp_arrived;    /* 往返：已记录本端到位 */

/* 宏默认值，用于统计未写回的字段 */
static const tune_axis_par_t s_par_default[TUNE_AXIS_NUM] = {
    TUNE_PAR_DEFAULT(LOADER, LOADER_SPEED_FAST),
    TUNE_PAR_DEFAULT(TENSION, TENSION_SPEED_MAX),
    TUNE_PAR_DEFAULT(YAW, YAW_SPEED_MAX),
};

/* 各轴最高转速可调上限 rpm，只开放变力提速 */
static const float s_speed_hard_max[TUNE_AXIS_NUM] = {
    LOADER_SPEED_HARD_MAX, TENSION_SPEED_HARD_MAX, YAW_SPEED_HARD_MAX,
};

/* Private functions ---------------------------------------------------------*/
static mech_axis_t *Tune_Axis(uint8_t axis)
{
    switch (axis) {
        case TUNE_AXIS_LOADER:
            return Loader_Axis();
        case TUNE_AXIS_TENSION:
            return Tension_Axis();
        case TUNE_AXIS_YAW:
            return Yaw_Axis();
        default:
            return NULL;
    }
}

/**
 * @brief  截断到 [lo, hi]，越界(含 NaN)计数
 */
static float Tune_Clamp(float v, float lo, float hi)
{
    if (!(v >= lo)) {
        g_dart_tune.par_clamped++;
        return lo;
    }
    if (v > hi) {
        g_dart_tune.par_clamped++;
        return hi;
    }
    return v;
}

/**
 * @brief  截断一轴参数并写回 g_dart_tune，再写入轴对象
 * @note   找零转速只能改大小，方向固定为配置方向，防止反向找零
 */
static void Tune_Apply_Par(volatile tune_axis_par_t *p, mech_axis_t *axis, float speed_hard)
{
    const mech_axis_cfg_t *cfg = axis->cfg;
    float sign = (cfg->zero_speed >= 0.0f) ? 1.0f : -1.0f;
    float zs = p->zero_speed;
    uint32_t hold = p->arrive_hold_ms;

    p->pos_kp = Tune_Clamp(p->pos_kp, 0.0f, 5.0f);
    p->spd_kp = Tune_Clamp(p->spd_kp, 0.0f, 100.0f);
    p->spd_ki = Tune_Clamp(p->spd_ki, 0.0f, 10.0f);
    p->spd_imax = Tune_Clamp(p->spd_imax, 0.0f, 100000.0f);
    p->arrive_err = Tune_Clamp(p->arrive_err, 1.0f, 200000.0f);
    p->arrive_speed = Tune_Clamp(p->arrive_speed, 1.0f, 2000.0f);
    if (hold > 5000U) {
        hold = 5000U;
        g_dart_tune.par_clamped++;
    }
    p->arrive_hold_ms = hold;
    if ((zs * sign) < 0.0f) {
        zs = -zs;
        g_dart_tune.par_clamped++;
    }
    p->zero_speed = sign * Tune_Clamp(zs * sign, 50.0f, 3000.0f);
    p->zero_out_max = Tune_Clamp(p->zero_out_max, 0.0f, cfg->out_max);
    p->zero_kp = Tune_Clamp(p->zero_kp, 0.0f, 20.0f);
    p->zero_ki = Tune_Clamp(p->zero_ki, 0.0f, 5.0f);
    p->zero_imax = Tune_Clamp(p->zero_imax, 0.0f, 100000.0f);
    p->stall_out_min = Tune_Clamp(p->stall_out_min, 0.0f, cfg->out_max);
    p->stall_speed_max = Tune_Clamp(p->stall_speed_max, 0.0f, 500.0f);
    p->speed_max = Tune_Clamp(p->speed_max, 100.0f, speed_hard);

    axis->pos_pid.kp = p->pos_kp;
    axis->spd_pid.kp = p->spd_kp;
    axis->spd_pid.ki = p->spd_ki;
    axis->spd_pid.integral_max = p->spd_imax;
    axis->arrive_err = p->arrive_err;
    axis->arrive_speed = p->arrive_speed;
    axis->arrive_hold_ms = p->arrive_hold_ms;
    axis->zero_speed = p->zero_speed;
    axis->zero_out_max = p->zero_out_max;
    axis->zero_pid.kp = p->zero_kp;
    axis->zero_pid.ki = p->zero_ki;
    axis->zero_pid.integral_max = p->zero_imax;
    axis->stall_out_min = p->stall_out_min;
    axis->stall_speed_max = p->stall_speed_max;
    axis->speed_max = p->speed_max;
}

/**
 * @brief  统计一轴在线参数与宏默认值不同的字段数
 * @note   截断之后调用；非 0 表示调参结果还没写回 dart_config.h
 */
static uint8_t Tune_Par_Dirty(const volatile tune_axis_par_t *p, const tune_axis_par_t *d)
{
    uint8_t n = 0U;

    n += (p->pos_kp != d->pos_kp) ? 1U : 0U;
    n += (p->spd_kp != d->spd_kp) ? 1U : 0U;
    n += (p->spd_ki != d->spd_ki) ? 1U : 0U;
    n += (p->spd_imax != d->spd_imax) ? 1U : 0U;
    n += (p->arrive_err != d->arrive_err) ? 1U : 0U;
    n += (p->arrive_speed != d->arrive_speed) ? 1U : 0U;
    n += (p->arrive_hold_ms != d->arrive_hold_ms) ? 1U : 0U;
    n += (p->zero_speed != d->zero_speed) ? 1U : 0U;
    n += (p->zero_out_max != d->zero_out_max) ? 1U : 0U;
    n += (p->zero_kp != d->zero_kp) ? 1U : 0U;
    n += (p->zero_ki != d->zero_ki) ? 1U : 0U;
    n += (p->zero_imax != d->zero_imax) ? 1U : 0U;
    n += (p->stall_out_min != d->stall_out_min) ? 1U : 0U;
    n += (p->stall_speed_max != d->stall_speed_max) ? 1U : 0U;
    n += (p->speed_max != d->speed_max) ? 1U : 0U;
    return n;
}

/**
 * @brief  结束点动/往返任务：任务轴原地保持
 */
static void Tune_Job_End(void)
{
    mech_axis_t *axis;

    if (g_dart_tune.job != TUNE_CMD_NONE) {
        axis = Tune_Axis(g_dart_tune.job_axis);
        if (axis != NULL) {
            Mech_Axis_Hold(axis);
        }
    }
    g_dart_tune.job = TUNE_CMD_NONE;
}

/**
 * @brief  确保轴可接收命令：DISABLED(被 RELEASE)时恢复原地保持
 */
static void Tune_Wake(mech_axis_t *axis)
{
    if (axis->status == MECH_AXIS_DISABLED) {
        Mech_Axis_Enable(axis);
    }
}

/**
 * @brief  执行一条命令
 * @retval 拒绝原因，0 表示已执行
 */
static uint32_t Tune_Exec(uint8_t cmd, mech_axis_t *axis, bool is_loader, uint32_t now)
{
    const mech_axis_cfg_t *cfg = axis->cfg;
    float rpm;
    int32_t a;
    int32_t b;

    switch (cmd) {
        case TUNE_CMD_ZERO:
            Tune_Wake(axis);
            return Mech_Axis_Request_Zero(axis, now) ? 0U : TUNE_DENY_REJECT;

        case TUNE_CMD_GOTO:
            if (!axis->zeroed) {
                return TUNE_DENY_NOT_ZEROED;
            }
            if ((g_dart_tune.goto_pos < axis->pos_min) || (g_dart_tune.goto_pos > axis->pos_max)) {
                return TUNE_DENY_RANGE;
            }
            rpm = g_dart_tune.move_rpm;
            if (is_loader && (g_dart_tune.goto_pos > LOADER_POS_MID)) {
                /* 越过 MID 即拉簧：默认慢速，试提速时不超调参上限 */
                if (rpm <= 0.0f) {
                    rpm = LOADER_SPEED_SLOW;
                } else if (rpm > LOADER_TUNE_SLOW_MAX) {
                    rpm = LOADER_TUNE_SLOW_MAX;
                }
            }
            Tune_Wake(axis);
            return Mech_Axis_Request_Move(axis, g_dart_tune.goto_pos, rpm, now) ? 0U : TUNE_DENY_REJECT;

        case TUNE_CMD_STOP:
            Tune_Wake(axis);
            Mech_Axis_Hold(axis);
            return 0U;

        case TUNE_CMD_JOG:
            if ((g_dart_tune.jog_ms == 0U) || (g_dart_tune.jog_ms > TUNE_JOG_MS_MAX) ||
                !(g_dart_tune.jog_out_max > 0.0f) || (g_dart_tune.jog_out_max > cfg->out_max) ||
                !(Dart_Abs_F(g_dart_tune.jog_rpm) <= cfg->speed_max)) {
                return TUNE_DENY_PARAM;
            }
            Tune_Wake(axis);
            if (!Mech_Axis_Tune_Speed(axis, g_dart_tune.jog_rpm, g_dart_tune.jog_out_max)) {
                return TUNE_DENY_REJECT;
            }
            g_dart_tune.job = TUNE_CMD_JOG;
            g_dart_tune.job_axis = g_dart_tune.axis;
            s_job_tick = now;
            return 0U;

        case TUNE_CMD_PINGPONG:
            a = g_dart_tune.pp_a;
            b = g_dart_tune.pp_b;
            if (!axis->zeroed) {
                return TUNE_DENY_NOT_ZEROED;
            }
            if (a == b) {
                return TUNE_DENY_PARAM;
            }
            if ((a < axis->pos_min) || (a > axis->pos_max) || (b < axis->pos_min) || (b > axis->pos_max) ||
                (is_loader && ((a > LOADER_POS_MID) || (b > LOADER_POS_MID)))) {
                return TUNE_DENY_RANGE;
            }
            Tune_Wake(axis);
            if (!Mech_Axis_Request_Move(axis, a, g_dart_tune.move_rpm, now)) {
                return TUNE_DENY_REJECT;
            }
            g_dart_tune.job = TUNE_CMD_PINGPONG;
            g_dart_tune.job_axis = g_dart_tune.axis;
            g_dart_tune.pp_to_b = 0U;
            g_dart_tune.pp_count = 0U;
            s_pp_arrived = false;
            return 0U;

        case TUNE_CMD_RELEASE:
            if (axis->status == MECH_AXIS_FAULT) {
                return TUNE_DENY_REJECT;
            }
            /* WARNING: 越过 MID 滑台靠电机顶住拉簧，失能即空放 */
            if (is_loader && (!axis->zeroed || (axis->pos > LOADER_POS_MID))) {
                return TUNE_DENY_LOADED;
            }
            Mech_Axis_Disable(axis);
            return 0U;

        default:
            return TUNE_DENY_CMD;
    }
}

/**
 * @brief  点动/往返任务每周期推进
 */
static void Tune_Job_Run(uint32_t now)
{
    mech_axis_t *axis = Tune_Axis(g_dart_tune.job_axis);
    int32_t next;

    if (axis == NULL) {
        g_dart_tune.job = TUNE_CMD_NONE;
        return;
    }
    if (g_dart_tune.job == TUNE_CMD_JOG) {
        if (axis->status != MECH_AXIS_TUNE_SPEED) {
            /* 软限位/故障/被接管：任务结束 */
            g_dart_tune.job = TUNE_CMD_NONE;
        } else if (Dart_Time_Elapsed(now, s_job_tick, g_dart_tune.jog_ms) ||
                   ((g_dart_tune.job_axis == TUNE_AXIS_LOADER) && axis->zeroed &&
                    (axis->pos >= LOADER_POS_MID) && (axis->tune_speed > 0.0f))) {
            Tune_Job_End();
        } else {
            /* 点动持续中 */
        }
        return;
    }
    if (g_dart_tune.job == TUNE_CMD_PINGPONG) {
        if (axis->status == MECH_AXIS_MOVING) {
            return;
        }
        if (axis->status != MECH_AXIS_ARRIVED) {
            /* 故障/保持/失能：往返终止 */
            g_dart_tune.job = TUNE_CMD_NONE;
            return;
        }
        if (!s_pp_arrived) {
            s_pp_arrived = true;
            s_job_tick = now;
            g_dart_tune.pp_count++;
            return;
        }
        if (Dart_Time_Elapsed(now, s_job_tick, g_dart_tune.pp_dwell_ms)) {
            g_dart_tune.pp_to_b = (g_dart_tune.pp_to_b != 0U) ? 0U : 1U;
            next = (g_dart_tune.pp_to_b != 0U) ? g_dart_tune.pp_b : g_dart_tune.pp_a;
            s_pp_arrived = false;
            if (!Mech_Axis_Request_Move(axis, next, g_dart_tune.move_rpm, now)) {
                Tune_Job_End();
            }
        }
    }
}

#endif /* DART_TUNE_ENABLE */

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  退出接管：停任务，运动/找零/速度模式中的轴原地保持，失能轴恢复保持
 * @note   未接管时不做任何事，可每周期调用
 */
void Dart_Tune_Stop(void)
{
#if DART_TUNE_ENABLE
    uint8_t i;
    mech_axis_t *axis;

    if ((g_dart_tune.active == 0U) && (g_dart_tune.job == TUNE_CMD_NONE)) {
        return;
    }
    Tune_Job_End();
    for (i = 0U; i < (uint8_t)TUNE_AXIS_NUM; i++) {
        axis = Tune_Axis(i);
        if ((axis->status == MECH_AXIS_MOVING) || (axis->status == MECH_AXIS_ZEROING) ||
            (axis->status == MECH_AXIS_TUNE_SPEED)) {
            Mech_Axis_Hold(axis);
        } else if (axis->status == MECH_AXIS_DISABLED) {
            Mech_Axis_Enable(axis);
        } else {
            /* 保持/到位/故障：不动 */
        }
    }
    g_dart_tune.active = 0U;
    g_dart_tune.enable = 0U;
#endif
}

/**
 * @brief  调参周期处理
 * @param  manual_mode 当前为手动模式
 * @param  loader_safe 储能为 RELEASED 且不在卸力/单侧中(调上膛的前提)
 * @param  now         当前时刻 ms
 * @retval true 本周期接管中(状态机应跳过遥控手动操作)
 */
bool Dart_Tune_Run(bool manual_mode, bool loader_safe, uint32_t now)
{
#if DART_TUNE_ENABLE
    uint8_t i;
    uint8_t cmd = g_dart_tune.cmd;
    uint32_t deny = 0U;
    mech_axis_t *axis;
    bool is_loader = (g_dart_tune.axis == TUNE_AXIS_LOADER);

    for (i = 0U; i < (uint8_t)TUNE_AXIS_NUM; i++) {
        Tune_Apply_Par(&g_dart_tune.par[i], Tune_Axis(i), s_speed_hard_max[i]);
        g_dart_tune.par_dirty[i] = Tune_Par_Dirty(&g_dart_tune.par[i], &s_par_default[i]);
    }

    if (!manual_mode) {
        Dart_Tune_Stop();
        if (cmd != TUNE_CMD_NONE) {
            g_dart_tune.cmd = TUNE_CMD_NONE;
            g_dart_tune.cmd_last = cmd;
            g_dart_tune.cmd_ok = 0U;
            g_dart_tune.deny = TUNE_DENY_NOT_MANUAL;
            g_dart_tune.cmd_cnt++;
        }
        return false;
    }
    if ((g_dart_tune.enable == 0U) && (g_dart_tune.active != 0U)) {
        Dart_Tune_Stop();
    }
    /* 上膛任务进行中储能状态变化：立即停 */
    if ((g_dart_tune.job != TUNE_CMD_NONE) && (g_dart_tune.job_axis == TUNE_AXIS_LOADER) && !loader_safe) {
        Tune_Job_End();
    }

    if (cmd != TUNE_CMD_NONE) {
        g_dart_tune.cmd = TUNE_CMD_NONE;
        axis = Tune_Axis(g_dart_tune.axis);
        if (axis == NULL) {
            deny = TUNE_DENY_AXIS;
        } else if (is_loader && !loader_safe && (cmd != TUNE_CMD_STOP)) {
            deny = TUNE_DENY_ENERGY;
        } else {
            Tune_Job_End();
            deny = Tune_Exec(cmd, axis, is_loader, now);
        }
        g_dart_tune.cmd_last = cmd;
        g_dart_tune.cmd_ok = (deny == 0U) ? 1U : 0U;
        g_dart_tune.deny = deny;
        g_dart_tune.cmd_cnt++;
        if (deny == 0U) {
            g_dart_tune.active = 1U;
            g_dart_tune.enable = 1U;
        }
    }

    if (g_dart_tune.job != TUNE_CMD_NONE) {
        Tune_Job_Run(now);
    }
    return (g_dart_tune.active != 0U);
#else
    (void)manual_mode;
    (void)loader_safe;
    (void)now;
    return false;
#endif
}
