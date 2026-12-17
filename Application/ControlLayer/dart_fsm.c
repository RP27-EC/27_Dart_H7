/**
 ******************************************************************************
 * @file    dart_fsm.c
 * @author  RobotPilots 镖架电控
 * @brief   整机模式仲裁 + 单发状态机实现
 * @version V0.3
 * @date    2026-12-10
 ******************************************************************************
 * @attention
 *  遥控映射见 docs/遥控器手册.md，状态转移见 docs/状态机说明.md，修改时必须同步。
 *  本文件是三根轴、撒放器、供弹的唯一请求发起者(单一写者)。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "dart_fsm.h"
#include "rc_cmd.h"
#include "fault.h"
#include "fire_gate.h"
#include "dart_motor.h"
#include "loader.h"
#include "tension.h"
#include "yaw.h"
#include "trigger.h"
#include "feeder.h"
#include "tf_log.h"
#include "loadcell.h"
#include "link24g_protocol.h"
#include "dart_tune.h"
#include "dart_param.h"

/* Private variables ---------------------------------------------------------*/
static dart_fsm_t s_fsm;

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  读取用于判断滑台是否扣住的拉力
 * @param  force_n 输出反馈力 N
 * @retval false 测力未启用、无效、NaN 或样本过期
 */
static bool Fsm_Hook_Force(float *force_n, uint32_t now)
{
#if DART_LOADCELL_ENABLE
    lc_fb_t fb;

    Loadcell_Get_Feedback(&fb);
    *force_n = fb.force_n;
    return (fb.valid != 0U) && (fb.force_n == fb.force_n) &&
           ((int32_t)(now - fb.stamp_ms) <= (int32_t)LOADCELL_TIMEOUT_MS);
#else
    (void)now;
    *force_n = 0.0f;
    return false;
#endif
}

/**
 * @brief  按拉力判断滑台是否扣住
 */
typedef enum {
    HOOK_NO_DATA = 0,    /* 两路都不可用或读数不可信 */
    HOOK_CLEAR,          /* 拉力低，没扣住 */
    HOOK_ON,             /* 拉力高，疑似扣住 */
} hook_e;

/**
 * @note   两路一致用反馈值；两路差大或断了一路时，取可用路中较大的一个，
 *         宁可多拦，不因一路读数偏低而放行。
 */
static hook_e Fsm_Hook_State(uint32_t now)
{
#if DART_LOADCELL_ENABLE
    float   force_n;
    uint8_t i;

    if (!Fsm_Hook_Force(&force_n, now)) {
        force_n = -1.0f;
        for (i = 0U; i < LC_CH_NUM; i++) {
            loadcell_sample_t sample;

            if (Loadcell_Get(i, &sample) && (sample.force_n > force_n) &&
                ((int32_t)(now - sample.stamp_ms) <= (int32_t)LOADCELL_TIMEOUT_MS)) {
                force_n = sample.force_n;
            }
        }
    }
    if (force_n >= HOOK_FORCE_MIN_N) {
        return HOOK_ON;
    }
    return (force_n >= HOOK_FORCE_TRUST_N) ? HOOK_CLEAR : HOOK_NO_DATA;
#else
    (void)now;
    return HOOK_NO_DATA;
#endif
}

/**
 * @brief  测力兜底：撒放器未打开且拉力达到扣住门限(疑似扣在底部重启)
 * @retval true 疑似扣住，应走卸力
 */
static bool Fsm_Force_Hooked(uint32_t now)
{
    return (Trigger_Get_State() != TRIGGER_RELEASED) && (Fsm_Hook_State(now) == HOOK_ON);
}

/**
 * @brief  更新 hook_ok：本次上电是否已证实滑台没扣着
 * @note   撒放器打开且上膛在 UP，或拉力低持续 HOOK_CLEAR_HOLD_MS 即证实，
 *         证实后测力再断也不拦。
 */
static void Fsm_Hook_Update(uint32_t now)
{
    if (s_fsm.hook_ok) {
        return;
    }
    if ((Trigger_Get_State() == TRIGGER_RELEASED) && Loader_Is_At(LOADER_AT_UP)) {
        s_fsm.hook_ok = true;
    } else if (Fsm_Hook_State(now) != HOOK_CLEAR) {
        s_fsm.hook_clear_tick = now;
    } else if (Dart_Time_Elapsed(now, s_fsm.hook_clear_tick, HOOK_CLEAR_HOLD_MS)) {
        s_fsm.hook_ok = true;
    } else {
        /* 计时中 */
    }
}

/**
 * @brief  测力断且本次上电未证实没扣着：启动须看过滑台后再拨一次
 * @retval true 可以启动
 */
static bool Fsm_Hook_Start_Ok(uint32_t now)
{
    if (s_fsm.hook_ok) {
        return true;
    }
    if (!s_fsm.hook_ask || Dart_Time_Elapsed(now, s_fsm.hook_ask_tick, HOOK_CONFIRM_MAX_MS)) {
        s_fsm.hook_ask = true;
        s_fsm.hook_ask_tick = now;
        return false;
    }
    if (!Dart_Time_Elapsed(now, s_fsm.hook_ask_tick, HOOK_CONFIRM_MIN_MS)) {
        return false;   /* 连拨不算确认 */
    }
    s_fsm.hook_ask = false;
    s_fsm.hook_ok = true;
    return true;
}

/**
 * @brief  三根轴批量操作
 */
static void Fsm_Axes_Enable(void)
{
    Mech_Axis_Enable(Loader_Axis());
    Mech_Axis_Enable(Tension_Axis());
    Mech_Axis_Enable(Yaw_Axis());
}

static void Fsm_Axes_Disable_And_Ack(void)
{
    /* 先确认故障(FAULT->DISABLED)，再统一失能 */
    Mech_Axis_Clear_Fault(Loader_Axis());
    Mech_Axis_Clear_Fault(Tension_Axis());
    Mech_Axis_Clear_Fault(Yaw_Axis());
    Mech_Axis_Disable(Loader_Axis());
    Mech_Axis_Disable(Tension_Axis());
    Mech_Axis_Disable(Yaw_Axis());
}

static void Fsm_Axes_Hold(void)
{
    Mech_Axis_Hold(Loader_Axis());
    Mech_Axis_Hold(Tension_Axis());
    Mech_Axis_Hold(Yaw_Axis());
}

/**
 * @brief  步骤是否属于"流程进行中"
 */
static bool Fsm_Is_Running(void)
{
    return (s_fsm.step != SHOT_IDLE) && (s_fsm.step != SHOT_ABORTED);
}

/**
 * @brief  是否为送镖勾镖段(中止后不自动重做)
 */
static bool Fsm_Is_Feed_Step(shot_step_e step)
{
    return (step == SHOT_FEED_LOWER) || (step == SHOT_HOOK_PASS) ||
           (step == SHOT_HOOK_BACK) || (step == SHOT_FEED_RAISE);
}

/**
 * @brief  开始一个供弹动作：先确认上一个已完成的动作
 * @retval false 供弹被中止未处理或仍在执行
 */
static bool Fsm_Feeder_Start(feeder_act_e act, uint32_t now)
{
    if (Feeder_Get_Status() == FEEDER_DONE) {
        Feeder_Ack();
    }
    return Feeder_Request(act, now);
}

#if DART_DEGRADE_ENABLE
/**
 * @brief  记一次比赛降级
 */
static void Fsm_Degrade(dart_degrade_e bit)
{
    s_fsm.degrade_mask |= (uint8_t)bit;
    (void)Log_Event(LOG_EVT_DEGRADE, (int32_t)bit);
}
#endif

/**
 * @brief  中止当前流程：机构原地保持，撒放器不动作
 */
static void Fsm_Abort(void)
{
    shot_step_e old_step = s_fsm.step;

    if (!Fsm_Is_Running()) {
        return;
    }
    switch (old_step) {
        case SHOT_ARMED:
            /* 恢复时重新确认瞄准与变力 */
            s_fsm.abort_step = SHOT_AIM_TENSION;
            break;
        case SHOT_FIRING:
        case SHOT_RESET:
            /* 撒放器已释放，只剩复位 */
            s_fsm.abort_step = SHOT_RESET;
            break;
        default:
            s_fsm.abort_step = old_step;
            break;
    }
    /* NOTE: 锁止命令已发出但未确认，按可能储能处理 */
    if ((old_step == SHOT_LOCK) && (s_fsm.energy != ENERGY_STORED)) {
        s_fsm.energy = ENERGY_UNKNOWN;
    }
    s_fsm.step = SHOT_ABORTED;
    s_fsm.batch_active = false;
    Tension_Force_Cancel();
    Yaw_Aim_Cancel();
    Fsm_Axes_Hold();
    Feeder_Abort();
    (void)Log_Event(LOG_EVT_SHOT_ABORTED, (int32_t)old_step);
}

/**
 * @brief  连发且后面还有镖：本发打完不关撒放器，直接准备下一发
 * @note   供弹未标定时每发都要人工装镖，不连发
 */
static bool Fsm_Batch_Keep_Open(void)
{
#if DART_FEEDER_CALIBRATED
    return s_fsm.batch_active && (s_fsm.shot_no < DART_SHOT_MAX);
#else
    return false;
#endif
}

/**
 * @brief  执行进入步骤时的一次性请求
 * @retval false 请求被模块拒绝
 */
static bool Fsm_Step_Enter(shot_step_e step, uint32_t now)
{
    bool ok = true;

    switch (step) {
        case SHOT_LOAD_PREP:
            /* 仅在已确认未储能时到达这里 */
            Trigger_Request_Release(now);
            ok = Loader_Request_Pos(LOADER_AT_UP, now);
            break;
        case SHOT_FEED_LOWER:
            ok = Fsm_Feeder_Start(FEEDER_ACT_LOWER, now);
            break;
        case SHOT_HOOK_PASS:
            ok = Loader_Request_Pos(LOADER_AT_HOOK_PASS, now);
            break;
        case SHOT_HOOK_BACK:
            ok = Loader_Request_Pos(LOADER_AT_HOOK_BACK, now);
            break;
        case SHOT_FEED_RAISE:
            ok = Fsm_Feeder_Start(FEEDER_ACT_RAISE, now);
            break;
        case SHOT_LOAD_MID:
            ok = Loader_Request_Pos(LOADER_AT_MID, now);
            /* 与下拉并行放行，每发一次 */
            if (ok && Feeder_Shot_Needs_Drop(s_fsm.shot_no) && (s_fsm.drop_shot != s_fsm.shot_no)) {
                ok = Fsm_Feeder_Start(FEEDER_ACT_DROP, now);
                if (ok) {
                    s_fsm.drop_shot = s_fsm.shot_no;
                }
            }
            break;
        case SHOT_LOAD_DOWN:
            ok = Loader_Request_Pos(LOADER_AT_DOWN, now);
            break;
        case SHOT_LOCK:
            Trigger_Request_Lock(now);
            break;
        case SHOT_RESET:
            if (!Fsm_Batch_Keep_Open()) {
                Trigger_Request_Lock(now);
            }
            break;
        case SHOT_LOAD_RETURN:
            ok = Loader_Request_Pos(LOADER_AT_UP, now);
            break;
        case SHOT_AIM_TENSION:
            s_fsm.aim_vision = Yaw_Aim_Wanted();
            s_fsm.aim_epoch = Yaw_Aim_Epoch();
            ok = Yaw_Request_Shot(s_fsm.shot_no, now) &&
                 Tension_Request_Shot(s_fsm.shot_no, now);
            if (ok && s_fsm.aim_vision) {
                ok = Yaw_Aim_Start(now);
            }
            break;
        default:
            break;
    }
    return ok;
}

/**
 * @brief  只切换步骤、不执行进入动作(降级回到 AIM_TENSION 等位置到位)
 */
static void Fsm_Set_Step(shot_step_e next, uint32_t now)
{
    s_fsm.step = next;
    s_fsm.step_tick = now;
    (void)Log_Event(LOG_EVT_SHOT_STEP, (int32_t)next);
}

/**
 * @brief  切换到下一步骤；请求被拒则记故障并中止
 */
static void Fsm_Goto(shot_step_e next, uint32_t now)
{
    s_fsm.step = next;
    s_fsm.step_tick = now;
    (void)Log_Event(LOG_EVT_SHOT_STEP, (int32_t)next);
    if (!Fsm_Step_Enter(next, now)) {
        Fault_Set(FAULT_SHOT_REQUEST_REJECT);
        Fsm_Abort();
    }
}

/**
 * @brief  启动新一发的前置检查
 * @retval 拒绝原因位，0 为允许
 */
static uint32_t Fsm_Start_Check(uint32_t now)
{
    uint32_t deny = 0U;

    if (!Loader_Axis()->zeroed || !Tension_Axis()->zeroed || !Yaw_Axis()->zeroed) {
        deny |= START_DENY_NOT_ZEROED;
    }
    if (s_fsm.energy == ENERGY_UNKNOWN) {
        deny |= START_DENY_ENERGY_UNKNOWN;
    }
    if ((s_fsm.energy == ENERGY_STORED) || Fsm_Force_Hooked(now)) {
        deny |= START_DENY_ENERGY_STORED;
    }
    if (s_fsm.shot_no > DART_SHOT_MAX) {
        deny |= START_DENY_MAGAZINE;
    }
    if (Fault_Get_Mask() != 0U) {
        deny |= START_DENY_FAULT;
    }
    if (!Dart_Motor_All_Online()) {
        deny |= START_DENY_MOTOR;
    }
    if (Feeder_Get_Status() == FEEDER_RUNNING) {
        deny |= START_DENY_BUSY;
    }
    if (Feeder_Get_Status() == FEEDER_ABORTED) {
        /* 供弹被中止，状态不确定 */
        deny |= START_DENY_FEED_BROKEN;
    }
#if (DART_FEEDER_CALIBRATED == 0)
    /* 未标定禁止自动供弹 */
    if ((s_fsm.shot_no <= DART_SHOT_MAX) &&
        (Feeder_Shot_Needs_Feed(s_fsm.shot_no) || Feeder_Shot_Needs_Drop(s_fsm.shot_no))) {
        deny |= START_DENY_FEED_UNCAL;
    }
#endif
    return deny;
}

/**
 * @brief  尝试启动新一发
 */
static void Fsm_Try_Start(uint32_t now)
{
    s_fsm.last_start_deny = Fsm_Start_Check(now);
    if ((s_fsm.last_start_deny == 0U) && !Fsm_Hook_Start_Ok(now)) {
        s_fsm.last_start_deny = START_DENY_HOOK_ASK;
    }
    if (s_fsm.last_start_deny != 0U) {
        (void)Log_Event(LOG_EVT_START_DENIED, (int32_t)s_fsm.last_start_deny);
        s_fsm.batch_active = false;
        return;
    }
    s_fsm.degrade_mask = 0U;
    Fsm_Goto(SHOT_LOAD_PREP, now);
}

/**
 * @brief  从 ABORTED 恢复到记录的步骤
 * @param  feed_confirmed 操作手确认已人工处理(S2 下位上拨)
 * @note   送镖勾镖段或储弹放行被中止后不自动重做：未确认时拒绝；
 *         确认表示镖已挂上滑块，勾镖段从剪叉升起继续，其余步骤原地继续
 *         (本发已放行过则不再放行)。
 */
static void Fsm_Try_Resume(bool feed_confirmed, uint32_t now)
{
    uint32_t deny = Fsm_Start_Check(now);
    shot_step_e target = s_fsm.abort_step;
    bool feed_step = Fsm_Is_Feed_Step(target);
    bool feed_broken = feed_step || (Feeder_Get_Status() == FEEDER_ABORTED);

    /* 恢复允许已储能，其余条件与启动相同；供弹单独判断 */
    deny &= ~((uint32_t)START_DENY_ENERGY_STORED | (uint32_t)START_DENY_MAGAZINE |
              (uint32_t)START_DENY_FEED_BROKEN);
    if ((s_fsm.abort_step >= SHOT_LOCK) && (s_fsm.energy == ENERGY_UNKNOWN)) {
        deny &= ~(uint32_t)START_DENY_ENERGY_UNKNOWN;
    }
    if (feed_broken) {
        if (feed_confirmed) {
            if (feed_step) {
                target = SHOT_FEED_RAISE;
            }
        } else {
            deny |= START_DENY_FEED_BROKEN;
        }
    }
    s_fsm.last_start_deny = deny;
    if (deny != 0U) {
        (void)Log_Event(LOG_EVT_START_DENIED, (int32_t)deny);
        return;
    }
    if (feed_broken) {
        Feeder_Ack();
    }
    Fsm_Goto(target, now);
}

/**
 * @brief  ARMED 下的释放请求：集中复核许可后释放
 * @param  confirm_ok 双控件确认
 */
static void Fsm_Try_Fire(bool confirm_ok, uint32_t now)
{
    fire_gate_result_t gate = Fire_Gate_Check(s_fsm.mode == DART_MODE_SEMI_AUTO, confirm_ok);

    s_fsm.last_fire_deny = gate.deny_mask;
    if (!gate.allow) {
        (void)Log_Event(LOG_EVT_FIRE_DENIED, (int32_t)gate.deny_mask);
        return;
    }
    /* 释放前冻结力环，释放过程中不再追力 */
    Tension_Force_Freeze(now);
    Trigger_Request_Release(now);
    s_fsm.energy = ENERGY_RELEASED;
    s_fsm.shots_released++;
    Dart_Param_Shot_Inc();      /* 累计测试次数 */
    (void)Log_Event(LOG_EVT_SHOT_RELEASED, (int32_t)s_fsm.shot_no);
#if DART_LINK24G_ENABLE
    /* NOTE: 只入队，不阻塞控制周期；以释放命令时刻作为出镖计时起点 */
    Link24g_Notify_Shot(s_fsm.shot_no);
#endif
    s_fsm.step = SHOT_FIRING;
    s_fsm.step_tick = now;
    (void)Log_Event(LOG_EVT_SHOT_STEP, (int32_t)SHOT_FIRING);
}

/**
 * @brief  轴故障登记；流程中出现故障则中止
 */
static void Fsm_Check_Axis_Fault(uint32_t now)
{
    bool any_fault = false;

    (void)now;
    if (Loader_Axis()->status == MECH_AXIS_FAULT) {
        any_fault = true;
        if (Loader_Axis()->err != MECH_AXIS_ERR_OFFLINE) {
            Fault_Set(FAULT_LOADER_AXIS);
        }
    }
    if (Tension_Axis()->status == MECH_AXIS_FAULT) {
        any_fault = true;
        if (Tension_Axis()->err != MECH_AXIS_ERR_OFFLINE) {
            Fault_Set(FAULT_TENSION_AXIS);
        }
    }
    if (Yaw_Axis()->status == MECH_AXIS_FAULT) {
        any_fault = true;
        if (Yaw_Axis()->err != MECH_AXIS_ERR_OFFLINE) {
            Fault_Set(FAULT_YAW_AXIS);
        }
    }
    if (any_fault) {
        Fsm_Abort();
    }
}

/**
 * @brief  该步骤是否使用状态机兜底超时(轴运动类步骤除外)
 */
static bool Fsm_Step_Has_Timeout(shot_step_e step)
{
    switch (step) {
        case SHOT_FEED_LOWER:
        case SHOT_FEED_RAISE:
        case SHOT_LOCK:
        case SHOT_FIRING:
        case SHOT_RESET:
            return true;
        default:
            return false;
    }
}

/**
 * @brief  力环失败处理：降级时改用本发位置表，否则报故障并中止
 * @retval true 可以继续(未失败或已降级)
 */
static bool Fsm_Handle_Force_Fail(uint32_t now)
{
    if (!Tension_Force_Failed()) {
        return true;
    }
    (void)Log_Event(LOG_EVT_FORCE_FAIL, (int32_t)g_force_ctrl.err);
    (void)Log_Printf(LOG_LVL_ERROR, "\xE7\xAC\xAC%u\xE5\x8F\x91\xE5\x8A\x9B\xE9\x97\xAD\xE7\x8E\xAF\xE5\xA4\xB1\xE8\xB4\xA5\xEF\xBC\x9A\xE7\x9B\xAE\xE6\xA0\x87%ldmN\xEF\xBC\x8C\xE5\xAE\x9E\xE6\xB5\x8B%ldmN\xEF\xBC\x8C\xE4\xBF\xAE\xE6\xAD\xA3%ld",  /* 第%u发力闭环失败：目标%ldmN，实测%ldmN，修正%ld */
                     (unsigned)s_fsm.shot_no, (long)(g_force_ctrl.target_n * 1000.0f),
                     (long)(g_force_ctrl.last_n * 1000.0f), (long)g_force_ctrl.trim);
#if DART_DEGRADE_ENABLE
    if (Tension_Force_Fallback(now)) {
        Fsm_Degrade(DART_DEGRADE_FORCE);
        return true;
    }
#else
    (void)now;
#endif
    Fault_Set(FAULT_FORCE_LOOP);
    Fsm_Abort();
    return false;
}

/**
 * @brief  视觉精瞄失败处理：降级时改用预设角(含已锁定修正)，否则报故障并中止
 * @retval true 可以继续(未失败或已降级)
 */
static bool Fsm_Handle_Aim_Fail(uint32_t now)
{
    if (Yaw_Aim_Get() != YAW_AIM_FAIL) {
        return true;
    }
    Yaw_Aim_Cancel();
#if DART_DEGRADE_ENABLE
    if (Yaw_Request_Shot(s_fsm.shot_no, now)) {
        Fsm_Degrade(DART_DEGRADE_VISION);
        return true;
    }
#else
    (void)now;
#endif
    Fault_Set(FAULT_VISION_AIM);
    Fsm_Abort();
    return false;
}

/**
 * @brief  单发步骤推进(仅 SEMI_AUTO 下调用)
 */
static void Fsm_Shot_Run(uint32_t now)
{
    switch (s_fsm.step) {
        case SHOT_LOAD_PREP:
            if ((Trigger_Get_State() == TRIGGER_RELEASED) && Loader_Is_Ready_At(LOADER_AT_UP)) {
                s_fsm.energy = ENERGY_RELEASED;
                /* 滑台在前端，记录 F小 */
                Tension_Force_Note_Small();
                Fsm_Goto(Feeder_Shot_Needs_Feed(s_fsm.shot_no) ? SHOT_FEED_LOWER : SHOT_LOAD_MID, now);
            }
            break;
        case SHOT_FEED_LOWER:
            if (Feeder_Get_Status() == FEEDER_DONE) {
                Fsm_Goto(SHOT_HOOK_PASS, now);
            }
            break;
        case SHOT_HOOK_PASS:
            if (Loader_Is_Ready_At(LOADER_AT_HOOK_PASS)) {
                Fsm_Goto(SHOT_HOOK_BACK, now);
            }
            break;
        case SHOT_HOOK_BACK:
            if (Loader_Is_Ready_At(LOADER_AT_HOOK_BACK)) {
                Fsm_Goto(SHOT_FEED_RAISE, now);
            }
            break;
        case SHOT_FEED_RAISE:
            if (Feeder_Get_Status() == FEEDER_DONE) {
                Fsm_Goto(SHOT_LOAD_MID, now);
            }
            break;
        case SHOT_LOAD_MID:
            if (Loader_Is_Ready_At(LOADER_AT_MID)) {
                Fsm_Goto(SHOT_LOAD_DOWN, now);
            }
            break;
        case SHOT_LOAD_DOWN:
            if (Loader_Is_Ready_At(LOADER_AT_DOWN)) {
                Fsm_Goto(SHOT_LOCK, now);
            }
            break;
        case SHOT_LOCK:
            if (Trigger_Get_State() == TRIGGER_LOCKED) {
                s_fsm.energy = ENERGY_STORED;
                Fsm_Goto(SHOT_LOAD_RETURN, now);
            }
            break;
        case SHOT_LOAD_RETURN:
            if (Loader_Is_Ready_At(LOADER_AT_UP)) {
                Fsm_Goto(SHOT_AIM_TENSION, now);
            }
            break;
        case SHOT_AIM_TENSION:
            if (!Fsm_Handle_Force_Fail(now) || !Fsm_Handle_Aim_Fail(now)) {
                break;
            }
            if (Yaw_Is_Ready() && (Yaw_Aim_Get() != YAW_AIM_RUN) && Tension_Is_Ready()) {
                Fsm_Goto(SHOT_ARMED, now);
            }
            break;
        case SHOT_FIRING:
            if ((Trigger_Get_State() == TRIGGER_RELEASED) &&
                Dart_Time_Elapsed(now, s_fsm.step_tick, SHOT_FIRE_SETTLE_MS)) {
                Fsm_Goto(SHOT_RESET, now);
            }
            break;
        case SHOT_RESET:
            if ((Trigger_Get_State() == TRIGGER_LOCKED) || Fsm_Batch_Keep_Open()) {
#if DART_FEEDER_CALIBRATED
                s_fsm.shot_no++;
#else
                /* 人工装镖：发序不变，停在空闲，等操作手重新启动 */
                s_fsm.batch_active = false;
#endif
                Fsm_Goto(SHOT_IDLE, now);
                /* 连续上膛：自动准备下一发，释放仍需操作手 */
                if (s_fsm.batch_active && (s_fsm.shot_no <= DART_SHOT_MAX)) {
                    Fsm_Try_Start(now);
                    if (s_fsm.step == SHOT_IDLE) {
                        /* 下一发被拒，连发结束，关上撒放器 */
                        Trigger_Request_Lock(now);
                    }
                } else {
                    s_fsm.batch_active = false;
                }
            }
            break;
        case SHOT_ARMED:
            if (Tension_Force_Failed()) {
                /* 降级后回 AIM 等位置到位 */
                if (Fsm_Handle_Force_Fail(now)) {
                    Fsm_Set_Step(SHOT_AIM_TENSION, now);
                }
            } else if (Yaw_Aim_Epoch() != s_fsm.aim_epoch) {
                /* 目标变化：重新瞄准 */
                Fsm_Goto(SHOT_AIM_TENSION, now);
            } else {
                /* 等待释放 */
            }
            break;
        case SHOT_IDLE:
        case SHOT_ABORTED:
        default:
            break;
    }

    /* 兜底超时：只用于舵机/计时类步骤；轴运动步骤由轴按距离计算超时，ARMED 无限等待 */
    if (Fsm_Is_Running() && Fsm_Step_Has_Timeout(s_fsm.step) &&
        Dart_Time_Elapsed(now, s_fsm.step_tick, SHOT_STEP_TIMEOUT_MS)) {
        Fault_Set(FAULT_SHOT_TIMEOUT);
        Fsm_Abort();
    }
}

/**
 * @brief  SEMI_AUTO 下的遥控事件
 *         S2 上：拨轮上=启动/释放/恢复；S2 中：拨轮上=连续上膛；
 *         S2 下：拨轮上=确认供弹已人工处理后恢复；任意 S2 拨轮下=中止
 */
static void Fsm_Semi_Auto_Input(const rc_cmd_t *rc, uint32_t now)
{
    bool confirm_ok;

    if (rc->wheel_evt == RC_WHEEL_EVT_DOWN) {
        Fsm_Abort();
        return;
    }
    if (rc->wheel_evt != RC_WHEEL_EVT_UP) {
        return;
    }
    switch (s_fsm.step) {
        case SHOT_IDLE:
            if (rc->s2 == RC_LEVER_UP) {
                Fsm_Try_Start(now);
            } else if (rc->s2 == RC_LEVER_MID) {
                s_fsm.batch_active = true;
                Fsm_Try_Start(now);
            } else {
                /* S2 下：预留 */
            }
            break;
        case SHOT_ARMED:
#if (DART_FOOLPROOF_MODE == DART_FOOLPROOF_DUAL_INPUT)
            confirm_ok = rc->fire_confirm;
#else
            confirm_ok = true;
#endif
            Fsm_Try_Fire(confirm_ok, now);
            break;
        case SHOT_ABORTED:
            Fsm_Try_Resume(rc->s2 == RC_LEVER_DOWN, now);
            break;
        default:
            /* 流程中的上拨忽略，不缓存 */
            break;
    }
}

/**
 * @brief  MANUAL 下任何人工操作都会丢弃中止现场
 */
static void Fsm_Manual_Discard_Abort(void)
{
    if (s_fsm.step == SHOT_ABORTED) {
        /* 丢弃现场不等于已卸能：锁止后中止的保持 STORED/UNKNOWN */
        s_fsm.step = SHOT_IDLE;
        Feeder_Ack();
    }
}

/**
 * @brief  人工卸力前置条件检查
 * @retval 拒绝原因位(unload_deny_e)，0 为允许
 */
static uint32_t Fsm_Unload_Check(void)
{
    uint32_t deny = 0U;

    if (!Loader_Axis()->zeroed) {
        deny |= UNLOAD_DENY_NOT_ZEROED;
    }
    if (!Dart_Motor_Is_Online(DART_MOTOR_LOADER_L) || !Dart_Motor_Is_Online(DART_MOTOR_LOADER_R)) {
        deny |= UNLOAD_DENY_MOTOR;
    }
    if (Loader_Axis()->status == MECH_AXIS_FAULT) {
        deny |= UNLOAD_DENY_FAULT;
    }
#if UNLOAD_REDUCE_TENSION
    if (Tension_Axis()->status == MECH_AXIS_FAULT) {
        deny |= UNLOAD_DENY_FAULT;
    }
    if (!Tension_Axis()->zeroed) {
        deny |= UNLOAD_DENY_TENSION;
    }
#endif
    return deny;
}

/**
 * @brief  中止人工卸力：上膛与变力原地保持，撒放器不动作
 * @note   若已开锁，滑台由电机拉着；之后进入 SAFE 会触发受控回退
 */
static void Fsm_Unload_Abort(void)
{
    if (s_fsm.unload_step == UNLOAD_IDLE) {
        return;
    }
    s_fsm.unload_step = UNLOAD_IDLE;
    Mech_Axis_Hold(Loader_Axis());
    Mech_Axis_Hold(Tension_Axis());
}

/**
 * @brief  切换卸力步骤并执行进入动作；请求被拒则记故障并中止
 */
static void Fsm_Unload_Goto(unload_step_e step, uint32_t now)
{
    bool ok = true;

    s_fsm.unload_step = step;
    s_fsm.unload_tick = now;
    switch (step) {
        case UNLOAD_TENSION:
            ok = Mech_Axis_Request_Move(Tension_Axis(), TENSION_POS_UNLOAD, 0.0f, now);
            break;
        case UNLOAD_CATCH:
            /* 快速段只走到接触点之前(MID)，避免高速撞上滑台 */
            ok = Loader_Request_Pos(LOADER_AT_MID, now);
            break;
        case UNLOAD_CATCH_SLOW:
            /* 慢速到接住位，重新顶住已锁止的滑台 */
            ok = Loader_Request_Pos(LOADER_AT_CATCH, now);
            break;
        case UNLOAD_OPEN:
            /* 此时拉簧力由上膛电机承担，开锁不会弹出 */
            Trigger_Request_Release(now);
            break;
        case UNLOAD_RETURN:
            ok = Mech_Axis_Request_Move(Loader_Axis(), LOADER_POS_UP, LOADER_SPEED_RETREAT, now);
            break;
        case UNLOAD_IDLE:
        default:
            break;
    }
    if (!ok) {
        Fault_Set(FAULT_SHOT_REQUEST_REJECT);
        Fsm_Unload_Abort();
    }
}

/**
 * @brief  启动人工卸力(2a 反向接力)：[降预紧] -> 接住 -> 开锁 -> 限速送回
 */
static void Fsm_Unload_Start(uint32_t now)
{
    s_fsm.last_unload_deny = Fsm_Unload_Check();
    if (s_fsm.last_unload_deny != 0U) {
        (void)Log_Event(LOG_EVT_UNLOAD_DENIED, (int32_t)s_fsm.last_unload_deny);
        return;
    }
    Fsm_Manual_Discard_Abort();
    Fsm_Unload_Goto(UNLOAD_REDUCE_TENSION ? UNLOAD_TENSION : UNLOAD_CATCH, now);
}

/**
 * @brief  人工卸力步骤推进(仅 MANUAL 下调用)
 */
static void Fsm_Unload_Run(uint32_t now)
{
    if (s_fsm.unload_step == UNLOAD_IDLE) {
        return;
    }
    if ((Loader_Axis()->status == MECH_AXIS_FAULT) ||
        (UNLOAD_REDUCE_TENSION && (Tension_Axis()->status == MECH_AXIS_FAULT))) {
        Fsm_Unload_Abort();
        return;
    }
    switch (s_fsm.unload_step) {
        case UNLOAD_TENSION:
            if (Mech_Axis_Is_Ready(Tension_Axis())) {
                Fsm_Unload_Goto(UNLOAD_CATCH, now);
            }
            break;
        case UNLOAD_CATCH:
            if (Loader_Is_Ready_At(LOADER_AT_MID)) {
                Fsm_Unload_Goto(UNLOAD_CATCH_SLOW, now);
            }
            break;
        case UNLOAD_CATCH_SLOW:
            if (Loader_Is_Ready_At(LOADER_AT_CATCH)) {
                Fsm_Unload_Goto(UNLOAD_OPEN, now);
            }
            break;
        case UNLOAD_OPEN:
            if ((Trigger_Get_State() == TRIGGER_RELEASED) &&
                Dart_Time_Elapsed(now, s_fsm.unload_tick, TRIGGER_SETTLE_MS + UNLOAD_OPEN_HOLD_MS)) {
                Fsm_Unload_Goto(UNLOAD_RETURN, now);
            }
            break;
        case UNLOAD_RETURN:
            if (Loader_Is_Ready_At(LOADER_AT_UP)) {
                s_fsm.unload_step = UNLOAD_IDLE;
                s_fsm.energy = ENERGY_RELEASED;
                (void)Log_Event(LOG_EVT_UNLOAD_DONE, 0);
            }
            break;
        case UNLOAD_IDLE:
        default:
            break;
    }
    /* 轴运动步骤由轴按距离计算超时；此处只兜底开锁等待 */
    if ((s_fsm.unload_step == UNLOAD_OPEN) &&
        Dart_Time_Elapsed(now, s_fsm.unload_tick, SHOT_STEP_TIMEOUT_MS)) {
        Fault_Set(FAULT_SHOT_TIMEOUT);
        Fsm_Unload_Abort();
    }
}

/**
 * @brief  人工切换撒放器
 *         撒放器已打开 -> 锁止(上膛在顶保持 RELEASED，不在顶置 UNKNOWN)；
 *         撒放器锁止：未储能、已证实没扣着且拉力不高 -> 直接打开；
 *                     UNKNOWN 且上膛在顶、测力确认拉力低 -> 直接打开；
 *                     其余(已储能 / 高拉力兜底 / 无法确认) -> 窗口内二次上拨走卸力
 */
static void Fsm_Manual_Trigger_Toggle(uint32_t now)
{
    trigger_state_e state = Trigger_Get_State();
    float           force_n;
    bool            can_open;

    if ((state == TRIGGER_RELEASED) || (state == TRIGGER_RELEASING)) {
        Trigger_Request_Lock(now);
        /* 上膛不在顶时人工锁止可能扣住滑台，置 UNKNOWN；在顶时保持原状态 */
        if (!Loader_Is_At(LOADER_AT_UP) && (s_fsm.energy != ENERGY_STORED)) {
            s_fsm.energy = ENERGY_UNKNOWN;
        }
        return;
    }
    can_open = ((s_fsm.energy == ENERGY_RELEASED) && s_fsm.hook_ok && !Fsm_Force_Hooked(now)) ||
               ((s_fsm.energy == ENERGY_UNKNOWN) && Loader_Is_At(LOADER_AT_UP) &&
                Fsm_Hook_Force(&force_n, now) && (force_n < HOOK_FORCE_MIN_N));
    if (can_open) {
        s_fsm.manual_release_pending = false;
        Trigger_Request_Release(now);
        (void)Log_Event(LOG_EVT_MANUAL_RELEASE, (int32_t)s_fsm.shot_no);
        return;
    }
    if (!s_fsm.manual_release_pending ||
        Dart_Time_Elapsed(now, s_fsm.manual_release_tick, MANUAL_RELEASE_CONFIRM_MS)) {
        s_fsm.manual_release_pending = true;
        s_fsm.manual_release_tick = now;
        return;
    }
    s_fsm.manual_release_pending = false;
    Fsm_Unload_Start(now);
}

/**
 * @brief  找零开关(同 26 MT 模式拨轮下拨)：
 *         任一轴找零中 -> 全部取消并原地保持；否则三轴同时开始堵转找零
 */
static void Fsm_Manual_Zero_Toggle(uint32_t now)
{
    if ((Loader_Axis()->status == MECH_AXIS_ZEROING) ||
        (Tension_Axis()->status == MECH_AXIS_ZEROING) ||
        (Yaw_Axis()->status == MECH_AXIS_ZEROING)) {
        Fsm_Axes_Hold();
        return;
    }
    (void)Mech_Axis_Request_Zero(Loader_Axis(), now);
    (void)Mech_Axis_Request_Zero(Tension_Axis(), now);
    (void)Mech_Axis_Request_Zero(Yaw_Axis(), now);
}

/**
 * @brief  收机：变力、Yaw 回找零回退位(零点附近)，下次上电找零只需 1~2 s
 * @note   仅在已释放、无单发流程、变力已找零时执行，否则两轴都不动并记日志。
 *         Yaw 未找零或故障时变力照常回，日志仍记 0。
 *         丝杆自锁，到位后可直接断电；上膛释放时已在 UP，不动。
 *         开机后用 S2 下拨轮下回到当前发序预设(Flash 预设表)。
 */
static void Fsm_Manual_Park(uint32_t now)
{
    bool ok = (s_fsm.energy == ENERGY_RELEASED) &&
              !Fsm_Force_Hooked(now) &&
              ((s_fsm.step == SHOT_IDLE) || (s_fsm.step == SHOT_ABORTED)) &&
              Tension_Axis()->zeroed;

    if (ok) {
        Tension_Force_Cancel();
        ok = Mech_Axis_Request_Home(Tension_Axis(), now);
        if (!Mech_Axis_Request_Home(Yaw_Axis(), now)) {
            ok = false;
        }
    }
    (void)Log_Event(LOG_EVT_PARK, ok ? 1 : 0);
}

/**
 * @brief  MANUAL(S1 上)下的遥控操作，映射向 2026 看齐
 *         S2 上：右竖上膛点动 / 拨轮上 撒放器切换或卸力 / 拨轮下 找零开关
 *         S2 中：右横 Yaw、左竖变力点动 / 拨轮上 供弹单测(降/升/放行轮换) / 拨轮下 发序+1
 *         S2 下：拨轮上 收机(供弹舵机回初始位+变力回零点附近) /
 *                拨轮下 Yaw 与变力到当前发序预设
 *         卸力进行中只响应拨轮下拨(中止)
 */
static void Fsm_Manual_Input(const rc_cmd_t *rc, uint32_t now)
{
    bool jog = false;

    if (s_fsm.unload_step != UNLOAD_IDLE) {
        if (rc->wheel_evt == RC_WHEEL_EVT_DOWN) {
            Fsm_Unload_Abort();
        }
        Fsm_Unload_Run(now);
        return;
    }

    switch (rc->s2) {
        case RC_LEVER_UP:
            if (rc->ch1 != 0.0f) {
                Mech_Axis_Jog(Loader_Axis(), (int32_t)(rc->ch1 * RC_STICK_FULL * LOADER_JOG_GAIN));
                jog = true;
                /* 撒放器未释放时点动上膛，滑台可能被锁住形成储能 */
                if ((Trigger_Get_State() != TRIGGER_RELEASED) && (s_fsm.energy != ENERGY_STORED)) {
                    s_fsm.energy = ENERGY_UNKNOWN;
                }
            }
            if (rc->wheel_evt == RC_WHEEL_EVT_UP) {
                Fsm_Manual_Trigger_Toggle(now);
            } else if (rc->wheel_evt == RC_WHEEL_EVT_DOWN) {
                Fsm_Manual_Zero_Toggle(now);
            } else {
                /* 无事件 */
            }
            break;

        case RC_LEVER_MID:
            if (rc->ch0 != 0.0f) {
                /* 平方曲线：轻推微调，推满快走 */
                Yaw_Jog_Mm(rc->ch0 * Dart_Abs_F(rc->ch0) * YAW_JOG_MM_PER_MS);
                jog = true;
            }
            if (rc->ch3 != 0.0f) {
                Mech_Axis_Jog(Tension_Axis(), (int32_t)(rc->ch3 * RC_STICK_FULL * TENSION_JOG_GAIN));
                jog = true;
            }
            if (rc->wheel_evt == RC_WHEEL_EVT_UP) {
                /* 单测：降、升、放行轮换 */
                Feeder_Ack();
                if (Feeder_Request((feeder_act_e)s_fsm.manual_feed_act, now)) {
                    s_fsm.manual_feed_act = (uint8_t)((s_fsm.manual_feed_act + 1U) % (uint8_t)FEEDER_ACT_NUM);
                }
            } else if (rc->wheel_evt == RC_WHEEL_EVT_DOWN) {
                s_fsm.shot_no = (s_fsm.shot_no >= DART_SHOT_MAX) ? 1U : (uint8_t)(s_fsm.shot_no + 1U);
                s_fsm.drop_shot = 0U;   /* 改发序后允许再放行 */
            } else {
                /* 无事件 */
            }
            break;

        case RC_LEVER_DOWN:
            if (rc->wheel_evt == RC_WHEEL_EVT_UP) {
                if (Feeder_Request_Home(now)) {
                    s_fsm.manual_feed_act = (uint8_t)FEEDER_ACT_LOWER;
                }
                Fsm_Manual_Park(now);
            } else if (rc->wheel_evt == RC_WHEEL_EVT_DOWN) {
                (void)Yaw_Request_Shot(s_fsm.shot_no, now);
                (void)Tension_Request_Shot(s_fsm.shot_no, now);
            } else {
                /* 无事件 */
            }
            break;

        default:
            break;
    }

    if ((jog || (rc->wheel_evt != RC_WHEEL_EVT_NONE)) && (s_fsm.unload_step == UNLOAD_IDLE)) {
        Fsm_Manual_Discard_Abort();
    }
}

/**
 * @brief  进入 SAFE 时是否需要受控回退
 * @retval true 上膛不在 UP 且可控
 * @note   不看撒放器状态：它没有反馈，锁止只按时间推定。没扣住时断力滑台会
 *         弹回；真扣住时送回的只是拨弹板
 * @note   堵转/超时故障时上膛仍在故障位置顶住，直接失能会让拉簧回弹，
 *         故也回退(回退前转保持)；离线故障无法控制，不回退。
 */
static bool Fsm_Retreat_Needed(void)
{
    const mech_axis_t *loader = Loader_Axis();

    return loader->zeroed &&
           ((loader->status != MECH_AXIS_FAULT) || (loader->err != MECH_AXIS_ERR_OFFLINE)) &&
           (loader->status != MECH_AXIS_DISABLED) &&
           Dart_Motor_Is_Online(DART_MOTOR_LOADER_L) &&
           !Loader_Is_At(LOADER_AT_UP);
}

/**
 * @brief  发起受控回退：上膛限速回 UP(单侧时用更低限速)
 * @retval false 上膛不接受请求
 * @note   超时由轴按距离计算(Mech_Axis_Move_Timeout)，超时即轴故障并结束回退
 */
static bool Fsm_Retreat_Start(uint32_t now)
{
    float speed = Loader_Is_Single_Side() ? LOADER_SPEED_RETREAT_SINGLE : LOADER_SPEED_RETREAT;

    /* 带载中途故障：先原地转保持(输出连续)，再限速回 UP */
    (void)Mech_Axis_Recover_Hold(Loader_Axis());
    if (!Mech_Axis_Request_Move(Loader_Axis(), LOADER_POS_UP, speed, now)) {
        return false;
    }
    s_fsm.retreat_active = true;
    s_fsm.retreat_tick = now;
    /* 回退后拨弹板已离开滑台，恢复须从 MID 重新下拉；
       LOCK 中止时储能为 UNKNOWN，恢复会被拒绝，须先卸力 */
    if ((s_fsm.abort_step == SHOT_LOAD_MID) || (s_fsm.abort_step == SHOT_LOAD_DOWN) ||
        (s_fsm.abort_step == SHOT_LOCK)) {
        s_fsm.abort_step = SHOT_LOAD_MID;
    }
    (void)Log_Event(LOG_EVT_SAFE_RETREAT, 1);
    return true;
}

/**
 * @brief  受控回退推进：到 UP、轴故障(含按距离计算的超时)或失能即结束
 *         SAFE 下结束后清零输出；其它模式(单侧自动回退)下结束后原地保持
 */
static void Fsm_Safe_Retreat_Run(uint32_t now)
{
    (void)now;
    if (!s_fsm.retreat_active) {
        return;
    }
    if (Loader_Is_Ready_At(LOADER_AT_UP) ||
        (Loader_Axis()->status == MECH_AXIS_FAULT) ||
        (Loader_Axis()->status == MECH_AXIS_DISABLED)) {
        s_fsm.retreat_active = false;
        if (s_fsm.mode == DART_MODE_SAFE) {
            Mech_Axis_Clear_Fault(Loader_Axis());
            Mech_Axis_Disable(Loader_Axis());
            s_fsm.output_enabled = false;
        } else {
            Mech_Axis_Hold(Loader_Axis());
        }
        (void)Log_Event(LOG_EVT_SAFE_RETREAT, 0);
    }
}

/**
 * @brief  上膛单侧(仅 R 离线)处理：中止流程，超时自动回退
 */
static void Fsm_Single_Side_Check(uint32_t now)
{
    if (!Loader_Is_Single_Side()) {
        return;
    }
    Fsm_Abort();
    Fsm_Unload_Abort();
    if (!s_fsm.retreat_active && (s_fsm.mode != DART_MODE_SAFE) && Fsm_Retreat_Needed() &&
        Dart_Time_Elapsed(now, Loader_Single_Side_Tick(), LOADER_SINGLE_HOLD_MAX_MS)) {
        (void)Fsm_Retreat_Start(now);
    }
}

/**
 * @brief  撒放器已打开且上膛在 UP 时，滑台不可能储能，推定为已释放
 */
static void Fsm_Energy_Infer(void)
{
    if ((s_fsm.energy != ENERGY_RELEASED) &&
        (s_fsm.unload_step == UNLOAD_IDLE) &&
        !Fsm_Is_Running() &&
        (Trigger_Get_State() == TRIGGER_RELEASED) &&
        Loader_Is_At(LOADER_AT_UP)) {
        s_fsm.energy = ENERGY_RELEASED;
    }
}

/**
 * @brief  由遥控快照决定模式(向 2026 看齐：上 手动 / 中 半自动 / 下 安全)
 */
static dart_mode_e Fsm_Resolve_Mode(const rc_cmd_t *rc)
{
    if (!rc->online || !rc->safe_seen) {
        return DART_MODE_SAFE;
    }
    switch (rc->s1) {
        case RC_LEVER_UP:
            return DART_MODE_MANUAL;
        case RC_LEVER_MID:
            return DART_MODE_SEMI_AUTO;
        case RC_LEVER_DOWN:
        default:
            return DART_MODE_SAFE;
    }
}

/**
 * @brief  上电后第一次离开 SAFE：对未找零的轴发起堵转找零(每次上电仅一次)
 * @note   以操作手拨离安全位作为意图确认，避免上电瞬间机构自行动作；
 *         电机离线导致零点丢失后不自动重找，须人工找零
 */
static void Fsm_Auto_Zero(uint32_t now)
{
#if DART_AUTO_ZERO_ENABLE
    if (s_fsm.auto_zero_done) {
        return;
    }
    s_fsm.auto_zero_done = true;
    if (!Loader_Axis()->zeroed) {
        (void)Mech_Axis_Request_Zero(Loader_Axis(), now);
    }
    if (!Tension_Axis()->zeroed) {
        s_fsm.preset_pending = Mech_Axis_Request_Zero(Tension_Axis(), now);
    }
    if (!Yaw_Axis()->zeroed) {
        s_fsm.yaw_preset_pending = Mech_Axis_Request_Zero(Yaw_Axis(), now);
    }
#else
    (void)now;
#endif
}

/**
 * @brief  轴已找零并停在 home(或保持)，可以去记忆点
 */
static bool Fsm_Preset_Axis_Idle(const mech_axis_t *axis)
{
    return axis->zeroed && ((axis->status == MECH_AXIS_ARRIVED) || (axis->status == MECH_AXIS_HOLD));
}

/**
 * @brief  变力、Yaw 本次上电找零完成并回到 home 后，各自自动去下一发记忆点
 * @note   变力只按位置走、不启动力闭环；调参接管、单发/卸力进行中等待；
 *         每轴只尝试一次，预设表未设置过(占位值)则不动并记日志 arg=0。
 *         储能状态不作条件：去预设点与单发流程调预紧相同，不会释放。
 */
static void Fsm_Auto_Preset(uint32_t now)
{
#if DART_AUTO_PRESET_ENABLE
    if ((g_dart_tune.enable != 0U) || (s_fsm.step != SHOT_IDLE) || (s_fsm.unload_step != UNLOAD_IDLE)) {
        return;
    }
    /* 发序非法时由各轴请求函数拒绝 */
    if (s_fsm.preset_pending && Fsm_Preset_Axis_Idle(Tension_Axis())) {
        s_fsm.preset_pending = false;
        (void)Log_Event(LOG_EVT_PRESET, Tension_Request_Preset(s_fsm.shot_no, now) ? 1 : 0);
    }
    if (s_fsm.yaw_preset_pending && Fsm_Preset_Axis_Idle(Yaw_Axis())) {
        s_fsm.yaw_preset_pending = false;
        (void)Log_Event(LOG_EVT_PRESET, Yaw_Request_Preset(s_fsm.shot_no, now) ? 1 : 0);
    }
#else
    (void)now;
#endif
}

/**
 * @brief  模式切换的进入/退出动作
 * @note   进入 SAFE 时若上膛不在 UP，先受控回退再清零(停止类别 1)
 */
static void Fsm_Mode_Change(dart_mode_e new_mode, uint32_t now)
{
    dart_mode_e old_mode = s_fsm.mode;
    bool retreat;

    if (new_mode == old_mode) {
        return;
    }
    if (new_mode == DART_MODE_SAFE) {
        retreat = Fsm_Retreat_Needed();
        /* 先退出调参，避免其"原地保持"覆盖随后发起的回退运动 */
        g_dart_tune.enable = 0U;
        Dart_Tune_Stop();
        Fsm_Abort();
        Fsm_Unload_Abort();
        Feeder_Abort();
        if (retreat) {
            retreat = Fsm_Retreat_Start(now);
        }
        if (retreat) {
            /* 只保留上膛输出，其余轴立即失能 */
            Mech_Axis_Clear_Fault(Tension_Axis());
            Mech_Axis_Clear_Fault(Yaw_Axis());
            Mech_Axis_Disable(Tension_Axis());
            Mech_Axis_Disable(Yaw_Axis());
        } else {
            Fsm_Axes_Disable_And_Ack();
            s_fsm.output_enabled = false;
        }
        Fault_Clear_Latched();
        s_fsm.manual_release_pending = false;
    } else {
        if (old_mode == DART_MODE_SAFE) {
            /* 回退未完成即离开 SAFE：取消回退，上膛继续完成回 UP */
            s_fsm.retreat_active = false;
            Fsm_Axes_Enable();
            s_fsm.output_enabled = true;
            Fsm_Auto_Zero(now);
        }
        if (old_mode == DART_MODE_SEMI_AUTO) {
            Fsm_Abort();
        }
        if (old_mode == DART_MODE_MANUAL) {
            Fsm_Unload_Abort();
            s_fsm.manual_release_pending = false;
        }
    }
    s_fsm.mode = new_mode;
    (void)Log_Event(LOG_EVT_MODE_CHANGE, (int32_t)new_mode);
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  状态机初始化：SAFE、默认未储能(高拉力兜底防带储能重启误开)、下一发为第 1 发
 */
void Dart_Fsm_Init(void)
{
    s_fsm.mode = DART_MODE_SAFE;
    s_fsm.step = SHOT_IDLE;
    s_fsm.abort_step = SHOT_IDLE;
    s_fsm.step_tick = 0U;
    s_fsm.shot_no = 1U;
    s_fsm.shots_released = 0U;
    s_fsm.energy = ENERGY_RELEASED;
    s_fsm.batch_active = false;
    s_fsm.output_enabled = false;
    s_fsm.last_fire_deny = 0U;
    s_fsm.last_start_deny = 0U;
    s_fsm.manual_release_tick = 0U;
    s_fsm.manual_release_pending = false;
    s_fsm.retreat_active = false;
    s_fsm.retreat_tick = 0U;
    s_fsm.unload_step = UNLOAD_IDLE;
    s_fsm.unload_tick = 0U;
    s_fsm.last_unload_deny = 0U;
    s_fsm.hook_ok = false;
    s_fsm.hook_clear_tick = 0U;
    s_fsm.hook_ask = false;
    s_fsm.hook_ask_tick = 0U;
    s_fsm.auto_zero_done = false;
    s_fsm.preset_pending = false;
    s_fsm.yaw_preset_pending = false;
    s_fsm.drop_shot = 0U;
    s_fsm.manual_feed_act = (uint8_t)FEEDER_ACT_LOWER;
    s_fsm.degrade_mask = 0U;
    s_fsm.aim_vision = false;
    s_fsm.aim_epoch = 0U;
}

/**
 * @brief  每控制周期调用一次(须在 Rc_Cmd_Update 之后、各模块 Step 之前)
 * @param  now 当前时刻 ms
 */
void Dart_Fsm_Step(uint32_t now)
{
    const rc_cmd_t *rc = Rc_Cmd_Get();

    Fsm_Mode_Change(Fsm_Resolve_Mode(rc), now);
    Fsm_Check_Axis_Fault(now);
    Fsm_Single_Side_Check(now);
    Fsm_Energy_Infer();
    Fsm_Hook_Update(now);

    /* 受控回退期间(SAFE 或单侧自动回退)忽略一切遥控与调参操作 */
    if (s_fsm.retreat_active) {
        g_dart_tune.enable = 0U;
        Dart_Tune_Stop();
        Fsm_Safe_Retreat_Run(now);
        return;
    }

    if ((s_fsm.mode == DART_MODE_MANUAL) || (s_fsm.mode == DART_MODE_SEMI_AUTO)) {
        Fsm_Auto_Preset(now);
    }

    switch (s_fsm.mode) {
        case DART_MODE_MANUAL:
            /* 调参接管时忽略遥控手动操作，拨轮下拨退出调参 */
            if ((s_fsm.unload_step == UNLOAD_IDLE) &&
                Dart_Tune_Run(true, (s_fsm.energy == ENERGY_RELEASED) &&
                                    !Fsm_Force_Hooked(now) && !Loader_Is_Single_Side(), now)) {
                if (rc->wheel_evt == RC_WHEEL_EVT_DOWN) {
                    g_dart_tune.enable = 0U;
                    Dart_Tune_Stop();
                }
                break;
            }
            Fsm_Manual_Input(rc, now);
            break;
        case DART_MODE_SEMI_AUTO:
            (void)Dart_Tune_Run(false, false, now);
            Fsm_Semi_Auto_Input(rc, now);
            Fsm_Shot_Run(now);
            break;
        case DART_MODE_AUTO:
            (void)Dart_Tune_Run(false, false, now);
            /* TODO: 裁判协议到手后实现比赛自动流程 */
            break;
        case DART_MODE_SAFE:
        default:
            (void)Dart_Tune_Run(false, false, now);
            break;
    }
}

/**
 * @brief  读取状态机只读信息
 */
const dart_fsm_t *Dart_Fsm_Get(void)
{
    return &s_fsm;
}
