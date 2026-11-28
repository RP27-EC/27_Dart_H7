/**
 ******************************************************************************
 * @file    feeder.c
 * @author  RobotPilots 镖架电控
 * @brief   供弹机构实现(三舵机)
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  脉宽与时间全部为占位值(脉宽相同 = 舵机不动)，舵机到货后人工标定。
 *  流程依据用户 2026-11-28 对新机构的说明，见 docs/状态机说明.md。
 *  NOTE: 每次只放行一枚取决于放行保持时间和机构，须实测确认。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "feeder.h"
#include "servo.h"

/* Private variables ---------------------------------------------------------*/
static feeder_status_e s_feeder_status;
static feeder_act_e    s_act;            /* 当前/最近动作 */
static uint8_t         s_phase;          /* 放行：0 放行中 1 挡回中 */
static uint32_t        s_phase_tick;     /* 本阶段开始 ms */
static bool            s_close_pending;  /* 中止后待挡回限位 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  两只剪叉同时下发(连续写入，减小两侧相位差)
 */
static void Feeder_Set_Lift(bool down, uint32_t now)
{
    Servo_Set_Pulse(SERVO_LIFT_A, down ? FEEDER_LIFT_A_PULSE_DOWN : FEEDER_LIFT_A_PULSE_HOME,
                    FEEDER_LIFT_MOVE_MS, now);
    Servo_Set_Pulse(SERVO_LIFT_B, down ? FEEDER_LIFT_B_PULSE_DOWN : FEEDER_LIFT_B_PULSE_HOME,
                    FEEDER_LIFT_MOVE_MS, now);
}

/**
 * @brief  储弹限位
 */
static void Feeder_Set_Stopper(bool open, uint32_t now)
{
    Servo_Set_Pulse(SERVO_STOPPER, open ? FEEDER_STOP_PULSE_OPEN : FEEDER_STOP_PULSE_LOCK,
                    open ? FEEDER_DROP_OPEN_MS : FEEDER_DROP_CLOSE_MS, now);
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  供弹初始化
 */
void Feeder_Init(void)
{
    s_feeder_status = FEEDER_IDLE;
    s_act = FEEDER_ACT_RAISE;
    s_phase = 0U;
    s_phase_tick = 0U;
    s_close_pending = false;
}

/**
 * @brief  周期推进动作
 * @param  now 当前时刻 ms
 */
void Feeder_Step(uint32_t now)
{
    if (s_close_pending) {
        /* 放行中被中止：立即挡回 */
        s_close_pending = false;
        Feeder_Set_Stopper(false, now);
    }
    if (s_feeder_status != FEEDER_RUNNING) {
        return;
    }
    switch (s_act) {
        case FEEDER_ACT_LOWER:
        case FEEDER_ACT_RAISE:
            if (Dart_Time_Elapsed(now, s_phase_tick, FEEDER_LIFT_MOVE_MS)) {
                s_feeder_status = FEEDER_DONE;
            }
            break;
        case FEEDER_ACT_DROP:
            if ((s_phase == 0U) && Dart_Time_Elapsed(now, s_phase_tick, FEEDER_DROP_OPEN_MS)) {
                Feeder_Set_Stopper(false, now);
                s_phase = 1U;
                s_phase_tick = now;
            } else if ((s_phase == 1U) && Dart_Time_Elapsed(now, s_phase_tick, FEEDER_DROP_CLOSE_MS)) {
                s_feeder_status = FEEDER_DONE;
            } else {
                /* 等待 */
            }
            break;
        case FEEDER_ACT_NUM:
        default:
            s_feeder_status = FEEDER_ABORTED;
            break;
    }
}

/**
 * @brief  开始一个供弹动作
 * @param  act 动作
 * @param  now 当前时刻 ms
 * @retval false 动作非法，或上一个动作未结束/未确认
 */
bool Feeder_Request(feeder_act_e act, uint32_t now)
{
    if ((act >= FEEDER_ACT_NUM) || (s_feeder_status != FEEDER_IDLE)) {
        return false;
    }
    s_act = act;
    s_phase = 0U;
    s_phase_tick = now;
    s_feeder_status = FEEDER_RUNNING;
    switch (act) {
        case FEEDER_ACT_LOWER:
            Feeder_Set_Lift(true, now);
            break;
        case FEEDER_ACT_RAISE:
            Feeder_Set_Lift(false, now);
            break;
        case FEEDER_ACT_DROP:
        default:
            Feeder_Set_Stopper(true, now);
            break;
    }
    return true;
}

/**
 * @brief  第 shot_no 发是否需要剪叉送镖并勾镖
 * @param  shot_no 发序 1~4
 * @retval true 第 2~4 发
 */
bool Feeder_Shot_Needs_Feed(uint8_t shot_no)
{
    return (shot_no >= 2U) && (shot_no <= DART_SHOT_MAX);
}

/**
 * @brief  第 shot_no 发下拉期间是否需要放行下一枚进剪叉槽
 * @param  shot_no 发序 1~4
 * @retval true 下一发存在且不是开局预装在剪叉槽里的那一枚
 */
bool Feeder_Shot_Needs_Drop(uint8_t shot_no)
{
    /* 第 n 发放行第 n+1 枚 */
    return (shot_no >= (uint8_t)(1U + DART_FEED_SLOT_PRELOAD)) && (shot_no < DART_SHOT_MAX);
}

/**
 * @brief  三只供弹舵机回初始位(剪叉升起、限位挡住)
 * @param  now 当前时刻 ms
 * @retval false 动作执行中，拒绝
 * @note   同时清除 DONE/ABORTED，作为人工处理完成的确认
 */
bool Feeder_Request_Home(uint32_t now)
{
    if (s_feeder_status == FEEDER_RUNNING) {
        return false;
    }
    Feeder_Set_Lift(false, now);
    Feeder_Set_Stopper(false, now);
    s_close_pending = false;
    s_act = FEEDER_ACT_RAISE;
    s_feeder_status = FEEDER_IDLE;
    return true;
}

/**
 * @brief  中止：剪叉保持当前脉宽；放行中则下一周期挡回限位
 */
void Feeder_Abort(void)
{
    if (s_feeder_status != FEEDER_RUNNING) {
        return;
    }
    if (s_act == FEEDER_ACT_DROP) {
        s_close_pending = true;
    }
    s_feeder_status = FEEDER_ABORTED;
}

/**
 * @brief  确认 DONE/ABORTED，回到 IDLE
 */
void Feeder_Ack(void)
{
    if ((s_feeder_status == FEEDER_DONE) || (s_feeder_status == FEEDER_ABORTED)) {
        s_feeder_status = FEEDER_IDLE;
    }
}

/**
 * @brief  读取供弹状态
 */
feeder_status_e Feeder_Get_Status(void)
{
    return s_feeder_status;
}

/**
 * @brief  读取当前/最近动作
 */
feeder_act_e Feeder_Get_Act(void)
{
    return s_act;
}
