/**
 ******************************************************************************
 * @file    servo.c
 * @author  RobotPilots 镖架电控
 * @brief   位置型舵机设备对象
 * @version V0.2
 * @date    2026-12-10
 ******************************************************************************
 * @attention
 *  1. 脉宽写入集中在 Servo_Output_All，由 ControlTask 每周期调用一次。
 *  2. V0.2：调试接管 g_servo_debug 的准入由 dart_app 在状态机之后
 *     每周期经 Servo_Debug_Permit 下发；角度初值改为各路上电脉宽。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "servo.h"

/* Private variables ---------------------------------------------------------*/
/* NOTE: 上电初始脉宽：撒放器锁止，供弹舵机在初始位 */
static servo_t s_servo[SERVO_NUM] = {
    [SERVO_TRIGGER] = {
        .ch = PWM_SERVO_CH1,
        .pulse_min = DART_SERVO_PULSE_MIN,
        .pulse_max = DART_SERVO_PULSE_MAX,
        .pulse_init = TRIGGER_PULSE_LOCK,
    },
    [SERVO_LIFT_A] = {
        .ch = PWM_SERVO_CH2,
        .pulse_min = DART_SERVO_PULSE_MIN,
        .pulse_max = DART_SERVO_PULSE_MAX,
        .pulse_init = FEEDER_LIFT_A_PULSE_HOME,
    },
    [SERVO_LIFT_B] = {
        .ch = PWM_SERVO_CH3,
        .pulse_min = DART_SERVO_PULSE_MIN,
        .pulse_max = DART_SERVO_PULSE_MAX,
        .pulse_init = FEEDER_LIFT_B_PULSE_HOME,
    },
    [SERVO_STOPPER] = {
        .ch = PWM_SERVO_CH4,
        .pulse_min = DART_SERVO_PULSE_MIN,
        .pulse_max = DART_SERVO_PULSE_MAX,
        .pulse_init = FEEDER_STOP_PULSE_LOCK,
    },
};

#if SERVO_DEBUG_ENABLE
/* NOTE: 初值取上电脉宽，只写 enable=1 不动作 */
volatile servo_debug_t g_servo_debug = {
    .enable    = 0U,
    .angle_deg = {
        SERVO_PULSE_TO_DEG(TRIGGER_PULSE_LOCK),
        SERVO_PULSE_TO_DEG(FEEDER_LIFT_A_PULSE_HOME),
        SERVO_PULSE_TO_DEG(FEEDER_LIFT_B_PULSE_HOME),
        SERVO_PULSE_TO_DEG(FEEDER_STOP_PULSE_LOCK),
    },
    .trig_block = 0U,
};

static bool s_debug_allow;          /* 当前允许接管 */
static bool s_debug_trigger_allow;  /* 允许接管撒放器 */

/**
 * @brief  270° 舵机角度换算为脉宽
 * @param  angle_deg 目标角度 °，超出 0~270 被限幅
 * @retval 脉宽 µs，范围 DART_SERVO_PULSE_MIN~MAX
 */
static uint16_t Servo_Angle_To_Pulse(float angle_deg)
{
    float span_us = (float)(DART_SERVO_PULSE_MAX - DART_SERVO_PULSE_MIN);

    /* NOTE: 取反写法同时把 NaN 限到 0° */
    if (!(angle_deg > 0.0f)) {
        angle_deg = 0.0f;
    }
    if (angle_deg > SERVO_DEBUG_RANGE_DEG) {
        angle_deg = SERVO_DEBUG_RANGE_DEG;
    }
    return (uint16_t)((float)DART_SERVO_PULSE_MIN
                      + angle_deg / SERVO_DEBUG_RANGE_DEG * span_us + 0.5f);
}
#endif

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  舵机对象初始化并立即输出初始脉宽
 * @param  无
 * @retval 无
 * @note   须在 PWM_Servo_Init 之后调用
 */
void Servo_Init(void)
{
    uint8_t servo_index;

    for (servo_index = 0U; servo_index < (uint8_t)SERVO_NUM; servo_index++) {
        s_servo[servo_index].pulse_now = s_servo[servo_index].pulse_init;
        s_servo[servo_index].settle_ms = 0U;
        s_servo[servo_index].set_tick  = 0U;
    }
    Servo_Output_All();
}

/**
 * @brief  下发舵机目标脉宽
 * @param  id        舵机编号
 * @param  pulse_us  目标脉宽 µs，超出范围被限幅
 * @param  settle_ms 推定到位所需时间 ms
 * @param  now       当前时刻 ms
 * @retval 无
 * @note   脉宽不变时不刷新计时，避免重复调用使到位时间被无限推迟
 */
void Servo_Set_Pulse(servo_id_e id, uint16_t pulse_us, uint32_t settle_ms, uint32_t now)
{
    servo_t *servo;

    if (id >= SERVO_NUM) {
        return;
    }
    servo = &s_servo[id];
    if (pulse_us < servo->pulse_min) {
        pulse_us = servo->pulse_min;
    }
    if (pulse_us > servo->pulse_max) {
        pulse_us = servo->pulse_max;
    }
    if (pulse_us == servo->pulse_now) {
        return;
    }
    servo->pulse_now = pulse_us;
    servo->settle_ms = settle_ms;
    servo->set_tick  = now;
}

/**
 * @brief  按时间推定舵机是否到位
 * @param  id  舵机编号
 * @param  now 当前时刻 ms
 * @retval true 已超过等待时间
 */
bool Servo_Is_Settled(servo_id_e id, uint32_t now)
{
    if (id >= SERVO_NUM) {
        return false;
    }
    return Dart_Time_Elapsed(now, s_servo[id].set_tick, s_servo[id].settle_ms);
}

/**
 * @brief  读取舵机当前输出脉宽
 * @param  id 舵机编号
 * @retval 脉宽 µs
 */
uint16_t Servo_Get_Pulse(servo_id_e id)
{
    if (id >= SERVO_NUM) {
        return 0U;
    }
    return s_servo[id].pulse_now;
}

/**
 * @brief  下发调试接管准入(每控制周期在状态机之后、Servo_Output_All 之前调用)
 * @param  allow         true 允许接管(安全档且不在受控回退中)
 * @param  trigger_allow true 允许接管撒放器(储能不是 STORED)
 * @retval 无
 * @note   不允许时立即清 enable，回到安全档后须重新写 enable=1，
 *         避免拨回安全档的瞬间舵机突然转到之前写的角度。
 *         比赛配置(SERVO_DEBUG_ENABLE=0)下为空函数。
 */
void Servo_Debug_Permit(bool allow, bool trigger_allow)
{
#if SERVO_DEBUG_ENABLE
    s_debug_allow = allow;
    s_debug_trigger_allow = allow && trigger_allow;
    if (!allow) {
        g_servo_debug.enable = 0U;
    }
#else
    (void)allow;
    (void)trigger_allow;
#endif
}

/**
 * @brief  把全部舵机当前脉宽写入 PWM
 * @param  无
 * @retval 无
 * @note   测试模式下 g_servo_debug.enable=1 且准入时改按调试角度输出，
 *         只覆盖输出，不改 pulse_now，退出后立即恢复状态机脉宽。
 *         WARNING: 撒放器被接管时状态机并不知道，储能推定可能与实物不符；
 *         接管撒放器前确认滑台没有被锁住储能。
 */
void Servo_Output_All(void)
{
    uint8_t  servo_index;
    uint16_t pulse_us;
#if SERVO_DEBUG_ENABLE
    bool on = s_debug_allow && (g_servo_debug.enable != 0U);

    g_servo_debug.trig_block = (on && !s_debug_trigger_allow) ? 1U : 0U;
#endif

    for (servo_index = 0U; servo_index < (uint8_t)SERVO_NUM; servo_index++) {
        pulse_us = s_servo[servo_index].pulse_now;
#if SERVO_DEBUG_ENABLE
        if (on && ((servo_index != (uint8_t)SERVO_TRIGGER) || s_debug_trigger_allow)) {
            pulse_us = Servo_Angle_To_Pulse(g_servo_debug.angle_deg[servo_index]);
        }
        g_servo_debug.pulse_us[servo_index] = pulse_us;
#endif
        PWM_Servo_Set_Pulse(s_servo[servo_index].ch, pulse_us);
    }
}
