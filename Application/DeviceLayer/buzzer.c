/**
 ******************************************************************************
 * @file    buzzer.c
 * @author  RobotPilots 镖架电控
 * @brief   板载蜂鸣器上电提示音实现
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  提示音是一串"响/停"时长(ms)，以 0 结束，第 1 段为响。
 *  只在 LedTask 中调用，单写者，不需要临界区。
 *  不在 Buzzer_Init 里开始计时：初始化发生在调度器启动前，
 *  首次 Buzzer_Step 时才记起始时刻，保证每段时长准确。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "buzzer.h"
#include "drv_tim.h"

/* Private macro -------------------------------------------------------------*/
#define BUZZER_SEG_MAX      (4U)   /* 提示音最多段数 */

/* Private variables ---------------------------------------------------------*/
/* 上电提示音时序 ms：响,停,响，0 结束 */
static const uint16_t s_boot_seq[BUZZER_SEG_MAX] = { 100U, 100U, 100U, 0U };

static bool     s_started;    /* 已开始播放 */
static bool     s_done;       /* 已播放完 */
static uint8_t  s_seg;        /* 当前段号 */
static uint32_t s_seg_tick;   /* 当前段开始 ms */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  开关蜂鸣器输出
 */
static void Buzzer_Output(bool on)
{
#if DART_BUZZER_ENABLE
    if (on) {
        buzzer_on(BUZZER_PSC, BUZZER_PWM);
    } else {
        buzzer_off();
    }
#else
    (void)on;
    buzzer_off();
#endif
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  蜂鸣器初始化：静音，等待首次 Buzzer_Step 播放上电提示音
 */
void Buzzer_Init(void)
{
    s_started = false;
    s_done = false;
    s_seg = 0U;
    s_seg_tick = 0U;
    buzzer_off();
}

/**
 * @brief  周期推进上电提示音，LedTask 调用
 * @param  now 当前时刻 ms
 */
void Buzzer_Step(uint32_t now)
{
    if (s_done) {
        return;
    }
    if (!s_started) {
        s_started = true;
        s_seg = 0U;
        s_seg_tick = now;
        Buzzer_Output(true);
        return;
    }
    if (!Dart_Time_Elapsed(now, s_seg_tick, s_boot_seq[s_seg])) {
        return;
    }
    s_seg++;
    if ((s_seg >= BUZZER_SEG_MAX) || (s_boot_seq[s_seg] == 0U)) {
        s_done = true;
        Buzzer_Output(false);
        return;
    }
    s_seg_tick = now;
    Buzzer_Output((s_seg % 2U) == 0U);
}
