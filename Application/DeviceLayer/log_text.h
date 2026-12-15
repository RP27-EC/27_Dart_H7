/**
 ******************************************************************************
 * @file    log_text.h
 * @author  RobotPilots 镖架电控
 * @brief   日志事件参数 -> 英文可读文字(纯头文件，无 HAL 依赖)
 * @version V1.0
 * @date    2026-12-16
 ******************************************************************************
 * @attention
 *  1. 只由 tf_log.c 与 host_check/check_log_text.c 包含。
 *  2. 本层不引用上层枚举，下标/位号与注释中的枚举一致；枚举增删时必须同步改表，
 *     由 check_log_text 核对。
 *  3. 全部用 ASCII，串口助手和 .LOG 文件不受编码影响。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __LOG_TEXT_H
#define __LOG_TEXT_H

/* Includes ------------------------------------------------------------------*/
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "tf_log.h"

/* Private macro -------------------------------------------------------------*/
#define LOG_TAB_NUM(tab)    ((uint32_t)(sizeof(tab) / sizeof((tab)[0])))

/* Private variables ---------------------------------------------------------*/
/* 事件名，下标 log_event_e */
static const char *const s_evt_name[] = {
    "BOOT", "MODE", "STEP", "RELEASED", "MANUAL_RELEASE", "UNLOAD_DONE",
    "SAFE_RETREAT", "FIRE_DENIED", "ABORTED", "FAULT_SET", "FAULT_CLEAR",
    "DEGRADE", "PARK", "PRESET", "START_DENIED", "UNLOAD_DENIED", "FORCE_FAIL", "RESET",
};

/* 整机模式，下标 dart_mode_e */
static const char *const s_log_mode[] = {
    "SAFE", "MANUAL", "SEMI_AUTO", "AUTO",
};

/* 单发步骤，下标 shot_step_e */
static const char *const s_log_step[] = {
    "IDLE", "LOAD_PREP", "FEED_LOWER", "HOOK_PASS", "HOOK_BACK", "FEED_RAISE",
    "LOAD_MID", "LOAD_DOWN", "LOCK", "LOAD_RETURN", "AIM_TENSION", "ARMED",
    "FIRING", "RESET", "ABORTED",
};

/* 故障，下标 fault_code_e */
static const char *const s_log_fault[] = {
    "RC_OFFLINE", "LOADER_L_OFFLINE", "LOADER_R_OFFLINE", "TENSION_OFFLINE",
    "YAW_OFFLINE", "LOADER_AXIS", "TENSION_AXIS", "YAW_AXIS", "SHOT_TIMEOUT",
    "SHOT_REQUEST_REJECT", "FORCE_LOOP", "VISION_AIM", "CAN_INIT",
};

/* 释放被拒，下标 = fire_deny_e 位号 */
static const char *const s_log_fire_deny[] = {
    "MODE", "RC_OFFLINE", "FAULT", "MOTOR_OFFLINE", "NOT_ZEROED", "TRIGGER_NOT_LOCKED",
    "LOADER_NOT_UP", "YAW_NOT_READY", "TENSION_NOT_READY", "FEEDER_BUSY", "JUDGE", "NO_CONFIRM",
};

/* 启动被拒，下标 = start_deny_e 位号 */
static const char *const s_log_start_deny[] = {
    "NOT_ZEROED", "ENERGY_UNKNOWN", "ENERGY_STORED", "MAGAZINE_EMPTY", "FAULT",
    "MOTOR_OFFLINE", "FEEDER_BUSY", "FEED_BROKEN", "FEED_UNCALIBRATED",
};

/* 卸力/长按打开被拒，下标 = unload_deny_e 位号 */
static const char *const s_log_unload_deny[] = {
    "LOADER_NOT_ZEROED", "LOADER_OFFLINE", "AXIS_FAULT", "TENSION_NOT_ZEROED",
    "FORCE_LOW_NOT_HOOKED", "FORCE_HIGH_HOOKED", "FORCE_INVALID", "LOADER_NOT_UP",
};

/* 力环失败，下标 force_err_e */
static const char *const s_log_force_err[] = {
    "NONE", "PARAM", "SENSOR", "TIMEOUT", "TRIM_LIMIT", "BACKOFF", "RELOCK", "AXIS", "CANCEL",
};

/* 比赛降级，下标 = dart_degrade_e 位号 */
static const char *const s_log_degrade[] = {
    "FORCE", "VISION",
};

/* 复位原因，下标 dart_reset_e */
static const char *const s_log_reset[] = {
    "POWER_ON", "IWDG", "BROWNOUT", "SOFT", "PIN",
};

/* 执行结果 / 回退起止，下标 = arg */
static const char *const s_log_result[] = { "DENIED", "OK" };
static const char *const s_log_retreat[] = { "END", "START" };

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  原因掩码 -> "A|B|C"，列出全部原因；表中没有的位写 BITn
 * @note   放不下时截断，仍以 '\0' 结尾；arg 数字在前面，不会丢
 */
static void Log_Mask_Text(char *out, size_t len, uint32_t mask, const char *const *tab, uint32_t num)
{
    size_t   pos = 0U;
    uint32_t i;

    for (i = 0U; (i < 32U) && (pos < len); i++) {
        const char *sep = (pos == 0U) ? "" : "|";
        int n;

        if ((mask & (1UL << i)) == 0U) {
            continue;
        }
        if (i < num) {
            n = snprintf(&out[pos], len - pos, "%s%s", sep, tab[i]);
        } else {
            n = snprintf(&out[pos], len - pos, "%sBIT%lu", sep, (unsigned long)i);
        }
        if (n < 0) {
            return;
        }
        pos += (size_t)n;
    }
}

/**
 * @brief  一条事件 -> "EVT 名称 arg=数字 说明"；没有说明的事件只到数字
 * @param  out 输出缓冲，len 须大于 0
 */
static void Log_Event_Text(char *out, size_t len, log_event_e code, int32_t arg)
{
    const char *const *tab = NULL;   /* 名称表 */
    uint32_t num = 0U;               /* 表长 */
    bool     is_mask = false;        /* arg 为位掩码 */
    uint32_t idx = (uint32_t)arg;
    int      n;

    n = snprintf(out, len, "EVT %s arg=%ld",
                 ((uint32_t)code < LOG_TAB_NUM(s_evt_name)) ? s_evt_name[code] : "UNKNOWN", (long)arg);
    if ((n < 0) || (((size_t)n + 1U) >= len)) {
        return;
    }

    switch (code) {
    case LOG_EVT_BOOT:
        (void)snprintf(&out[n], len - (size_t)n, " V%lu.%lu.%lu", (unsigned long)((idx >> 16) & 0xFFU),
                       (unsigned long)((idx >> 8) & 0xFFU), (unsigned long)(idx & 0xFFU));
        return;
    case LOG_EVT_MODE_CHANGE:
        tab = s_log_mode;
        num = LOG_TAB_NUM(s_log_mode);
        break;
    case LOG_EVT_SHOT_STEP:
    case LOG_EVT_SHOT_ABORTED:
        tab = s_log_step;
        num = LOG_TAB_NUM(s_log_step);
        break;
    case LOG_EVT_FAULT_SET:
    case LOG_EVT_FAULT_CLEAR:
        tab = s_log_fault;
        num = LOG_TAB_NUM(s_log_fault);
        break;
    case LOG_EVT_FIRE_DENIED:
        tab = s_log_fire_deny;
        num = LOG_TAB_NUM(s_log_fire_deny);
        is_mask = true;
        break;
    case LOG_EVT_START_DENIED:
        tab = s_log_start_deny;
        num = LOG_TAB_NUM(s_log_start_deny);
        is_mask = true;
        break;
    case LOG_EVT_UNLOAD_DENIED:
        tab = s_log_unload_deny;
        num = LOG_TAB_NUM(s_log_unload_deny);
        is_mask = true;
        break;
    case LOG_EVT_DEGRADE:
        tab = s_log_degrade;
        num = LOG_TAB_NUM(s_log_degrade);
        is_mask = true;
        break;
    case LOG_EVT_FORCE_FAIL:
        tab = s_log_force_err;
        num = LOG_TAB_NUM(s_log_force_err);
        break;
    case LOG_EVT_RESET:
        tab = s_log_reset;
        num = LOG_TAB_NUM(s_log_reset);
        break;
    case LOG_EVT_PARK:
    case LOG_EVT_PRESET:
        tab = s_log_result;
        num = LOG_TAB_NUM(s_log_result);
        break;
    case LOG_EVT_SAFE_RETREAT:
        tab = s_log_retreat;
        num = LOG_TAB_NUM(s_log_retreat);
        break;
    default:
        return;
    }

    if (is_mask) {
        if (idx != 0U) {
            out[n] = ' ';
            out[n + 1] = '\0';
            Log_Mask_Text(&out[n + 1], len - (size_t)n - 1U, idx, tab, num);
        }
    } else {
        (void)snprintf(&out[n], len - (size_t)n, " %s", (idx < num) ? tab[idx] : "?");
    }
}

#endif /* __LOG_TEXT_H */
