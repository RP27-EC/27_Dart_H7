/**
 ******************************************************************************
 * @file    log_text.h
 * @author  RobotPilots 镖架电控
 * @brief   日志事件 -> 中文文字(纯头文件，无 HAL 依赖)
 * @version V2.0
 * @date    2026-12-17
 ******************************************************************************
 * @attention
 *  1. 只由 tf_log.c 与 host_check/check_log_text.c 包含。
 *  2. 本层不引用上层枚举，下标/位号与注释中的枚举一致；枚举增删时必须同步改表，
 *     由 check_log_text 核对。
 *  3. 输出为 UTF-8：.LOG 用记事本、VS Code 可直接看；串口助手须把接收编码
 *     选为 UTF-8，否则中文乱码。
 *  4. 字符串写成 UTF-8 字节转义，注释为原文：ARMCC5 按系统代码页解析，直接
 *     写汉字会编译报错。其它文件的日志中文同样处理。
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
#include <string.h>
#include "tf_log.h"

/* Private macro -------------------------------------------------------------*/
#define LOG_TAB_NUM(tab)    ((uint32_t)(sizeof(tab) / sizeof((tab)[0])))

/* Private variables ---------------------------------------------------------*/
/* 整机模式，下标 dart_mode_e */
static const char *const s_log_mode[] = {
    "\xE5\xAE\x89\xE5\x85\xA8",  /* 安全 */
    "\xE6\x89\x8B\xE5\x8A\xA8",  /* 手动 */
    "\xE5\x8D\x8A\xE8\x87\xAA\xE5\x8A\xA8",  /* 半自动 */
    "\xE8\x87\xAA\xE5\x8A\xA8",  /* 自动 */
};

/* 单发步骤，下标 shot_step_e */
static const char *const s_log_step[] = {
    "\xE7\xA9\xBA\xE9\x97\xB2",  /* 空闲 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE5\x87\x86\xE5\xA4\x87",  /* 上膛准备 */
    "\xE5\x89\xAA\xE5\x8F\x89\xE9\x80\x81\xE9\x95\x96",  /* 剪叉送镖 */
    "\xE8\xB6\x8A\xE8\xBF\x87\xE9\x95\x96",  /* 越过镖 */
    "\xE5\x9B\x9E\xE5\x8B\xBE\xE6\x8C\x82\xE9\x95\x96",  /* 回勾挂镖 */
    "\xE5\x89\xAA\xE5\x8F\x89\xE5\x8D\x87\xE8\xB5\xB7",  /* 剪叉升起 */
    "\xE5\xBF\xAB\xE9\x80\x9F\xE4\xB8\x8A\xE8\x86\x9B",  /* 快速上膛 */
    "\xE6\x85\xA2\xE9\x80\x9F\xE4\xB8\x8B\xE6\x8B\x89",  /* 慢速下拉 */
    "\xE9\x94\x81\xE6\xAD\xA2",  /* 锁止 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE5\x9B\x9E\xE4\xBD\x8D",  /* 上膛回位 */
    "\xE7\x9E\x84\xE5\x87\x86\xE8\xB0\x83\xE5\x8A\x9B",  /* 瞄准调力 */
    "\xE5\xBE\x85\xE5\x8F\x91",  /* 待发 */
    "\xE5\xB7\xB2\xE9\x87\x8A\xE6\x94\xBE",  /* 已释放 */
    "\xE5\xA4\x8D\xE4\xBD\x8D",  /* 复位 */
    "\xE5\xB7\xB2\xE4\xB8\xAD\xE6\xAD\xA2",  /* 已中止 */
};

/* 故障，下标 fault_code_e */
static const char *const s_log_fault[] = {
    "\xE9\x81\xA5\xE6\x8E\xA7\xE7\xA6\xBB\xE7\xBA\xBF",  /* 遥控离线 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE5\xB7\xA6\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* 上膛左电机离线 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE5\x8F\xB3\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* 上膛右电机离线 */
    "\xE5\x8F\x98\xE5\x8A\x9B\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* 变力电机离线 */
    "Yaw\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* Yaw电机离线 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE8\xBD\xB4\xE8\xB6\x85\xE6\x97\xB6\xE6\x88\x96\xE5\xA0\xB5\xE8\xBD\xAC",  /* 上膛轴超时或堵转 */
    "\xE5\x8F\x98\xE5\x8A\x9B\xE8\xBD\xB4\xE8\xB6\x85\xE6\x97\xB6\xE6\x88\x96\xE5\xA0\xB5\xE8\xBD\xAC",  /* 变力轴超时或堵转 */
    "Yaw\xE8\xBD\xB4\xE8\xB6\x85\xE6\x97\xB6\xE6\x88\x96\xE5\xA0\xB5\xE8\xBD\xAC",  /* Yaw轴超时或堵转 */
    "\xE5\x8D\x95\xE5\x8F\x91\xE6\xAD\xA5\xE9\xAA\xA4\xE8\xB6\x85\xE6\x97\xB6",  /* 单发步骤超时 */
    "\xE5\x8A\xA8\xE4\xBD\x9C\xE8\xAF\xB7\xE6\xB1\x82\xE8\xA2\xAB\xE6\x8B\x92",  /* 动作请求被拒 */
    "\xE5\x8A\x9B\xE9\x97\xAD\xE7\x8E\xAF\xE5\xA4\xB1\xE8\xB4\xA5",  /* 力闭环失败 */
    "\xE8\xA7\x86\xE8\xA7\x89\xE7\xB2\xBE\xE7\x9E\x84\xE5\xA4\xB1\xE8\xB4\xA5",  /* 视觉精瞄失败 */
    "CAN\xE5\x90\xAF\xE5\x8A\xA8\xE5\xA4\xB1\xE8\xB4\xA5",  /* CAN启动失败 */
};

/* 发射被拒，下标 = fire_deny_e 位号 */
static const char *const s_log_fire_deny[] = {
    "\xE4\xB8\x8D\xE5\x9C\xA8\xE5\x8D\x8A\xE8\x87\xAA\xE5\x8A\xA8\xE6\xA1\xA3",  /* 不在半自动档 */
    "\xE9\x81\xA5\xE6\x8E\xA7\xE7\xA6\xBB\xE7\xBA\xBF",  /* 遥控离线 */
    "\xE6\x9C\x89\xE6\x95\x85\xE9\x9A\x9C",  /* 有故障 */
    "\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* 电机离线 */
    "\xE6\x9C\xAA\xE6\x89\xBE\xE9\x9B\xB6",  /* 未找零 */
    "\xE6\x92\x92\xE6\x94\xBE\xE5\x99\xA8\xE6\x9C\xAA\xE9\x94\x81\xE6\xAD\xA2",  /* 撒放器未锁止 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE6\xB2\xA1\xE5\x9B\x9E\xE4\xBD\x8D",  /* 上膛没回位 */
    "Yaw\xE6\xB2\xA1\xE5\x88\xB0\xE4\xBD\x8D",  /* Yaw没到位 */
    "\xE5\x8F\x98\xE5\x8A\x9B\xE6\xB2\xA1\xE5\x88\xB0\xE4\xBD\x8D",  /* 变力没到位 */
    "\xE4\xBE\x9B\xE5\xBC\xB9\xE6\x9C\xAA\xE7\xBB\x93\xE6\x9D\x9F",  /* 供弹未结束 */
    "\xE8\xA3\x81\xE5\x88\xA4\xE4\xB8\x8D\xE5\x85\x81\xE8\xAE\xB8",  /* 裁判不允许 */
    "\xE7\xBC\xBA\xE5\x8F\x8C\xE6\x8E\xA7\xE4\xBB\xB6\xE7\xA1\xAE\xE8\xAE\xA4",  /* 缺双控件确认 */
};

/* 启动被拒，下标 = start_deny_e 位号 */
static const char *const s_log_start_deny[] = {
    "\xE6\x9C\xAA\xE6\x89\xBE\xE9\x9B\xB6",  /* 未找零 */
    "\xE5\x82\xA8\xE8\x83\xBD\xE6\x9C\xAA\xE7\xA1\xAE\xE8\xAE\xA4",  /* 储能未确认 */
    "\xE5\xB7\xB2\xE5\x82\xA8\xE8\x83\xBD",  /* 已储能 */
    "\xE5\x9B\x9B\xE5\x8F\x91\xE5\xB7\xB2\xE6\x89\x93\xE5\xAE\x8C",  /* 四发已打完 */
    "\xE6\x9C\x89\xE6\x95\x85\xE9\x9A\x9C",  /* 有故障 */
    "\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* 电机离线 */
    "\xE4\xBE\x9B\xE5\xBC\xB9\xE6\x9C\xAA\xE7\xBB\x93\xE6\x9D\x9F",  /* 供弹未结束 */
    "\xE4\xBE\x9B\xE5\xBC\xB9\xE4\xB8\xAD\xE6\x96\xAD\xE8\xBF\x87",  /* 供弹中断过 */
    "\xE4\xBE\x9B\xE5\xBC\xB9\xE6\x9C\xAA\xE6\xA0\x87\xE5\xAE\x9A",  /* 供弹未标定 */
    "\xE6\xB5\x8B\xE5\x8A\x9B\xE6\x96\xAD\xEF\xBC\x8C\xE6\x9C\xAA\xE7\xA1\xAE\xE8\xAE\xA4\xE6\xB2\xA1\xE6\x89\xA3\xE7\x9D\x80",  /* 测力断，未确认没扣着 */
};

/* 卸力/长按打开被拒，下标 = unload_deny_e 位号 */
static const char *const s_log_unload_deny[] = {
    "\xE4\xB8\x8A\xE8\x86\x9B\xE6\x9C\xAA\xE6\x89\xBE\xE9\x9B\xB6",  /* 上膛未找零 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE7\x94\xB5\xE6\x9C\xBA\xE7\xA6\xBB\xE7\xBA\xBF",  /* 上膛电机离线 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE6\x88\x96\xE5\x8F\x98\xE5\x8A\x9B\xE6\x95\x85\xE9\x9A\x9C",  /* 上膛或变力故障 */
    "\xE5\x8F\x98\xE5\x8A\x9B\xE6\x9C\xAA\xE6\x89\xBE\xE9\x9B\xB6",  /* 变力未找零 */
    "\xE6\x8B\x89\xE5\x8A\x9B\xE4\xBD\x8E\xE6\x9C\xAA\xE6\x89\xA3\xE4\xBD\x8F",  /* 拉力低未扣住 */
    "\xE6\x8B\x89\xE5\x8A\x9B\xE9\xAB\x98\xE7\x96\x91\xE6\x89\xA3\xE4\xBD\x8F",  /* 拉力高疑扣住 */
    "\xE6\xB5\x8B\xE5\x8A\x9B\xE6\x97\xA0\xE6\x95\x88",  /* 测力无效 */
    "\xE4\xB8\x8A\xE8\x86\x9B\xE4\xB8\x8D\xE5\x9C\xA8\xE9\xA1\xB6\xE9\x83\xA8",  /* 上膛不在顶部 */
};
#define LOG_OPEN_DENY_MASK  (0xE0U)   /* 上表第 5~7 位只属于长按打开 */

/* 力环失败，下标 force_err_e */
static const char *const s_log_force_err[] = {
    "\xE5\x8E\x9F\xE5\x9B\xA0\xE6\x9C\xAA\xE7\x9F\xA5",  /* 原因未知 */
    "\xE5\x8F\x82\xE6\x95\xB0\xE6\x9C\xAA\xE9\x85\x8D\xE7\xBD\xAE",  /* 参数未配置 */
    "\xE6\xB5\x8B\xE5\x8A\x9B\xE6\x97\xA0\xE6\x95\x88",  /* 测力无效 */
    "\xE8\xB0\x83\xE8\x8A\x82\xE8\xB6\x85\xE6\x97\xB6",  /* 调节超时 */
    "\xE4\xBF\xAE\xE6\xAD\xA3\xE8\xB6\x85\xE9\x99\x90",  /* 修正超限 */
    "\xE5\x9B\x9E\xE9\x80\x80\xE8\xBF\x87\xE5\xA4\x9A",  /* 回退过多 */
    "\xE9\x87\x8D\xE8\xB0\x83\xE8\xBF\x87\xE5\xA4\x9A",  /* 重调过多 */
    "\xE8\xBD\xB4\xE8\xA2\xAB\xE6\x8B\x92",  /* 轴被拒 */
    "\xE5\xB7\xB2\xE5\x8F\x96\xE6\xB6\x88",  /* 已取消 */
};

/* 比赛降级，下标 = dart_degrade_e 位号 */
static const char *const s_log_degrade[] = {
    "\xE5\x8F\x98\xE5\x8A\x9B\xE6\x94\xB9\xE7\x94\xA8\xE9\xA2\x84\xE8\xAE\xBE",  /* 变力改用预设 */
    "Yaw\xE6\x94\xB9\xE7\x94\xA8\xE9\xA2\x84\xE8\xAE\xBE",  /* Yaw改用预设 */
};

/* 复位原因，下标 dart_reset_e */
static const char *const s_log_reset[] = {
    "\xE4\xB8\x8A\xE7\x94\xB5",  /* 上电 */
    "\xE7\x9C\x8B\xE9\x97\xA8\xE7\x8B\x97\xE5\xA4\x8D\xE4\xBD\x8D",  /* 看门狗复位 */
    "\xE6\xAC\xA0\xE5\x8E\x8B\xE5\xA4\x8D\xE4\xBD\x8D",  /* 欠压复位 */
    "\xE8\xBD\xAF\xE4\xBB\xB6\xE5\xA4\x8D\xE4\xBD\x8D",  /* 软件复位 */
    "\xE5\xA4\x8D\xE4\xBD\x8D\xE9\x94\xAE\xE5\xA4\x8D\xE4\xBD\x8D",  /* 复位键复位 */
};

/* 执行结果 / 回退起止，下标 = arg */
static const char *const s_log_result[] = { "\xE8\xA2\xAB\xE6\x8B\x92", "\xE6\x89\xA7\xE8\xA1\x8C" };  /* 被拒 | 执行 */
static const char *const s_log_retreat[] = { "\xE7\xBB\x93\xE6\x9D\x9F", "\xE5\xBC\x80\xE5\xA7\x8B" };  /* 结束 | 开始 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  "标题：名称"；下标越界时写出数字
 */
static void Log_Name_Text(char *out, size_t len, const char *title, uint32_t idx,
                          const char *const *tab, uint32_t num)
{
    if (idx < num) {
        (void)snprintf(out, len, "%s\xEF\xBC\x9A%s", title, tab[idx]);  /* %s：%s */
    } else {
        (void)snprintf(out, len, "%s\xEF\xBC\x9A\xE6\x9C\xAA\xE7\x9F\xA5(%lu)", title, (unsigned long)idx);  /* %s：未知(%lu) */
    }
}

/**
 * @brief  "标题(掩码)：原因、原因"，列出全部原因；表中没有的位写"未知位N"
 * @note   只在整条原因放得下时才追加，放不下写"等"，不会截出半个汉字；
 *         掩码数字在前面，始终完整。
 */
static void Log_Mask_Text(char *out, size_t len, const char *title, uint32_t mask,
                          const char *const *tab, uint32_t num)
{
    static const char etc[] = "\xE7\xAD\x89";  /* 等 */
    char     extra[24];
    size_t   pos;
    uint32_t i;
    bool     first = true;
    int      n = snprintf(out, len, "%s(%lu)\xEF\xBC\x9A", title, (unsigned long)mask);  /* %s(%lu)： */

    if ((n < 0) || ((size_t)n >= len)) {
        return;
    }
    pos = (size_t)n;
    for (i = 0U; i < 32U; i++) {
        const char *sep = first ? "" : "\xE3\x80\x81";  /* 、 */
        const char *name = extra;

        if ((mask & (1UL << i)) == 0U) {
            continue;
        }
        if (i < num) {
            name = tab[i];
        } else {
            (void)snprintf(extra, sizeof(extra), "\xE6\x9C\xAA\xE7\x9F\xA5\xE4\xBD\x8D%lu", (unsigned long)i);  /* 未知位%lu */
        }
        /* sizeof(etc) 含结尾 0，给"等"留位 */
        if ((pos + strlen(sep) + strlen(name) + sizeof(etc)) > len) {
            if ((pos + sizeof(etc)) <= len) {
                memcpy(&out[pos], etc, sizeof(etc));
            }
            return;
        }
        pos += (size_t)snprintf(&out[pos], len - pos, "%s%s", sep, name);
        first = false;
    }
}

/**
 * @brief  一条事件 -> 中文一行
 * @param  out 输出缓冲，len 须大于 0
 */
static void Log_Event_Text(char *out, size_t len, log_event_e code, int32_t arg)
{
    uint32_t idx = (uint32_t)arg;

    switch (code) {
    case LOG_EVT_BOOT:
        (void)snprintf(out, len, "\xE5\xBC\x80\xE6\x9C\xBA\xEF\xBC\x9A\xE5\x9B\xBA\xE4\xBB\xB6V%lu.%lu.%lu", (unsigned long)((idx >> 16) & 0xFFU),  /* 开机：固件V%lu.%lu.%lu */
                       (unsigned long)((idx >> 8) & 0xFFU), (unsigned long)(idx & 0xFFU));
        break;
    case LOG_EVT_MODE_CHANGE:
        Log_Name_Text(out, len, "\xE5\x88\x87\xE6\x8D\xA2\xE6\xA8\xA1\xE5\xBC\x8F", idx, s_log_mode, LOG_TAB_NUM(s_log_mode));  /* 切换模式 */
        break;
    case LOG_EVT_SHOT_STEP:
        Log_Name_Text(out, len, "\xE6\xB5\x81\xE7\xA8\x8B", idx, s_log_step, LOG_TAB_NUM(s_log_step));  /* 流程 */
        break;
    case LOG_EVT_SHOT_RELEASED:
        (void)snprintf(out, len, "\xE7\xAC\xAC%ld\xE5\x8F\x91\xEF\xBC\x9A\xE5\xB7\xB2\xE5\x8F\x91\xE5\x87\xBA\xE9\x87\x8A\xE6\x94\xBE\xE5\x91\xBD\xE4\xBB\xA4", (long)arg);  /* 第%ld发：已发出释放命令 */
        break;
    case LOG_EVT_MANUAL_RELEASE:
        (void)snprintf(out, len, "\xE6\x89\x8B\xE5\x8A\xA8\xE6\x89\x93\xE5\xBC\x80\xE6\x92\x92\xE6\x94\xBE\xE5\x99\xA8(\xE5\xBD\x93\xE5\x89\x8D\xE7\xAC\xAC%ld\xE5\x8F\x91)", (long)arg);  /* 手动打开撒放器(当前第%ld发) */
        break;
    case LOG_EVT_UNLOAD_DONE:
        (void)snprintf(out, len, "\xE5\x8D\xB8\xE5\x8A\x9B\xE5\xAE\x8C\xE6\x88\x90");  /* 卸力完成 */
        break;
    case LOG_EVT_SAFE_RETREAT:
        Log_Name_Text(out, len, "\xE6\x96\xAD\xE5\x8A\x9B\xE5\x89\x8D\xE9\x80\x81\xE5\x9B\x9E\xE4\xB8\x8A\xE8\x86\x9B", idx, s_log_retreat, LOG_TAB_NUM(s_log_retreat));  /* 断力前送回上膛 */
        break;
    case LOG_EVT_FIRE_DENIED:
        Log_Mask_Text(out, len, "\xE4\xB8\x8D\xE8\x83\xBD\xE5\x8F\x91\xE5\xB0\x84", idx, s_log_fire_deny, LOG_TAB_NUM(s_log_fire_deny));  /* 不能发射 */
        break;
    case LOG_EVT_SHOT_ABORTED:
        Log_Name_Text(out, len, "\xE6\xB5\x81\xE7\xA8\x8B\xE4\xB8\xAD\xE6\xAD\xA2\xEF\xBC\x8C\xE5\x81\x9C\xE5\x9C\xA8", idx, s_log_step, LOG_TAB_NUM(s_log_step));  /* 流程中止，停在 */
        break;
    case LOG_EVT_FAULT_SET:
        Log_Name_Text(out, len, "\xE6\x95\x85\xE9\x9A\x9C", idx, s_log_fault, LOG_TAB_NUM(s_log_fault));  /* 故障 */
        break;
    case LOG_EVT_FAULT_CLEAR:
        Log_Name_Text(out, len, "\xE6\x95\x85\xE9\x9A\x9C\xE6\x81\xA2\xE5\xA4\x8D", idx, s_log_fault, LOG_TAB_NUM(s_log_fault));  /* 故障恢复 */
        break;
    case LOG_EVT_DEGRADE:
        Log_Mask_Text(out, len, "\xE9\x99\x8D\xE7\xBA\xA7\xE7\xBB\xA7\xE7\xBB\xAD", idx, s_log_degrade, LOG_TAB_NUM(s_log_degrade));  /* 降级继续 */
        break;
    case LOG_EVT_PARK:
        Log_Name_Text(out, len, "\xE6\x94\xB6\xE6\x9C\xBA", idx, s_log_result, LOG_TAB_NUM(s_log_result));  /* 收机 */
        break;
    case LOG_EVT_PRESET:
        Log_Name_Text(out, len, "\xE6\x89\xBE\xE9\x9B\xB6\xE5\x90\x8E\xE5\x8E\xBB\xE8\xAE\xB0\xE5\xBF\x86\xE7\x82\xB9", idx, s_log_result, LOG_TAB_NUM(s_log_result));  /* 找零后去记忆点 */
        break;
    case LOG_EVT_START_DENIED:
        Log_Mask_Text(out, len, "\xE4\xB8\x8D\xE8\x83\xBD\xE5\x90\xAF\xE5\x8A\xA8", idx, s_log_start_deny, LOG_TAB_NUM(s_log_start_deny));  /* 不能启动 */
        break;
    case LOG_EVT_UNLOAD_DENIED:
        Log_Mask_Text(out, len, ((idx & LOG_OPEN_DENY_MASK) != 0U) ? "\xE4\xB8\x8D\xE8\x83\xBD\xE6\x89\x93\xE5\xBC\x80\xE6\x92\x92\xE6\x94\xBE\xE5\x99\xA8" : "\xE4\xB8\x8D\xE8\x83\xBD\xE5\x8D\xB8\xE5\x8A\x9B",  /* 不能打开撒放器 | 不能卸力 */
                      idx, s_log_unload_deny, LOG_TAB_NUM(s_log_unload_deny));
        break;
    case LOG_EVT_FORCE_FAIL:
        Log_Name_Text(out, len, "\xE5\x8A\x9B\xE9\x97\xAD\xE7\x8E\xAF\xE5\xA4\xB1\xE8\xB4\xA5", idx, s_log_force_err, LOG_TAB_NUM(s_log_force_err));  /* 力闭环失败 */
        break;
    case LOG_EVT_RESET:
        Log_Name_Text(out, len, "\xE5\xA4\x8D\xE4\xBD\x8D\xE5\x8E\x9F\xE5\x9B\xA0", idx, s_log_reset, LOG_TAB_NUM(s_log_reset));  /* 复位原因 */
        break;
    default:
        (void)snprintf(out, len, "\xE6\x9C\xAA\xE7\x9F\xA5\xE4\xBA\x8B\xE4\xBB\xB6%d(%ld)", (int)code, (long)arg);  /* 未知事件%d(%ld) */
        break;
    }
}

#endif /* __LOG_TEXT_H */
