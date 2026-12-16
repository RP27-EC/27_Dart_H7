/**
 ******************************************************************************
 * @file    tf_log.c
 * @author  RobotPilots 镖架电控
 * @brief   事件日志实现(RP_Log 后端)
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  ControlTask、MonitorTask(经 Fault)、CommunityTask 都会调用；入队由 RP_Log
 *  关中断保护，统计计数用临界区。调用者栈需留约 600 B(两级 256 B 格式化缓冲)。
 *  DART_TF_LOG_ENABLE=0 时只计数，不发送。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "tf_log.h"
#include "log_text.h"
#include "cmsis_os.h"
#include "main.h"
#include <stdarg.h>
#include <stdio.h>
#if DART_TF_LOG_ENABLE
#include "RP_Log.h"
#include "rp_log_port.h"
#endif

/* Private macro -------------------------------------------------------------*/
#define LOG_LINE_MAX        (200U)   /* 单条用户内容上限 */
#define LOG_SEND_DELAY_MS   (2000U)  /* 上电后等日志板就绪再发；实测 1.66 s 起的日志能存下 */

/* Exported variables --------------------------------------------------------*/
volatile log_stat_t g_log_stat;      /* 日志统计 */

/* Private variables ---------------------------------------------------------*/
static log_rec_t s_rec[LOG_REC_MAX];   /* 最近事件环 */
static uint32_t  s_rec_total;          /* 累计记录条数 */

/* Private functions ---------------------------------------------------------*/
static void Log_Count(bool ok)
{
    taskENTER_CRITICAL();
    if (ok) {
        g_log_stat.queued++;
    } else {
        g_log_stat.dropped++;
    }
    taskEXIT_CRITICAL();
}

/**
 * @brief  已格式化的一行入队并计数
 * @retval true 已入队
 */
static bool Log_Submit(log_level_e level, const char *file, int line, const char *text)
{
    bool ok = false;

#if DART_TF_LOG_ENABLE
    ok = (g_rp_log.write(&g_rp_log, (RP_LogLevel_t)level, file, line, "%s", text) == 0);
#else
    (void)level;
    (void)file;
    (void)line;
    (void)text;
#endif
    Log_Count(ok);
    return ok;
}

/**
 * @brief  记入最近事件环；步骤、模式切换等正常事件不记
 */
static void Log_Rec_Push(log_event_e code, int32_t arg)
{
    log_rec_t *rec;

    if ((code == LOG_EVT_SHOT_STEP) || (code == LOG_EVT_MODE_CHANGE) ||
        (((code == LOG_EVT_PARK) || (code == LOG_EVT_PRESET)) && (arg == 1)) ||
        ((code == LOG_EVT_SAFE_RETREAT) && (arg == 0))) {
        return;
    }
    taskENTER_CRITICAL();
    rec = &s_rec[s_rec_total % LOG_REC_MAX];
    rec->ms = HAL_GetTick();
    rec->arg = arg;
    rec->code = (uint8_t)code;
    s_rec_total++;
    taskEXIT_CRITICAL();
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  日志模块初始化(调度器启动前)
 */
void Log_Init(void)
{
    g_log_stat.queued = 0U;
    g_log_stat.dropped = 0U;
    g_log_stat.total_shot = 0U;
    g_log_stat.pending = 0U;
#if DART_TF_LOG_ENABLE
    g_rp_log.config_param.output_range = RP_LOG_OUTPUT_FATAL_TO_INFO;
    g_rp_log.config_param.use_timestamp = 1U;
    g_rp_log.config_param.rtt_use_color = 0U;
#endif
}

/**
 * @brief  格式化一条自由日志并入队，非阻塞
 * @retval true 已入队
 */
bool Log_Write(log_level_e level, const char *file, int line, const char *fmt, ...)
{
#if DART_TF_LOG_ENABLE
    char buf[LOG_LINE_MAX];
    va_list args;

    va_start(args, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    return Log_Submit(level, file, line, buf);
#else
    (void)fmt;
    return Log_Submit(level, file, line, "");
#endif
}

/**
 * @brief  提交一条事件，非阻塞；参数同时写成文字(见 log_text.h)
 * @param  code 事件码
 * @param  arg  事件参数
 * @retval true 已入队
 */
bool Log_Event(log_event_e code, int32_t arg)
{
    log_level_e level = LOG_LVL_INFO;
    char buf[LOG_LINE_MAX];

    if (code == LOG_EVT_SHOT_RELEASED) {
        taskENTER_CRITICAL();
        g_log_stat.total_shot++;
        taskEXIT_CRITICAL();
    }
    Log_Rec_Push(code, arg);
    if ((code == LOG_EVT_FAULT_SET) || (code == LOG_EVT_FORCE_FAIL)) {
        level = LOG_LVL_ERROR;
    } else if ((code == LOG_EVT_FIRE_DENIED) || (code == LOG_EVT_SHOT_ABORTED) ||
               (code == LOG_EVT_START_DENIED) || (code == LOG_EVT_UNLOAD_DENIED)) {
        level = LOG_LVL_WARN;
    }
    Log_Event_Text(buf, sizeof(buf), code, arg);
    return Log_Submit(level, "evt", (int)code, buf);
}

/**
 * @brief  后台发送，CommunityTask 调用；串口空闲时发一条
 * @note   上电 LOG_SEND_DELAY_MS 内只排队不发，此间约 14 条，队列 16 条
 * @param  now 当前时刻 ms(上电起计)
 */
void Log_Poll(uint32_t now)
{
#if DART_TF_LOG_ENABLE
    static bool s_send_on = false;   /* 已过等待时间，之后不再判断 */

    if (now >= LOG_SEND_DELAY_MS) {
        s_send_on = true;
    }
    if (s_send_on) {
        RP_Log_Port_Work();
    }
    g_log_stat.pending = g_rp_log.get_count(&g_rp_log);
#else
    (void)now;
#endif
}

/**
 * @brief  读取累计释放命令次数(本次上电)
 */
uint32_t Log_Get_Total_Shot_Count(void)
{
    return g_log_stat.total_shot;
}

/**
 * @brief  读取丢弃条数
 */
uint32_t Log_Get_Drop_Count(void)
{
    return g_log_stat.dropped;
}

/**
 * @brief  累计记录条数(只增，用于判断有无新事件)
 */
uint32_t Log_Rec_Total(void)
{
    return s_rec_total;
}

/**
 * @brief  读取最近第 back 条事件，0 为最新
 * @retval false 没有这一条
 */
bool Log_Rec_Get(uint32_t back, log_rec_t *rec)
{
    bool ok = false;

    taskENTER_CRITICAL();
    if ((back < s_rec_total) && (back < LOG_REC_MAX)) {
        *rec = s_rec[(s_rec_total - 1U - back) % LOG_REC_MAX];
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}
