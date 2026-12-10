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
#include "cmsis_os.h"
#include <stdarg.h>
#include <stdio.h>
#if DART_TF_LOG_ENABLE
#include "RP_Log.h"
#include "rp_log_port.h"
#endif

/* Private macro -------------------------------------------------------------*/
#define LOG_LINE_MAX        (200U)   /* 单条用户内容上限 */

/* Exported variables --------------------------------------------------------*/
volatile log_stat_t g_log_stat;      /* 日志统计 */

/* Private variables ---------------------------------------------------------*/
static const char *const s_evt_name[LOG_EVT_NUM] = {
    "BOOT", "MODE", "STEP", "RELEASED", "MANUAL_RELEASE", "UNLOAD_DONE",
    "SAFE_RETREAT", "FIRE_DENIED", "ABORTED", "FAULT_SET", "FAULT_CLEAR",
    "DEGRADE", "PARK", "PRESET",
};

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
    bool ok = false;
#if DART_TF_LOG_ENABLE
    char buf[LOG_LINE_MAX];
    va_list args;

    va_start(args, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    ok = (g_rp_log.write(&g_rp_log, (RP_LogLevel_t)level, file, line, "%s", buf) == 0);
#else
    (void)level;
    (void)file;
    (void)line;
    (void)fmt;
#endif
    Log_Count(ok);
    return ok;
}

/**
 * @brief  提交一条事件，非阻塞
 * @param  code 事件码
 * @param  arg  事件参数
 * @retval true 已入队
 */
bool Log_Event(log_event_e code, int32_t arg)
{
    log_level_e level = LOG_LVL_INFO;
    const char *name = "UNKNOWN";

    if (code == LOG_EVT_SHOT_RELEASED) {
        taskENTER_CRITICAL();
        g_log_stat.total_shot++;
        taskEXIT_CRITICAL();
    }
    if (code < LOG_EVT_NUM) {
        name = s_evt_name[code];
    }
    if (code == LOG_EVT_FAULT_SET) {
        level = LOG_LVL_ERROR;
    } else if ((code == LOG_EVT_FIRE_DENIED) || (code == LOG_EVT_SHOT_ABORTED)) {
        level = LOG_LVL_WARN;
    }
    return Log_Write(level, "evt", (int)code, "EVT %s arg=%ld", name, (long)arg);
}

/**
 * @brief  后台发送，CommunityTask 调用；串口空闲时发一条
 * @param  now 当前时刻 ms
 */
void Log_Poll(uint32_t now)
{
    (void)now;
#if DART_TF_LOG_ENABLE
    RP_Log_Port_Work();
    g_log_stat.pending = g_rp_log.get_count(&g_rp_log);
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
