/**
 ******************************************************************************
 * @file    tf_log.h
 * @author  RobotPilots 镖架电控
 * @brief   事件日志：RP_Log 环形缓冲 + UART7 DMA 发往 RP_Log 外置 TF 小板
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  硬件：RP_Log 外置小板(STM32F103 + TF 卡座)，主控 UART7 PE8 TX 发送，
 *  115200 8N1，RX 不接；小板 V 脚要 5V，取自 UART7 GH 口。
 *  上游库见 RP_Log.c(MIT，许可见 RP_Log_LICENSE.txt)，H7 适配与 C 板/H7
 *  测试工程 RP_Log_H7_Test 相同。
 *  1. Log_Event / Log_Write 只格式化并入队(关中断拷贝约 256 B)，不等待串口；
 *     队列 16 条，满时丢弃并计 drop。不得在中断中调用。
 *  2. Log_Poll 在 CommunityTask 调用，串口空闲时 DMA 发送一条。
 *  3. 每行格式：[ms][等级][文件:行号]: 内容；事件行为
 *     "EVT <名称> arg=<值> <说明>"，拒绝类列出全部原因(文字表见 log_text.h)。
 *  4. "释放次数"只表示发出释放命令，不等于实际出膛、裁判出镖或命中。
 *     累计次数只在 RAM，掉电丢失，以 TF 卡日志为准。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __TF_LOG_H
#define __TF_LOG_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  日志事件码
 */
typedef enum {
    LOG_EVT_BOOT = 0,         /* 上电，arg=固件版本 */
    LOG_EVT_MODE_CHANGE,      /* 模式切换，arg=新模式 */
    LOG_EVT_SHOT_STEP,        /* 单发步骤，arg=步骤 */
    LOG_EVT_SHOT_RELEASED,    /* 已发出释放命令，arg=发序 */
    LOG_EVT_MANUAL_RELEASE,   /* 人工释放，arg=当前发序 */
    LOG_EVT_UNLOAD_DONE,      /* 人工卸力完成，arg=0 */
    LOG_EVT_SAFE_RETREAT,     /* SAFE 受控回退，arg=1开始/0结束 */
    LOG_EVT_FIRE_DENIED,      /* 释放被拒，arg=原因掩码 */
    LOG_EVT_SHOT_ABORTED,     /* 流程中止，arg=步骤 */
    LOG_EVT_FAULT_SET,        /* 故障出现，arg=故障码 */
    LOG_EVT_FAULT_CLEAR,      /* 故障恢复，arg=故障码 */
    LOG_EVT_DEGRADE,          /* 比赛降级，arg=降级位 */
    LOG_EVT_PARK,             /* 收机，arg=1执行/0拒绝 */
    LOG_EVT_PRESET,           /* 找零后去记忆点 1执行/0拒绝 */
    LOG_EVT_START_DENIED,     /* 启动被拒，arg=原因掩码 */
    LOG_EVT_UNLOAD_DENIED,    /* 卸力被拒，arg=原因掩码 */
    LOG_EVT_FORCE_FAIL,       /* 力环失败，arg=force_err_e */
    LOG_EVT_RESET,            /* 非上电复位，arg=dart_reset_e */
    LOG_EVT_NUM,              /* 事件总数 */
} log_event_e;

/**
 * @brief  日志等级(与 RP_LogLevel_t 数值一致)
 */
typedef enum {
    LOG_LVL_ERROR = 1,        /* 错误 */
    LOG_LVL_WARN  = 2,        /* 警告 */
    LOG_LVL_INFO  = 3,        /* 信息 */
} log_level_e;

/**
 * @brief  日志统计(MemRW3 观察)
 */
typedef struct {
    uint32_t queued;          /* 成功入队条数 */
    uint32_t dropped;         /* 队满/关闭丢弃条数 */
    uint32_t total_shot;      /* 本次上电释放命令次数 */
    uint16_t pending;         /* 队列中待发条数 */
    uint16_t reserved;        /* 保留 */
} log_stat_t;

/**
 * @brief  最近事件(RAM，断电清空，供串口屏显示)
 */
typedef struct {
    uint32_t ms;              /* 发生时刻 ms */
    int32_t  arg;             /* 事件参数 */
    uint8_t  code;            /* 事件码 log_event_e */
} log_rec_t;

#define LOG_REC_MAX  (32U)    /* 最近事件条数，够翻 5 页 */

/* Exported variables --------------------------------------------------------*/
extern volatile log_stat_t g_log_stat;

/* Exported macro ------------------------------------------------------------*/
/* 自由格式日志，自动带调用处文件名与行号 */
#define Log_Printf(level, ...)   Log_Write((level), __FILE__, __LINE__, __VA_ARGS__)

/* Exported functions --------------------------------------------------------*/
void Log_Init(void);
bool Log_Event(log_event_e code, int32_t arg);
bool Log_Write(log_level_e level, const char *file, int line, const char *fmt, ...);
void Log_Poll(uint32_t now);
uint32_t Log_Get_Total_Shot_Count(void);
uint32_t Log_Get_Drop_Count(void);
uint32_t Log_Rec_Total(void);
bool Log_Rec_Get(uint32_t back, log_rec_t *rec);

#endif /* __TF_LOG_H */
