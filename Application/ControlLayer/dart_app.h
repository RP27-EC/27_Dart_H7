/**
 ******************************************************************************
 * @file    dart_app.h
 * @author  RobotPilots 镖架电控
 * @brief   镖架应用入口：初始化顺序与各任务的周期函数
 * @version V0.1
 * @date    2026-11-02
 ******************************************************************************
 * @attention
 *  任务层只调用本文件接口，保持任务函数为薄壳。
 *  Dart_App_Init 必须在调度器启动前、DRIVER_Init/DEVICE_Init 之后调用。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DART_APP_H
#define __DART_APP_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported functions --------------------------------------------------------*/
/**
 * @brief 复位原因(上电读 RCC 复位标志)
 */
typedef enum {
    DART_RESET_POWER_ON = 0,     /* 上电 */
    DART_RESET_IWDG,             /* 看门狗 */
    DART_RESET_BROWNOUT,         /* 欠压 */
    DART_RESET_SOFT,             /* 软件复位(含调试器) */
    DART_RESET_PIN,              /* 复位键 */
} dart_reset_e;

/**
 * @brief 看门狗统计(看门狗关闭时也统计，用于开启前观察)
 */
typedef struct {
    uint32_t feed_cnt;           /* 存活检查通过次数 */
    uint32_t miss_cnt;           /* 未通过次数 */
    uint32_t miss_mask;          /* 最近一次缺席：1 控制 2 通信 */
    uint32_t long_cnt;           /* 长停顿(写 Flash)次数 */
    uint32_t reset_cause;        /* 本次复位原因 dart_reset_e */
} dart_wdg_stat_t;

/* 任务存活位 */
#define DART_ALIVE_CONTROL   (1UL << 0)   /* ControlTask */
#define DART_ALIVE_COMM      (1UL << 1)   /* CommunityTask */
#define DART_ALIVE_ALL       (DART_ALIVE_CONTROL | DART_ALIVE_COMM)

extern volatile dart_wdg_stat_t g_wdg_stat;

void Dart_App_Init(void);
void Dart_Wdg_Long_Begin(void);
void Dart_Wdg_Long_End(void);
void Dart_App_Control_Step(uint32_t now);
void Dart_App_Monitor_Step(uint32_t now);
void Dart_App_Community_Step(uint32_t now);
void Dart_App_Led_Step(uint32_t now);

#endif /* __DART_APP_H */
