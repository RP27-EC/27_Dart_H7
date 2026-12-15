/**
 ******************************************************************************
 * @file    tension.h
 * @author  RobotPilots 镖架电控
 * @brief   变力机构：3508 丝杆滑台调节拉簧预紧(位置模式 / 力闭环)
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  1. 每发先运动到基准位 = 每发基准[发序] + 整体偏置；两者上电取
 *     TENSION_SHOT_POS_TABLE 与 0，可由串口屏在 RAM 中改写(掉电恢复)。
 *  2. g_force_cfg.mode=1 时，到位后由 force_ctrl 按测力反馈有界修正预紧
 *     位置，力就绪后才算变力就绪；mode 在每发开始时冻结，中途改写不影响本发。
 *  3. 位置相同不代表拉力/储能/初速相同；力闭环只在锁止后微调预紧
 *     (单发流程 AIM_TENSION 在 LOCK 之后)。
 *  4. 力环被外部接管(点动、保持、失能、找零、调参)时自动以 AXIS 原因退出。
 *  5. 每发释放时 Tension_Force_Freeze 冻结并写一条逐发力记录到日志。
 *  6. 记忆点(2026-12-10)：Tension_Teach_Shot 把当前位置记成第 N 发(0=四发
 *     都记)基准(扣除整体偏置)，只改 RAM，存 Flash 走 dart_param 保存；
 *     安全档失能时也可记(丝杆自锁)。
 *     Tension_Request_Preset 只按位置去预设点，不启动力闭环，供上电
 *     找零后自动预紧；记忆点只用编码器位置，与测力计无关。
 *     预设表被设置过(Flash 载入、屏写入或示教)Tension_Has_Preset 才为
 *     true，仍是配置表占位值时不自动去。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __TENSION_H
#define __TENSION_H

/* Includes ------------------------------------------------------------------*/
#include "mech_axis.h"
#include "force_ctrl.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  力闭环配置(MemRW3 可改，随 Flash 参数保存)
 */
typedef struct {
    uint8_t       mode;                     /* 0 位置模式 1 力闭环 */
    uint8_t       reserved[3];              /* 对齐保留 */
    float         target_n[DART_SHOT_MAX];  /* 每发目标力 N，0=未配置 */
    float         trim_speed;               /* 修正限速 rpm */
    force_param_t p;                        /* 力环参数 */
} force_cfg_t;

/**
 * @brief  逐发力记录(释放时生成；数据不可用时 valid 置 0，不填假值)
 */
typedef struct {
    uint8_t  shot_no;        /* 发序 1~4 */
    uint8_t  mode;           /* 0位置 1力环 2力环失败降级 */
    uint8_t  state;          /* 释放时力环状态 force_state_e */
    uint8_t  err;            /* 力环原因 force_err_e */
    uint8_t  small_valid;    /* 1:F小 有效 */
    uint8_t  end_valid;      /* 1:释放时反馈有效 */
    uint8_t  backoffs;       /* 回退次数 */
    uint8_t  relocks;        /* 重调次数 */
    float    target_n;       /* 目标力 N */
    float    f_small_n;      /* 上膛前 F小 N(只记录) */
    float    f0_n;           /* 微调前 F大0 N */
    float    f_end_n;        /* 释放时反馈力 N */
    float    f1_n;           /* 释放时第1路 N */
    float    f2_n;           /* 释放时第2路 N */
    int32_t  trim;           /* 累计修正 count */
    int32_t  pos;            /* 释放时预紧位置 count */
    uint32_t ready_to_fire_ms; /* 就绪到释放间隔 ms */
} force_shot_rec_t;

/* Exported variables --------------------------------------------------------*/
extern volatile force_cfg_t g_force_cfg;
extern force_ctrl_t g_force_ctrl;
extern force_shot_rec_t g_force_rec;

/**
 * @brief  记位结果
 */
typedef enum {
    TENSION_TEACH_OK = 0,      /* 已记 */
    TENSION_TEACH_OFFLINE,     /* 电机离线(零点也作废) */
    TENSION_TEACH_NOT_ZEROED,  /* 未找零 */
    TENSION_TEACH_MOVING,      /* 在运动、找零或故障 */
    TENSION_TEACH_RANGE,       /* 发序非法或越软限位 */
} tension_teach_e;

/* Exported functions --------------------------------------------------------*/
void Tension_Init(void);
void Tension_Step(uint32_t now);
mech_axis_t *Tension_Axis(void);
bool Tension_Request_Shot(uint8_t shot_no, uint32_t now);
bool Tension_Is_Ready(void);
bool Tension_Is_Fire_Ready(void);
int32_t Tension_Force_Trim(void);
bool Tension_Force_Failed(void);
bool Tension_Force_Fallback(uint32_t now);
void Tension_Force_Cancel(void);
void Tension_Force_Freeze(uint32_t now);
void Tension_Force_Note_Small(void);
void Tension_Get_Force_Cfg(force_cfg_t *cfg);
void Tension_Apply_Force_Cfg(const force_cfg_t *cfg);
void Tension_Get_Shot_Table(int32_t pos[DART_SHOT_MAX], int32_t *all_pos);
bool Tension_Check_Shot_Table(const int32_t pos[DART_SHOT_MAX], int32_t all_pos);
bool Tension_Set_Shot_Table(const int32_t pos[DART_SHOT_MAX], int32_t all_pos);
bool Tension_Has_Preset(void);
bool Tension_Request_Preset(uint8_t shot_no, uint32_t now);
tension_teach_e Tension_Teach_Shot(uint8_t shot_no);

#endif /* __TENSION_H */
