/**
 ******************************************************************************
 * @file    yaw.h
 * @author  RobotPilots 镖架电控
 * @brief   平 Yaw 瞄准轴：2006(CAN2 0x204)
 * @version V0.1
 * @date    2026-11-02
 ******************************************************************************
 * @attention
 *  对外角度单位 deg，0deg 为找零基准；设计行程 0~18deg，基地约 15.8deg，
 *  均为机械设计值，未标定。deg->count 用 YAW_COUNT_PER_DEG。
 *  视觉修正由 Yaw_Vision_Trim_Deg 提供，未接入时为 0。
 *  第 n 发目标 = 预设角[n] + 整体偏置 + 视觉修正；预设角与偏置可由串口屏
 *  在 RAM 中改写(Yaw_Set_Shot_Table)，掉电恢复 YAW_SHOT_DEG_TABLE。
 *  目标变化后旧的就绪状态立即失效(由 Request_Move 重置到位计时)。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __YAW_H
#define __YAW_H

/* Includes ------------------------------------------------------------------*/
#include "mech_axis.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  视觉精瞄状态
 */
typedef enum {
    YAW_AIM_IDLE = 0,    /* 未进行 */
    YAW_AIM_RUN,         /* 进行中 */
    YAW_AIM_DONE,        /* 已收敛，修正量已锁定 */
    YAW_AIM_FAIL,        /* 超时/离线/轴故障 */
} yaw_aim_e;

/* Exported functions --------------------------------------------------------*/
void Yaw_Init(void);
void Yaw_Step(uint32_t now);
mech_axis_t *Yaw_Axis(void);
bool Yaw_Request_Deg(float deg, uint32_t now);
bool Yaw_Request_Shot(uint8_t shot_no, uint32_t now);
void Yaw_Get_Shot_Table(float deg[DART_SHOT_MAX], float *all_deg);
bool Yaw_Check_Shot_Table(const float deg[DART_SHOT_MAX], float all_deg);
bool Yaw_Set_Shot_Table(const float deg[DART_SHOT_MAX], float all_deg);
void Yaw_Jog_Deg(float delta_deg);
float Yaw_Get_Deg(void);
bool Yaw_Is_Ready(void);
bool Yaw_Is_Fire_Ready(void);
float Yaw_Vision_Trim_Deg(void);
bool Yaw_Aim_Wanted(void);
bool Yaw_Aim_Start(uint32_t now);
void Yaw_Aim_Cancel(void);
yaw_aim_e Yaw_Aim_Get(void);
uint32_t Yaw_Aim_Epoch(void);

#endif /* __YAW_H */
