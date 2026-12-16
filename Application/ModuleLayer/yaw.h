/**
 ******************************************************************************
 * @file    yaw.h
 * @author  RobotPilots 镖架电控
 * @brief   平 Yaw 瞄准轴：2006(CAN2 0x204)
 * @version V0.2
 * @date    2026-12-16
 ******************************************************************************
 * @attention
 *  对外单位为丝杠移动的 mm，0 为最右(找零点)，往左为正；两端硬限位
 *  相距约 89.6~91.3 mm(2026-12-16 手转)。mm->count 用 YAW_CNT_PER_MM。
 *  视觉修正由 Yaw_Vision_Trim_Mm 提供，未接入时为 0。
 *  第 n 发目标 = 预设位置[n] + 整体偏置 + 视觉修正；预设位置与偏置可由串口屏
 *  在 RAM 中改写(Yaw_Set_Shot_Table)，或用 Yaw_Teach_Shot 记当前位置；
 *  未存 Flash 时掉电恢复 YAW_SHOT_MM_TABLE。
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

/**
 * @brief  记位结果
 */
typedef enum {
    YAW_TEACH_OK = 0,      /* 已记 */
    YAW_TEACH_OFFLINE,     /* 电机离线(零点也作废) */
    YAW_TEACH_NOT_ZEROED,  /* 未找零 */
    YAW_TEACH_MOVING,      /* 在运动、找零或故障 */
    YAW_TEACH_RANGE,       /* 发序非法或越软限位 */
} yaw_teach_e;

/* Exported functions --------------------------------------------------------*/
void Yaw_Init(void);
void Yaw_Step(uint32_t now);
mech_axis_t *Yaw_Axis(void);
bool Yaw_Request_Mm(float mm, uint32_t now);
bool Yaw_Request_Shot(uint8_t shot_no, uint32_t now);
void Yaw_Get_Shot_Table(float mm[DART_SHOT_MAX], float *all_mm);
bool Yaw_Check_Shot_Table(const float mm[DART_SHOT_MAX], float all_mm);
bool Yaw_Set_Shot_Table(const float mm[DART_SHOT_MAX], float all_mm);
bool Yaw_Request_Preset(uint8_t shot_no, uint32_t now);
yaw_teach_e Yaw_Teach_Shot(uint8_t shot_no);
void Yaw_Jog_Mm(float delta_mm);
float Yaw_Get_Mm(void);
float Yaw_Get_Deg(void);
bool Yaw_Is_Ready(void);
bool Yaw_Is_Fire_Ready(void);
float Yaw_Vision_Trim_Mm(void);
bool Yaw_Aim_Wanted(void);
bool Yaw_Aim_Start(uint32_t now);
void Yaw_Aim_Cancel(void);
yaw_aim_e Yaw_Aim_Get(void);
uint32_t Yaw_Aim_Epoch(void);

#endif /* __YAW_H */
