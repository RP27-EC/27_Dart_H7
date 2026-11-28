/**
 ******************************************************************************
 * @file    feeder.h
 * @author  RobotPilots 镖架电控
 * @brief   供弹机构：三舵机(剪叉升降 A/B + 储弹限位)
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  1. 供弹拆成三个独立动作，由单发状态机按流程调用：
 *     LOWER 剪叉降下把镖送到导轨；RAISE 剪叉升回接镖位；
 *     DROP  限位放行一枚落入剪叉槽，保持 FEEDER_DROP_OPEN_MS 后立即挡回。
 *  2. 开局：第 1 发在滑块上；DART_FEED_SLOT_PRELOAD=1 时剪叉槽预装第 2 发，
 *     其余在储弹处被限位挡住。第 n 发下拉期间放行下一枚(若储弹处还有)。
 *  3. 无有镖/卡镖传感器：DONE 只表示动作时间已到，不代表镖已到位。
 *  4. 中止：剪叉保持当前脉宽；放行中被中止时下一周期立即挡回限位，
 *     防止储弹处的镖继续落下。中止后需 Ack 或回初始位才能再次动作。
 *  5. DART_FEEDER_CALIBRATED=0 时脉宽为占位值，状态机禁止自动供弹。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __FEEDER_H
#define __FEEDER_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  供弹动作
 */
typedef enum {
    FEEDER_ACT_LOWER = 0,   /* 剪叉降下送镖 */
    FEEDER_ACT_RAISE,       /* 剪叉升回接镖位 */
    FEEDER_ACT_DROP,        /* 储弹放行一枚 */
    FEEDER_ACT_NUM,         /* 动作总数 */
} feeder_act_e;

/**
 * @brief  供弹状态
 */
typedef enum {
    FEEDER_IDLE = 0,    /* 空闲 */
    FEEDER_RUNNING,     /* 执行中 */
    FEEDER_DONE,        /* 动作完成，等待确认 */
    FEEDER_ABORTED,     /* 被中止，等待确认 */
} feeder_status_e;

/* Exported functions --------------------------------------------------------*/
void Feeder_Init(void);
void Feeder_Step(uint32_t now);
bool Feeder_Request(feeder_act_e act, uint32_t now);
bool Feeder_Shot_Needs_Feed(uint8_t shot_no);
bool Feeder_Shot_Needs_Drop(uint8_t shot_no);
bool Feeder_Request_Home(uint32_t now);
void Feeder_Abort(void);
void Feeder_Ack(void);
feeder_status_e Feeder_Get_Status(void);
feeder_act_e Feeder_Get_Act(void);

#endif /* __FEEDER_H */
