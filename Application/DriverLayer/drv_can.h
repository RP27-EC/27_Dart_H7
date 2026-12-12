/**
 ******************************************************************************
 * @file    drv_can.h
 * @author  RobotPilots 镖架电控
 * @brief   FDCAN 驱动(经典 CAN 帧)：过滤器、接收分发、发送
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  1. STM32H723 只有 FDCAN 外设。DJI C620/C610 电调只认经典 CAN 2.0，
 *     因此 fdcan.c 配成 FDCAN_FRAME_CLASSIC、1 Mbps，发送固定用
 *     FDCAN_CLASSIC_CAN + BRS_OFF + 8 字节，不发送 CAN FD 帧。
 *  2. 只启用 FDCAN1(上膛 L/R、变力)与 FDCAN2(Yaw)；FDCAN3 预留不初始化。
 *  3. CAN_HandleTypeDef 映射为 FDCAN_HandleTypeDef，供沿用的 RM_motor
 *     电机组结构体使用。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_CAN_H
#define __DRV_CAN_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include "rp_driver_config.h"
#include <stdbool.h>

/* Exported macro ------------------------------------------------------------*/
#define CAN_HandleTypeDef  FDCAN_HandleTypeDef  /* RM_motor 兼容 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 发送统计(只增不减，供 MemRW3/Ozone 观察)
 */
typedef struct {
    uint32_t tx_ok;        /* 成功进入发送 FIFO 次数 */
    uint32_t tx_fail;      /* 进入发送 FIFO 失败次数 */
    uint32_t rx_cnt;       /* 收到并分发的帧数 */
    uint32_t bus_off;      /* 进入 Bus-Off 次数 */
    uint32_t init_err;     /* 启动失败步骤，0=正常，1~5 见 drv_can.c */
} drv_can_stat_t;

/* Exported variables --------------------------------------------------------*/
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern volatile drv_can_stat_t g_can1_stat;
extern volatile drv_can_stat_t g_can2_stat;

/* Exported functions --------------------------------------------------------*/
void CAN_Filter_Init(void);
bool CAN_Init_Ok(void);
HAL_StatusTypeDef CAN_SendData(CAN_HandleTypeDef *hcan, uint32_t stdId, uint8_t *dat);
void CAN1_rxDataHandler(uint32_t canId, uint8_t *rxBuf);
void CAN2_rxDataHandler(uint32_t canId, uint8_t *rxBuf);

#endif /* __DRV_CAN_H */
