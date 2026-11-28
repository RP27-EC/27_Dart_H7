/**
 ******************************************************************************
 * @file    vision_protocol.h
 * @author  RobotPilots 镖架电控
 * @brief   小电脑/视觉接口(USB CDC)
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  链路：USB OTG HS 内部 FS PHY 的 CDC(PA11/PA12)。帧格式见 vision_frame.h，
 *  V0 为预留，与视觉组同版约定前 DART_VISION_ENABLE 保持 0(此时本模块
 *  不解析、不发送，Vision_Is_Online 恒 false)。
 *  Yaw 误差单位 deg，正方向与 Yaw 逻辑正向一致；只有新帧(seq 计数变化)
 *  才能用于精瞄收敛判定。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __VISION_PROTOCOL_H
#define __VISION_PROTOCOL_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"
#include "vision_frame.h"

/* Exported macro ------------------------------------------------------------*/
#define VISION_RING_LEN         (256U)   /* 接收环形缓冲，2 的幂 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  视觉接入状态(MemRW3 观察)
 */
typedef struct {
    uint8_t  online;         /* 1=VISION_OFFLINE_MS 内有有效帧 */
    uint8_t  found;          /* 最近一帧 1 找到目标 */
    float    yaw_err_deg;    /* 最近一帧偏差 deg */
    uint32_t rx_cnt;         /* 有效帧计数，变化=新帧 */
    uint32_t rx_ms;          /* 最近有效帧时刻 ms */
    uint32_t crc8_err;       /* 帧头错误数 */
    uint32_t crc16_err;      /* 整帧错误数 */
    uint32_t ring_overflow;  /* 环形缓冲溢出字节 */
    uint32_t tx_ok;          /* 回传成功次数 */
    uint32_t tx_busy;        /* 回传时 USB 忙次数 */
} vision_stat_t;

/* Exported variables --------------------------------------------------------*/
extern volatile vision_stat_t g_vision;

/* Exported functions --------------------------------------------------------*/
void Vision_Init(void);
void Vision_Rx(const uint8_t *buf, uint32_t len);
void Vision_Poll(uint32_t now);
bool Vision_Is_Online(void);
bool Vision_Get_Yaw_Error(float *err_deg, uint32_t *rx_cnt);

#endif /* __VISION_PROTOCOL_H */
