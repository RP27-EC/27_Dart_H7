/**
 ******************************************************************************
 * @file    screen_protocol.h
 * @author  RobotPilots 镖架电控
 * @brief   串口屏接口(TJC4827T143_011，屏工程 Screen/RP27_Dart_Screen.HMI)
 * @version V1.3
 * @date    2026-12-12
 ******************************************************************************
 * @attention
 *  1. 链路：妙板 USART10 PE3 TX / PE2 RX(4 针 GH 口，带 5V)，115200 8N1；
 *     接收 DMA 空闲中断，
 *     发送 DMA(缓冲在 AXI SRAM)。帧格式见 screen_frame.h。
 *  2. 已接通：总览、偏置(每发 + 整体，安全档顺带存 Flash)、故障、记录、
 *     检查、系统页，以及提示信息。
 *  3. 调参只在单发流程空闲(SHOT_IDLE)时接受，范围按 Yaw/变力 当前软限位
 *     整组检查，任一越限则整组不改；只改下一发的目标，不会让机构立即运动。
 *  4. 主控每 SCREEN_STATUS_PERIOD_MS 推送一次状态并写 lk=3，屏端每秒减 1，
 *     减到 0 显示 NO LINK。
 *
 * Copyright 2026 RobotPilots
 *
 * 修改日志：
 *  V0.1 2026-11-02 桩
 *  V1.0 2026-11-17 接通变力/Yaw 调参与状态显示
 *  V1.1 2026-11-17 串口由 USART1 改为 USART10
 *  V1.2 2026-12-10 0x20 动作 11~14：记变力当前位置为第 1~4 发基准
 *  V1.3 2026-12-12 页面按场景重排：故障/记录/检查替换上膛/舵机/力控
 ******************************************************************************
 */
#ifndef __SCREEN_PROTOCOL_H
#define __SCREEN_PROTOCOL_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  调参请求结果(MemRW3 观察用)
 */
typedef enum {
    SCREEN_RES_NONE = 0,     /* 未收到 */
    SCREEN_RES_OK,           /* 已应用 */
    SCREEN_RES_BUSY,         /* 单发流程未空闲，拒绝 */
    SCREEN_RES_RANGE,        /* 越限，拒绝 */
    SCREEN_RES_LEN,          /* 载荷长度错误 */
    SCREEN_RES_UNSUPPORTED,  /* 命令暂未接 */
    SCREEN_RES_NOT_ZEROED,   /* 该轴未找零，拒绝记位 */
    SCREEN_RES_OFFLINE,      /* 该轴电机离线，拒绝记位 */
    SCREEN_RES_MOVING,       /* 该轴未停稳或故障，拒绝记位 */
} screen_res_e;

/**
 * @brief  串口屏统计(只读)
 */
typedef struct {
    uint32_t rx_bytes;       /* 收到字节数 */
    uint32_t rx_overflow;    /* 环形缓冲溢出丢字节数 */
    uint32_t frames;         /* 有效帧数 */
    uint32_t crc_err;        /* CRC 错误帧数 */
    uint32_t len_err;        /* 长度非法帧数 */
    uint32_t apply_ok;       /* 调参已应用次数 */
    uint32_t apply_reject;   /* 调参被拒次数 */
    uint32_t tx_frames;      /* 已发起发送次数 */
    uint32_t tx_err;         /* 发起发送失败次数 */
    uint32_t last_rx_ms;     /* 最近有效帧时刻 ms */
    uint8_t  page;           /* 屏当前页面 ID */
    uint8_t  last_cmd;       /* 最近有效帧命令 */
    uint8_t  last_result;    /* 最近调参结果 screen_res_e */
} screen_stat_t;

/* Exported variables --------------------------------------------------------*/
extern volatile screen_stat_t g_screen_stat;

/* Exported functions --------------------------------------------------------*/
void Screen_Init(void);
void Screen_Rx(const uint8_t *buf, uint16_t len);
void Screen_Poll(uint32_t now);

#endif /* __SCREEN_PROTOCOL_H */
