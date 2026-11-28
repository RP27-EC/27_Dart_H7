/**
 ******************************************************************************
 * @file    vision_frame.h
 * @author  RobotPilots 镖架电控
 * @brief   小电脑/视觉帧格式与流式解析(纯逻辑)
 * @version V0.1
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  WARNING: 帧格式 V0 为电控侧预留，尚未与视觉组约定；视觉同版代码
 *  确认前 DART_VISION_ENABLE 必须为 0。
 *  参考 2026 源码(SOF 0xA5 + CRC8 + yaw_error float + target_status + CRC16)，
 *  修正了 2026 中 CRC8 位置不一致的问题(结构体在第 1 字节、校验按第 2 字节)。
 *  全部小端，float 为 IEEE754 单精度。
 *
 *  接收帧(视觉 -> 主控)，VISION_RX_LEN = 10 字节：
 *   0 SOF 0xA5 | 1 seq | 2 CRC8(字节 0~1) | 3~6 yaw_err_deg float
 *   | 7 target_status(0 丢失 1 找到) | 8~9 CRC16(字节 0~7)
 *   yaw_err_deg：目标相对当前瞄准线的偏差 deg，正号与 Yaw 逻辑正向一致
 *   (pos 增大方向)，即 Yaw 往正向转 yaw_err_deg 可对准。
 *
 *  发送帧(主控 -> 视觉)，VISION_TX_LEN = 16 字节：
 *   0 SOF 0xA5 | 1 seq | 2 CRC8(字节 0~1) | 3 mode | 4 step | 5 shot_no
 *   | 6 gate(judge_gate_e) | 7 target(judge_target_e) | 8 aim(yaw_aim_e)
 *   | 9 reserved 0 | 10~13 yaw_deg float | 14~15 CRC16(字节 0~13)
 *  不依赖 HAL，CRC 用 AlgorithmLayer/crc.c(与裁判系统同一套)。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __VISION_FRAME_H
#define __VISION_FRAME_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported macro ------------------------------------------------------------*/
#define VISION_SOF              (0xA5U)   /* 帧起始字节 */
#define VISION_RX_LEN           (10U)     /* 接收帧长 byte */
#define VISION_TX_LEN           (16U)     /* 发送帧长 byte */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  一帧视觉数据(解码后)
 */
typedef struct {
    uint8_t seq;            /* 视觉侧帧序号 0~255 */
    uint8_t found;          /* 1 找到目标 0 丢失 */
    float   yaw_err_deg;    /* 偏差 deg，正=Yaw 正向 */
} vision_rx_t;

/**
 * @brief  回传给视觉的镖架状态
 */
typedef struct {
    uint8_t mode;           /* dart_mode_e */
    uint8_t step;           /* shot_step_e */
    uint8_t shot_no;        /* 下一发 1~4，5=空 */
    uint8_t gate;           /* judge_gate_e */
    uint8_t target;         /* judge_target_e */
    uint8_t aim;            /* yaw_aim_e */
    float   yaw_deg;        /* 当前 Yaw deg */
} vision_tx_t;

/**
 * @brief  流式解析器(定长帧，逐字节找 SOF 重同步)
 */
typedef struct {
    uint8_t  buf[VISION_RX_LEN];  /* 拼帧缓冲 */
    uint8_t  len;                 /* 已缓存字节数 */
    uint32_t frames_ok;           /* 校验通过帧数 */
    uint32_t crc8_err;            /* 帧头 CRC8 错误数 */
    uint32_t crc16_err;           /* 整帧 CRC16 错误数 */
} vision_parser_t;

/**
 * @brief  解析出一帧时的回调
 */
typedef void (*vision_frame_cb_t)(void *ctx, const vision_rx_t *rx);

/* Exported functions --------------------------------------------------------*/
void Vision_Parser_Init(vision_parser_t *p);
void Vision_Parser_Feed(vision_parser_t *p, const uint8_t *data, uint32_t len,
                        vision_frame_cb_t cb, void *ctx);
void Vision_Encode_Rx(const vision_rx_t *rx, uint8_t out[VISION_RX_LEN]);
void Vision_Encode_Tx(const vision_tx_t *tx, uint8_t seq, uint8_t out[VISION_TX_LEN]);

#endif /* __VISION_FRAME_H */
