/**
 ******************************************************************************
 * @file    vision_frame.c
 * @author  RobotPilots 镖架电控
 * @brief   小电脑/视觉帧格式与流式解析(纯逻辑)
 * @version V0.1
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  格式见 vision_frame.h。Vision_Encode_Rx 只给上位机检查和视觉侧
 *  对照使用，固件不发送接收帧。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "vision_frame.h"
#include "crc.h"
#include <string.h>

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  丢弃缓冲前 n 字节，并把后续字节前移到下一个 SOF
 */
static void Vision_Parser_Drop(vision_parser_t *p, uint8_t n)
{
    uint8_t i;

    if (n > p->len) {
        n = p->len;
    }
    memmove(p->buf, &p->buf[n], (size_t)(p->len - n));
    p->len = (uint8_t)(p->len - n);
    /* 重同步：从第一个 SOF 开始保留 */
    for (i = 0U; (i < p->len) && (p->buf[i] != VISION_SOF); i++) {
    }
    if (i > 0U) {
        memmove(p->buf, &p->buf[i], (size_t)(p->len - i));
        p->len = (uint8_t)(p->len - i);
    }
}

/**
 * @brief  缓冲已满一帧时校验并解码
 */
static void Vision_Parser_Try(vision_parser_t *p, vision_frame_cb_t cb, void *ctx)
{
    vision_rx_t rx;

    if (Verify_CRC8_Check_Sum(p->buf, 3U) == 0U) {
        p->crc8_err++;
        Vision_Parser_Drop(p, 1U);
        return;
    }
    if (p->len < VISION_RX_LEN) {
        return;
    }
    if (Verify_CRC16_Check_Sum(p->buf, VISION_RX_LEN) == 0U) {
        p->crc16_err++;
        Vision_Parser_Drop(p, 1U);
        return;
    }
    rx.seq = p->buf[1];
    memcpy(&rx.yaw_err_deg, &p->buf[3], sizeof(float));
    rx.found = (p->buf[7] != 0U) ? 1U : 0U;
    p->frames_ok++;
    if (cb != NULL) {
        cb(ctx, &rx);
    }
    Vision_Parser_Drop(p, VISION_RX_LEN);
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  解析器初始化
 */
void Vision_Parser_Init(vision_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

/**
 * @brief  喂入任意长度字节流，每解析出一帧调用一次 cb
 * @param  p    解析器
 * @param  data 字节流
 * @param  len  长度 byte
 * @param  cb   帧回调，可为 NULL
 * @param  ctx  回调上下文
 */
void Vision_Parser_Feed(vision_parser_t *p, const uint8_t *data, uint32_t len,
                        vision_frame_cb_t cb, void *ctx)
{
    uint32_t i;

    for (i = 0U; i < len; i++) {
        if ((p->len == 0U) && (data[i] != VISION_SOF)) {
            continue;
        }
        p->buf[p->len++] = data[i];
        /* 先验帧头，整帧再验尾 */
        while ((p->len >= 3U) && (p->buf[0] == VISION_SOF)) {
            uint8_t before = p->len;

            Vision_Parser_Try(p, cb, ctx);
            if ((p->len == before) && (p->len < VISION_RX_LEN)) {
                break;
            }
        }
    }
}

/**
 * @brief  编码一帧接收格式(上位机检查/视觉侧对照用)
 */
void Vision_Encode_Rx(const vision_rx_t *rx, uint8_t out[VISION_RX_LEN])
{
    out[0] = VISION_SOF;
    out[1] = rx->seq;
    Append_CRC8_Check_Sum(out, 3U);
    memcpy(&out[3], &rx->yaw_err_deg, sizeof(float));
    out[7] = rx->found;
    Append_CRC16_Check_Sum(out, VISION_RX_LEN);
}

/**
 * @brief  编码一帧状态回传
 * @param  tx  状态
 * @param  seq 主控侧帧序号
 * @param  out 输出缓冲
 */
void Vision_Encode_Tx(const vision_tx_t *tx, uint8_t seq, uint8_t out[VISION_TX_LEN])
{
    out[0] = VISION_SOF;
    out[1] = seq;
    Append_CRC8_Check_Sum(out, 3U);
    out[3] = tx->mode;
    out[4] = tx->step;
    out[5] = tx->shot_no;
    out[6] = tx->gate;
    out[7] = tx->target;
    out[8] = tx->aim;
    out[9] = 0U;
    memcpy(&out[10], &tx->yaw_deg, sizeof(float));
    Append_CRC16_Check_Sum(out, VISION_TX_LEN);
}
