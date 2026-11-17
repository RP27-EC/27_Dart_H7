/**
 ******************************************************************************
 * @file    judge_frame.c
 * @author  RobotPilots 镖架电控
 * @brief   裁判系统帧解析与解码实现(纯逻辑)
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  同步策略：缓冲首字节必须是 SOF；帧头 CRC8、长度或整包 CRC16 任一失败，
 *  丢弃首字节后在剩余字节里重新找 SOF，不会因一个坏字节丢掉后面的好帧。
 *  数据长度不足的命令不解码，不更新时间戳。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "judge_frame.h"
#include "crc.h"
#include <string.h>

/* Private functions ---------------------------------------------------------*/
static uint16_t Jf_U16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
 * @brief  丢弃首字节并移到下一个 SOF
 */
static void Jf_Resync(judge_parser_t *p)
{
    uint16_t i;

    for (i = 1U; i < p->len; i++) {
        if (p->buf[i] == JUDGE_SOF) {
            break;
        }
    }
    p->drop_bytes += i;
    memmove(p->buf, p->buf + i, (size_t)(p->len - i));
    p->len = (uint16_t)(p->len - i);
}

/**
 * @brief  处理缓冲中所有完整帧
 */
static void Jf_Process(judge_parser_t *p, judge_frame_cb_t cb, void *ctx)
{
    uint16_t dlen;
    uint16_t need;

    while (p->len > 0U) {
        if (p->buf[0] != JUDGE_SOF) {
            Jf_Resync(p);
            continue;
        }
        if (p->len < JUDGE_HEADER_LEN) {
            return;
        }
        if (Verify_CRC8_Check_Sum(p->buf, JUDGE_HEADER_LEN) == 0U) {
            p->crc8_err++;
            Jf_Resync(p);
            continue;
        }
        dlen = Jf_U16(&p->buf[1]);
        if (dlen > JUDGE_DATA_MAX) {
            p->len_err++;
            Jf_Resync(p);
            continue;
        }
        need = (uint16_t)(JUDGE_HEADER_LEN + 2U + dlen + 2U);
        if (p->len < need) {
            return;
        }
        if (Verify_CRC16_Check_Sum(p->buf, need) == 0U) {
            p->crc16_err++;
            Jf_Resync(p);
            continue;
        }
        p->frames_ok++;
        if (cb != NULL) {
            cb(ctx, Jf_U16(&p->buf[JUDGE_HEADER_LEN]), &p->buf[JUDGE_HEADER_LEN + 2U], dlen);
        }
        memmove(p->buf, p->buf + need, (size_t)(p->len - need));
        p->len = (uint16_t)(p->len - need);
    }
}

/* Exported functions --------------------------------------------------------*/
void Judge_Parser_Init(judge_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

/**
 * @brief  喂入任意长度字节流(可跨帧、可半帧)
 */
void Judge_Parser_Feed(judge_parser_t *p, const uint8_t *data, uint16_t n,
                       judge_frame_cb_t cb, void *ctx)
{
    uint16_t i;

    for (i = 0U; i < n; i++) {
        if ((p->len == 0U) && (data[i] != JUDGE_SOF)) {
            p->drop_bytes++;
            continue;
        }
        if (p->len >= JUDGE_FRAME_MAX) {
            /* 理论上不会发生：最大帧已在 Process 中消费 */
            Jf_Resync(p);
        }
        p->buf[p->len++] = data[i];
        Jf_Process(p, cb, ctx);
    }
}

/**
 * @brief  解码一帧 data
 * @retval true 是镖架关心的命令且长度足够
 */
bool Judge_Decode(judge_data_t *d, uint16_t cmd_id, const uint8_t *data, uint16_t len,
                  uint32_t now)
{
    uint16_t t;

    d->any_ms = now;
    d->have_any = 1U;
    switch (cmd_id) {
        case JUDGE_CMD_GAME_STATUS:
            if (len < 3U) {
                return false;
            }
            d->game_type = (uint8_t)(data[0] & 0x0FU);
            d->game_progress = (uint8_t)(data[0] >> 4);
            d->stage_remain_s = Jf_U16(&data[1]);
            d->status_ms = now;
            d->have_status = 1U;
            return true;
        case JUDGE_CMD_DART_INFO:
            if (len < 3U) {
                return false;
            }
            d->dart_remain_s = data[0];
            d->dart_info = Jf_U16(&data[1]);
            d->last_hit = (uint8_t)(d->dart_info & 0x07U);
            d->opp_hit_cnt = (uint8_t)((d->dart_info >> 3) & 0x07U);
            d->target_sel = (uint8_t)((d->dart_info >> 6) & 0x07U);
            d->dart_info_ms = now;
            d->have_dart_info = 1U;
            return true;
        case JUDGE_CMD_DART_CMD:
            if (len < 6U) {
                return false;
            }
            d->gate_raw = data[0];
            d->target_change_s = Jf_U16(&data[2]);
            t = Jf_U16(&data[4]);
            if ((d->have_dart_cmd != 0U) && (t != d->launch_cmd_s)) {
                d->launch_cmd_cnt++;
            }
            d->launch_cmd_s = t;
            d->dart_cmd_ms = now;
            d->have_dart_cmd = 1U;
            return true;
        case JUDGE_CMD_ROBOT_STATUS:
            if (len < 1U) {
                return false;
            }
            d->robot_id = data[0];
            d->robot_ms = now;
            return true;
        default:
            return false;
    }
}

/**
 * @brief  裁判侧发射许可(不含测试旁路)
 * @retval 拒绝原因位 judge_deny_e，0 为允许
 */
uint32_t Judge_Permit_Eval(const judge_data_t *d, const judge_permit_cfg_t *cfg, uint32_t now)
{
    uint32_t deny = 0U;

    if ((d->have_any == 0U) || ((uint32_t)(now - d->any_ms) > cfg->online_ms)) {
        deny |= JUDGE_DENY_OFFLINE;
    }
    if ((d->have_status == 0U) || ((uint32_t)(now - d->status_ms) > cfg->status_fresh_ms)) {
        deny |= JUDGE_DENY_STATUS;
    } else if (d->game_progress != JUDGE_PROGRESS_RUNNING) {
        deny |= JUDGE_DENY_NOT_RUN;
    }
    if ((d->have_dart_cmd == 0U) || ((uint32_t)(now - d->dart_cmd_ms) > cfg->dart_cmd_fresh_ms)) {
        deny |= JUDGE_DENY_GATE_DATA;
    } else if (d->gate_raw != JUDGE_GATE_RAW_OPEN) {
        deny |= JUDGE_DENY_GATE;
    }
    if (cfg->require_remain) {
        if ((d->have_dart_info == 0U) || ((uint32_t)(now - d->dart_info_ms) > cfg->dart_info_fresh_ms)) {
            deny |= JUDGE_DENY_INFO_DATA;
        } else if (d->dart_remain_s == 0U) {
            deny |= JUDGE_DENY_REMAIN;
        }
    }
    return deny;
}
