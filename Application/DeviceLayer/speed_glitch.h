/**
 ******************************************************************************
 * @file    speed_glitch.h
 * @author  RobotPilots 镖架电控
 * @brief   电调转速反馈高低字节拼错的单帧过滤(纯逻辑)
 * @version V1.0
 * @date    2026-12-16
 ******************************************************************************
 * @attention
 *  2026-12-16 实测 Yaw 2006：转速在 0 附近时偶发单帧跳 +256/-252 rpm，
 *  下一帧恢复，位置不动，等于高字节与低字节来自前后两个数。
 *  本机收发为整字读写，推断来自电调。
 *  只丢与上一帧相差约 256 的单帧；连续第二帧照收，最多晚 1 帧。
 *  不按“跳变大”丢：急加减速时真实转速每帧也会变 200~600 rpm；
 *  其中恰好约 256 的真实变化也会晚 1 帧。
 *  本文件不依赖 HAL，可在 host_check 中单独检查。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __SPEED_GLITCH_H
#define __SPEED_GLITCH_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported macro ------------------------------------------------------------*/
#define SPEED_GLITCH_STEP    (256)  /* 高字节差 1 对应的 rpm */
#define SPEED_GLITCH_BAND    (16)   /* 允许同时有的真实变化 rpm，实测静止≤4 */

/* Exported types ------------------------------------------------------------*/
typedef struct {
    int16_t  last;      /* 上次采用值 rpm */
    bool     inited;    /* 已有首帧 */
    bool     held;      /* 上一帧已丢弃 */
    uint32_t drop_cnt;  /* 累计丢弃帧数 */
} speed_glitch_t;

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  过滤一帧转速，每收到一帧反馈调用一次
 * @param  raw 电调原始转速 rpm
 * @retval 采用的转速 rpm
 */
static inline int16_t Speed_Glitch_Filter(speed_glitch_t *f, int16_t raw)
{
    int32_t diff = (int32_t)raw - (int32_t)f->last;

    if (diff < 0) {
        diff = -diff;
    }
    if (f->inited && !f->held &&
        (diff >= (SPEED_GLITCH_STEP - SPEED_GLITCH_BAND)) &&
        (diff <= (SPEED_GLITCH_STEP + SPEED_GLITCH_BAND))) {
        f->held = true;
        f->drop_cnt++;
        return f->last;
    }
    f->inited = true;
    f->held = false;
    f->last = raw;
    return raw;
}

#endif /* __SPEED_GLITCH_H */
