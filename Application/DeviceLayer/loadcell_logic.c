/**
 ******************************************************************************
 * @file    loadcell_logic.c
 * @author  RobotPilots 镖架电控
 * @brief   测力纯逻辑实现
 * @version V1.1
 * @date    2026-12-06
 ******************************************************************************
 * @attention
 *  不依赖 HAL；所有时间参数为 ms，所有力为 N。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "loadcell_logic.h"
#include <string.h>

/* Private functions ---------------------------------------------------------*/
static float Lc_Abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

/**
 * @brief  清空噪声与采样率统计(断线或卡低时)
 */
static void Lc_Stat_Clear(lc_ch_t *ch)
{
    ch->pp_cnt = 0U;
    ch->rate_hz = 0U;
    ch->win_cnt = 0U;
}

/**
 * @brief  有效样本计入统计窗；满 LC_STAT_WIN_MS 时结算
 * @note   采样率按窗内首末样本间隔计算
 */
static void Lc_Stat_Add(lc_ch_t *ch, int32_t raw, uint32_t now)
{
    uint32_t span;

    if (ch->win_cnt == 0U) {
        ch->win_start_ms = now;
        ch->win_min = raw;
        ch->win_max = raw;
    } else {
        if (raw < ch->win_min) {
            ch->win_min = raw;
        }
        if (raw > ch->win_max) {
            ch->win_max = raw;
        }
    }
    ch->win_cnt++;
    span = now - ch->win_start_ms;
    if (span >= LC_STAT_WIN_MS) {
        ch->pp_cnt = (uint32_t)(ch->win_max - ch->win_min);
        ch->rate_hz = ((ch->win_cnt - 1U) * 1000U + (span / 2U)) / span;
        ch->win_cnt = 0U;
    }
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  通道清零，sign 默认 +1，未标定
 */
void Lc_Ch_Init(lc_ch_t *ch)
{
    memset(ch, 0, sizeof(*ch));
    ch->cal.sign = 1;
}

/**
 * @brief  标定参数是否可用：scale>0 且 sign 为 ±1(NaN 判为无效)
 */
bool Lc_Calib_Valid(const lc_calib_t *cal)
{
    return (cal->scale_cnt_per_n > 0.0f) && ((cal->sign == 1) || (cal->sign == -1));
}

/**
 * @brief  写入一次读数
 * @param  raw         符号扩展后的原始码
 * @param  stuck       读完后 DOUT 仍为低(模块未上电/短路)
 * @param  now         读取时刻 ms
 * @param  force_max_n 量程上限 N，超出按饱和处理
 */
void Lc_Ch_Sample(lc_ch_t *ch, int32_t raw, bool stuck, uint32_t now, float force_max_n)
{
    int32_t net;

    if (stuck) {
        ch->stuck_cnt++;
        if ((ch->stuck == 0U) && (ch->online != 0U)) {
            ch->timeout_cnt++;
        }
        ch->stuck = 1U;
        ch->online = 0U;
        Lc_Stat_Clear(ch);
        return;
    }
    ch->stuck = 0U;
    ch->raw = raw;
    net = (raw - ch->cal.offset) * (int32_t)ch->cal.sign;
    ch->net = net;
    ch->force_n = Lc_Calib_Valid(&ch->cal) ? ((float)net / ch->cal.scale_cnt_per_n) : 0.0f;
    ch->saturated = ((raw >= LC_RAW_MAX) || (raw <= LC_RAW_MIN) ||
                     (Lc_Abs(ch->force_n) > force_max_n)) ? 1U : 0U;
    if (ch->saturated != 0U) {
        ch->sat_cnt++;
    }
    ch->seq++;
    ch->stamp_ms = now;
    ch->online = 1U;
    Lc_Stat_Add(ch, raw, now);
}

/**
 * @brief  无新样本时的断线判定
 */
void Lc_Ch_Timeout(lc_ch_t *ch, uint32_t now, uint32_t timeout_ms)
{
    if ((ch->online != 0U) && ((uint32_t)(now - ch->stamp_ms) > timeout_ms)) {
        ch->online = 0U;
        ch->timeout_cnt++;
        Lc_Stat_Clear(ch);
    }
}

/**
 * @brief  通道是否可用于力环
 */
bool Lc_Ch_Usable(const lc_ch_t *ch)
{
    return (ch->online != 0U) && (ch->stuck == 0U) && (ch->saturated == 0U) &&
           (ch->tared != 0U) && Lc_Calib_Valid(&ch->cal);
}

/**
 * @brief  生成力环反馈
 * @param  sel        lc_fb_sel_e
 * @param  cons_abs_n 双路差绝对允许 N
 * @param  cons_rel   双路差相对允许(相对均值)
 * @note   两路允许差取 max(绝对, 相对 x |均值|)；mismatch_cnt 由调用方保留
 */
void Lc_Feedback(const lc_ch_t *c1, const lc_ch_t *c2, uint8_t sel,
                 float cons_abs_n, float cons_rel, lc_fb_t *fb)
{
    bool ok1 = Lc_Ch_Usable(c1);
    bool ok2 = Lc_Ch_Usable(c2);
    float mean;
    float allow;

    fb->sel = sel;
    fb->f1_n = c1->force_n;
    fb->f2_n = c2->force_n;
    fb->diff_n = c1->force_n - c2->force_n;
    fb->valid = 0U;
    fb->force_n = 0.0f;

    switch (sel) {
        case LC_FB_SEL_CH1:
            fb->seq = c1->seq;
            fb->stamp_ms = c1->stamp_ms;
            fb->reason = ok1 ? (uint8_t)LC_FB_OK : (uint8_t)LC_FB_CH1_BAD;
            if (ok1) {
                fb->force_n = c1->force_n;
                fb->valid = 1U;
            }
            break;
        case LC_FB_SEL_CH2:
            fb->seq = c2->seq;
            fb->stamp_ms = c2->stamp_ms;
            fb->reason = ok2 ? (uint8_t)LC_FB_OK : (uint8_t)LC_FB_CH2_BAD;
            if (ok2) {
                fb->force_n = c2->force_n;
                fb->valid = 1U;
            }
            break;
        case LC_FB_SEL_MEAN:
            fb->seq = c1->seq + c2->seq;
            /* 新鲜度按较旧一路 */
            fb->stamp_ms = ((int32_t)(c1->stamp_ms - c2->stamp_ms) < 0) ? c1->stamp_ms : c2->stamp_ms;
            if (!ok1) {
                fb->reason = (uint8_t)LC_FB_CH1_BAD;
                break;
            }
            if (!ok2) {
                fb->reason = (uint8_t)LC_FB_CH2_BAD;
                break;
            }
            mean = 0.5f * (c1->force_n + c2->force_n);
            allow = cons_rel * Lc_Abs(mean);
            if (allow < cons_abs_n) {
                allow = cons_abs_n;
            }
            if (!(Lc_Abs(fb->diff_n) <= allow)) {
                fb->reason = (uint8_t)LC_FB_MISMATCH;
                fb->mismatch_cnt++;
                break;
            }
            fb->force_n = mean;
            fb->reason = (uint8_t)LC_FB_OK;
            fb->valid = 1U;
            break;
        default:
            fb->seq = 0U;
            fb->stamp_ms = 0U;
            fb->reason = (uint8_t)LC_FB_SEL_BAD;
            break;
    }
}

void Lc_Avg_Reset(lc_avg_t *avg)
{
    avg->sum = 0;
    avg->cnt = 0U;
}

void Lc_Avg_Add(lc_avg_t *avg, int32_t raw)
{
    avg->sum += raw;
    avg->cnt++;
}

/**
 * @brief  平均值(cnt 为 0 时返回 0)
 */
int32_t Lc_Avg_Mean(const lc_avg_t *avg)
{
    if (avg->cnt == 0U) {
        return 0;
    }
    return (int32_t)(avg->sum / (int64_t)avg->cnt);
}

/**
 * @brief  由挂载已知载荷时的平均原始码计算 scale
 * @param  cal       当前标定(用 offset 与 sign)
 * @param  mean_raw  挂载时平均原始码
 * @param  load_n    已知载荷 N
 * @param  scale_out 输出：每牛码值
 * @retval lc_cal_result_e
 */
uint8_t Lc_Cal_Compute(const lc_calib_t *cal, int32_t mean_raw, float load_n, float *scale_out)
{
    float net;

    if (!(load_n > 0.0f)) {
        return (uint8_t)LC_CAL_BAD_LOAD;
    }
    net = (float)(mean_raw - cal->offset) * (float)cal->sign;
    if (!(net > 0.0f)) {
        return (uint8_t)LC_CAL_BAD_SIGN;
    }
    *scale_out = net / load_n;
    return (uint8_t)LC_CAL_OK;
}

/**
 * @brief  去皮前检查：已标定通道须解锁，且按现有标定算出的力不超阈值
 * @param  unlocked 本次是否已写解锁码
 * @param  max_n    允许去皮的最大绝对力 N
 * @retval LC_CAL_OK 允许；LC_CAL_LOCKED / LC_CAL_LOADED 拒绝
 * @note   未标定或未去皮的通道(首次台面标定)不加锁
 */
uint8_t Lc_Tare_Check(const lc_ch_t *ch, bool unlocked, float max_n)
{
    if (!Lc_Calib_Valid(&ch->cal) || (ch->tared == 0U)) {
        return (uint8_t)LC_CAL_OK;
    }
    if (!unlocked) {
        return (uint8_t)LC_CAL_LOCKED;
    }
    if (!(Lc_Abs(ch->force_n) <= max_n)) {
        return (uint8_t)LC_CAL_LOADED;
    }
    return (uint8_t)LC_CAL_OK;
}

/**
 * @brief  标定前检查：已标定通道须解锁
 * @retval LC_CAL_OK 允许；LC_CAL_LOCKED 拒绝
 */
uint8_t Lc_Cal_Check(const lc_ch_t *ch, bool unlocked)
{
    if (Lc_Calib_Valid(&ch->cal) && !unlocked) {
        return (uint8_t)LC_CAL_LOCKED;
    }
    return (uint8_t)LC_CAL_OK;
}
