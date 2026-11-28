/**
 ******************************************************************************
 * @file    force_ctrl.c
 * @author  RobotPilots 镖架电控
 * @brief   发射前力闭环纯逻辑实现
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  时间比较全部用无符号差值，兼容 32 位 ms 计数回绕。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "force_ctrl.h"
#include <string.h>

/* Private functions ---------------------------------------------------------*/
static float Fc_Abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

static int32_t Fc_Abs_I(int32_t v)
{
    return (v < 0) ? -v : v;
}

static bool Fc_Elapsed(uint32_t now, uint32_t start, uint32_t span)
{
    return (uint32_t)(now - start) >= span;
}

/**
 * @brief  一组样本的测量值：n>=3 时去掉最大、最小后取平均，否则直接平均
 */
static float Fc_Trimmed_Mean(const float *v, uint8_t n)
{
    float sum = 0.0f;
    float vmin = v[0];
    float vmax = v[0];
    uint8_t i;

    for (i = 0U; i < n; i++) {
        sum += v[i];
        if (v[i] < vmin) {
            vmin = v[i];
        }
        if (v[i] > vmax) {
            vmax = v[i];
        }
    }
    if (n >= 3U) {
        return (sum - vmin - vmax) / (float)(n - 2U);
    }
    return sum / (float)n;
}

/**
 * @brief  丢弃未凑满的一组样本(修正或状态切换后重新收集)
 */
static void Fc_Win_Clear(force_ctrl_t *fc)
{
    fc->win_cnt = 0U;
}

/**
 * @brief  失败锁存
 */
static void Fc_Fail(force_ctrl_t *fc, force_err_e err)
{
    fc->state = FORCE_ST_FAULT;
    fc->err = err;
}

/**
 * @brief  误差在带外时生成一次修正
 * @retval true 需要下发新的 trim
 */
static bool Fc_Correct(force_ctrl_t *fc, float err_n, uint32_t now, int32_t *trim_out)
{
    float delta_f;
    int32_t delta;
    int32_t new_trim;

    if (err_n > 0.0f) {
        /* 力不足：沿拉紧方向单向逼近 */
        delta_f = fc->p.kp_cnt_per_n * err_n;
        if (delta_f > (float)fc->p.step_max_cnt) {
            delta_f = (float)fc->p.step_max_cnt;
        }
        delta = (int32_t)delta_f;
        if (delta < 1) {
            delta = 1;
        }
        new_trim = fc->trim + (int32_t)fc->p.dir_sign * delta;
    } else {
        /* 超调：多退 backoff_cnt 到目标下方，再重新逼近 */
        fc->backoffs++;
        if (fc->backoffs > fc->p.backoff_max) {
            Fc_Fail(fc, FORCE_ERR_BACKOFF);
            return false;
        }
        delta_f = fc->p.kp_cnt_per_n * (-err_n);
        if (delta_f > (float)fc->p.step_max_cnt) {
            delta_f = (float)fc->p.step_max_cnt;
        }
        delta = (int32_t)delta_f + fc->p.backoff_cnt;
        if (delta < 1) {
            delta = 1;
        }
        new_trim = fc->trim - (int32_t)fc->p.dir_sign * delta;
    }
    if (Fc_Abs_I(new_trim) > fc->p.trim_max_cnt) {
        Fc_Fail(fc, FORCE_ERR_TRIM_LIMIT);
        return false;
    }
    fc->trim = new_trim;
    fc->moves++;
    fc->out_cnt = 0U;
    Fc_Win_Clear(fc);
    fc->state = FORCE_ST_WAIT_MOVE;
    fc->phase_ms = now;
    *trim_out = new_trim;
    return true;
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  参数与目标力是否可用(未配置的 0 值判为非法)
 */
bool Force_Param_Valid(const force_param_t *p, float target_n)
{
    return (target_n > 0.0f) &&
           (p->tol_n > 0.0f) &&
           (p->hold_drift_n >= p->tol_n) &&
           (p->kp_cnt_per_n > 0.0f) &&
           (p->step_max_cnt > 0) &&
           (p->trim_max_cnt > 0) &&
           (p->backoff_cnt >= 0) &&
           ((p->dir_sign == 1) || (p->dir_sign == -1)) &&
           (p->avg_num <= FORCE_AVG_MAX) &&
           (p->settle_ms > 0U) &&
           (p->adjust_timeout_ms > 0U) &&
           (p->hold_max_ms > 0U) &&
           (p->fresh_ms > 0U);
}

/**
 * @brief  清为 IDLE
 */
void Force_Ctrl_Reset(force_ctrl_t *fc)
{
    memset(fc, 0, sizeof(*fc));
}

/**
 * @brief  启动本发力环；调用前须已请求轴运动到本发基准位置
 * @retval false 参数非法，状态锁存为 FAULT/PARAM
 */
bool Force_Ctrl_Start(force_ctrl_t *fc, const force_param_t *p, float target_n, uint32_t now)
{
    Force_Ctrl_Reset(fc);
    fc->p = *p;
    fc->target_n = target_n;
    if (!Force_Param_Valid(p, target_n)) {
        Fc_Fail(fc, FORCE_ERR_PARAM);
        return false;
    }
    fc->avg_num = (p->avg_num == 0U) ? (uint8_t)FORCE_AVG_DEFAULT : p->avg_num;
    fc->state = FORCE_ST_WAIT_MOVE;
    fc->start_ms = now;
    fc->phase_ms = now;
    return true;
}

/**
 * @brief  周期推进
 * @param  fb         力反馈
 * @param  axis_ready 变力轴已到位稳定
 * @param  trim_out   输出：新的累计修正 count
 * @retval true 需要按 *trim_out 发起新的位置运动
 */
bool Force_Ctrl_Step(force_ctrl_t *fc, const force_fb_t *fb, bool axis_ready,
                     uint32_t now, int32_t *trim_out)
{
    float err_n;
    float meas_n;
    bool  hold_over;

    if ((fc->state != FORCE_ST_WAIT_MOVE) && (fc->state != FORCE_ST_ADJUST) &&
        (fc->state != FORCE_ST_SETTLE) && (fc->state != FORCE_ST_READY)) {
        return false;
    }
    /* 测力无效或陈旧：退出追力，不降级 */
    if (!fb->valid || (fb->force_n != fb->force_n) ||
        ((uint32_t)(now - fb->stamp_ms) > fc->p.fresh_ms)) {
        Fc_Fail(fc, FORCE_ERR_SENSOR);
        return false;
    }
    if ((fc->state != FORCE_ST_READY) && Fc_Elapsed(now, fc->start_ms, fc->p.adjust_timeout_ms)) {
        Fc_Fail(fc, FORCE_ERR_TIMEOUT);
        return false;
    }

    if (fc->state == FORCE_ST_WAIT_MOVE) {
        if (!axis_ready) {
            fc->phase_ms = now;
            return false;
        }
        if (!Fc_Elapsed(now, fc->phase_ms, fc->p.move_settle_ms)) {
            return false;
        }
        /* 只用静置结束之后的样本 */
        fc->state = FORCE_ST_ADJUST;
        fc->min_stamp_ms = now;
        fc->last_seq = fb->seq;
        Fc_Win_Clear(fc);
        return false;
    }

    if ((fb->seq == fc->last_seq) || ((int32_t)(fb->stamp_ms - fc->min_stamp_ms) < 0)) {
        return false;
    }
    fc->last_seq = fb->seq;
    fc->raw_n = fb->force_n;
    /* 凑满一组才得到一次测量值 */
    fc->win[fc->win_cnt++] = fb->force_n;
    if (fc->win_cnt < fc->avg_num) {
        return false;
    }
    meas_n = Fc_Trimmed_Mean(fc->win, fc->win_cnt);
    Fc_Win_Clear(fc);
    fc->meas_cnt++;
    fc->last_n = meas_n;
    err_n = fc->target_n - meas_n;
    fc->last_err_n = err_n;
    if (!fc->have_f0) {
        fc->have_f0 = true;
        fc->f0_n = meas_n;
    }

    if (fc->state == FORCE_ST_READY) {
        hold_over = Fc_Elapsed(now, fc->ready_ms, fc->p.hold_max_ms);
        if (Fc_Abs(err_n) <= fc->p.hold_drift_n) {
            fc->out_cnt = 0U;
            if (!hold_over) {
                return false;
            }
        } else if (!hold_over) {
            /* 漂移需连续确认，防单次误判 */
            fc->out_cnt++;
            if (fc->out_cnt < FORCE_OUT_CONFIRM) {
                return false;
            }
        }
        /* 漂移确认或保持超时：撤销就绪，开新一轮调节 */
        fc->out_cnt = 0U;
        fc->relocks++;
        if (fc->relocks > fc->p.relock_max) {
            Fc_Fail(fc, FORCE_ERR_RELOCK);
            return false;
        }
        fc->start_ms = now;
        fc->state = FORCE_ST_ADJUST;
    }

    if (Fc_Abs(err_n) <= fc->p.tol_n) {
        fc->out_cnt = 0U;
        if (fc->state != FORCE_ST_SETTLE) {
            fc->state = FORCE_ST_SETTLE;
            fc->phase_ms = now;
        } else if (Fc_Elapsed(now, fc->phase_ms, fc->p.settle_ms)) {
            fc->state = FORCE_ST_READY;
            fc->ready_ms = now;
        }
        return false;
    }
    if (fc->state == FORCE_ST_SETTLE) {
        /* 稳定计时中出带：需连续确认，未确认只重新计时 */
        fc->out_cnt++;
        if (fc->out_cnt < FORCE_OUT_CONFIRM) {
            fc->phase_ms = now;
            return false;
        }
    }
    return Fc_Correct(fc, err_n, now, trim_out);
}

/**
 * @brief  外部判定失败(如轴拒绝请求)
 */
void Force_Ctrl_Abort(force_ctrl_t *fc, force_err_e err)
{
    if (Force_Ctrl_Is_Active(fc)) {
        Fc_Fail(fc, err);
    }
}

/**
 * @brief  上层取消：回 IDLE，保留记录字段
 */
void Force_Ctrl_Cancel(force_ctrl_t *fc)
{
    if (Force_Ctrl_Is_Active(fc)) {
        fc->err = FORCE_ERR_CANCEL;
    }
    fc->state = FORCE_ST_IDLE;
}

/**
 * @brief  释放前冻结：不再修正
 */
void Force_Ctrl_Freeze(force_ctrl_t *fc)
{
    if (Force_Ctrl_Is_Active(fc)) {
        fc->state = FORCE_ST_FROZEN;
    }
}

/**
 * @brief  是否仍在追力或保持(会发出修正)
 */
bool Force_Ctrl_Is_Active(const force_ctrl_t *fc)
{
    return (fc->state == FORCE_ST_WAIT_MOVE) || (fc->state == FORCE_ST_ADJUST) ||
           (fc->state == FORCE_ST_SETTLE) || (fc->state == FORCE_ST_READY);
}

/**
 * @brief  力是否就绪
 */
bool Force_Ctrl_Is_Ready(const force_ctrl_t *fc)
{
    return fc->state == FORCE_ST_READY;
}
