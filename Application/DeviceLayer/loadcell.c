/**
 ******************************************************************************
 * @file    loadcell.c
 * @author  RobotPilots 镖架电控
 * @brief   双路 HX711 测力设备实现
 * @version V1.1
 * @date    2026-12-06
 ******************************************************************************
 * @attention
 *  DART_LOADCELL_ENABLE=0 时不配置引脚，两路保持离线，反馈恒无效。
 *  V1.1：已标定通道的去皮/标定须先写解锁码，去皮另查受力阈值。
 *  WARNING: PB9 同时引到摄像头接口(DCMI SDA)，不要同时插摄像头；
 *  板上该脚是否有上拉未查到原理图，HX711 建议用扩展 IO 的 3.3V 供电。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "loadcell.h"
#include "drv_hx711.h"
#include "cmsis_os.h"
#include <string.h>

/* Private macro -------------------------------------------------------------*/
#define LC_AVG_IDLE         (0U)   /* 平均空闲 */
#define LC_AVG_TARE         (1U)   /* 去皮平均中 */
#define LC_AVG_CAL          (2U)   /* 标定平均中 */

/* Exported variables --------------------------------------------------------*/
lc_ch_t g_loadcell[LC_CH_NUM];              /* 两路状态 */
lc_fb_t g_loadcell_fb;                      /* 力环反馈 */
volatile loadcell_cmd_t g_loadcell_cmd;     /* 调试器命令 */

/* Private variables ---------------------------------------------------------*/
static const hx711_hw_t s_hx_hw[LC_CH_NUM] = {
    { GPIOC, GPIO_PIN_10, GPIOC, GPIO_PIN_11 },   /* 第 1 路 */
    { GPIOE, GPIO_PIN_14, GPIOB, GPIO_PIN_9  },   /* 第 2 路 */
};

static lc_avg_t s_avg[LC_CH_NUM];   /* 平均累加器 */
static uint8_t  s_avg_mode;         /* LC_AVG_xxx */
static uint8_t  s_avg_mask;         /* bit0 第1路 bit1 第2路 */
static float    s_avg_load_n;       /* 本次标定载荷 N */
static volatile bool s_tare_allowed = true; /* 由应用层按储能状态设置 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  开始平均采集；mask 中有断线通道时拒绝
 */
static void Loadcell_Avg_Start(uint8_t mode, uint8_t mask)
{
    uint8_t i;

    if ((mask == 0U) || (mask > 3U)) {
        g_loadcell_cmd.last_result = (uint8_t)LC_CAL_BAD_LOAD;
        return;
    }
    for (i = 0U; i < LC_CH_NUM; i++) {
        if (((mask & (1U << i)) != 0U) && (g_loadcell[i].online == 0U)) {
            g_loadcell_cmd.last_result = (uint8_t)LC_CAL_OFFLINE;
            return;
        }
        Lc_Avg_Reset(&s_avg[i]);
    }
    s_avg_mode = mode;
    s_avg_mask = mask;
    g_loadcell_cmd.busy = 1U;
}

/**
 * @brief  平均完成：写零点或 scale
 */
static void Loadcell_Avg_Finish(void)
{
    uint8_t i;
    uint8_t result = (uint8_t)LC_CAL_OK;
    float scale = 0.0f;

    for (i = 0U; i < LC_CH_NUM; i++) {
        if ((s_avg_mask & (1U << i)) == 0U) {
            continue;
        }
        if (s_avg_mode == LC_AVG_TARE) {
            g_loadcell[i].cal.offset = Lc_Avg_Mean(&s_avg[i]);
            g_loadcell[i].tared = 1U;
        } else {
            result = Lc_Cal_Compute(&g_loadcell[i].cal, Lc_Avg_Mean(&s_avg[i]), s_avg_load_n, &scale);
            if (result != (uint8_t)LC_CAL_OK) {
                break;
            }
            g_loadcell[i].cal.scale_cnt_per_n = scale;
        }
    }
    s_avg_mode = LC_AVG_IDLE;
    g_loadcell_cmd.busy = 0U;
    g_loadcell_cmd.last_result = result;
}

/**
 * @brief  平均进度检查；中途断线放弃
 */
static void Loadcell_Avg_Check(void)
{
    uint8_t i;
    bool done = true;

    if (s_avg_mode == LC_AVG_IDLE) {
        return;
    }
    for (i = 0U; i < LC_CH_NUM; i++) {
        if ((s_avg_mask & (1U << i)) == 0U) {
            continue;
        }
        if (g_loadcell[i].online == 0U) {
            s_avg_mode = LC_AVG_IDLE;
            g_loadcell_cmd.busy = 0U;
            g_loadcell_cmd.last_result = (uint8_t)LC_CAL_OFFLINE;
            return;
        }
        if (s_avg[i].cnt < LOADCELL_AVG_NUM) {
            done = false;
        }
    }
    if (done) {
        Loadcell_Avg_Finish();
    }
}

/**
 * @brief  按通道掩码逐路做加锁检查
 * @param  is_tare true 去皮检查，false 标定检查
 * @retval LC_CAL_OK 全部允许，否则为首个拒绝原因
 */
static uint8_t Loadcell_Lock_Check(uint8_t mask, bool is_tare, bool unlocked)
{
    uint8_t i;
    uint8_t res;

    for (i = 0U; i < LC_CH_NUM; i++) {
        if ((mask & (1U << i)) == 0U) {
            continue;
        }
        res = is_tare ? Lc_Tare_Check(&g_loadcell[i], unlocked, LOADCELL_TARE_MAX_N)
                      : Lc_Cal_Check(&g_loadcell[i], unlocked);
        if (res != (uint8_t)LC_CAL_OK) {
            return res;
        }
    }
    return (uint8_t)LC_CAL_OK;
}

/**
 * @brief  处理调试器命令
 * @note   解锁码只对紧接着的一条去皮或标定命令有效，处理后清零
 */
static void Loadcell_Handle_Cmd(void)
{
    uint8_t req;
    uint8_t res;
    bool unlocked;

    if (s_avg_mode != LC_AVG_IDLE) {
        return;
    }
    unlocked = (g_loadcell_cmd.unlock == LOADCELL_UNLOCK_KEY);
    req = g_loadcell_cmd.tare_req;
    if (req != 0U) {
        g_loadcell_cmd.tare_req = 0U;
        g_loadcell_cmd.unlock = 0U;
        if (!s_tare_allowed) {
            g_loadcell_cmd.last_result = (uint8_t)LC_CAL_BUSY;
            return;
        }
        res = Loadcell_Lock_Check(req, true, unlocked);
        if (res != (uint8_t)LC_CAL_OK) {
            g_loadcell_cmd.last_result = res;
            return;
        }
        Loadcell_Avg_Start(LC_AVG_TARE, req);
        return;
    }
    req = g_loadcell_cmd.cal_req;
    if (req != 0U) {
        g_loadcell_cmd.cal_req = 0U;
        g_loadcell_cmd.unlock = 0U;
        if (!(g_loadcell_cmd.cal_load_n > 0.0f)) {
            g_loadcell_cmd.last_result = (uint8_t)LC_CAL_BAD_LOAD;
            return;
        }
        if ((((req & 1U) != 0U) && (g_loadcell[0].tared == 0U)) ||
            (((req & 2U) != 0U) && (g_loadcell[1].tared == 0U))) {
            g_loadcell_cmd.last_result = (uint8_t)LC_CAL_NOT_TARED;
            return;
        }
        res = Loadcell_Lock_Check(req, false, unlocked);
        if (res != (uint8_t)LC_CAL_OK) {
            g_loadcell_cmd.last_result = res;
            return;
        }
        s_avg_load_n = g_loadcell_cmd.cal_load_n;
        Loadcell_Avg_Start(LC_AVG_CAL, req);
    }
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  测力初始化：配置两路引脚与 DWT 微秒延时(调度器启动前)
 */
void Loadcell_Init(void)
{
    uint8_t i;

    memset(&g_loadcell_fb, 0, sizeof(g_loadcell_fb));
    for (i = 0U; i < LC_CH_NUM; i++) {
        Lc_Ch_Init(&g_loadcell[i]);
    }
    g_loadcell_cmd.fb_sel = LOADCELL_FB_SEL_DEFAULT;
    g_loadcell_cmd.cons_abs_n = LOADCELL_CONS_ABS_N;
    g_loadcell_cmd.cons_rel = LOADCELL_CONS_REL;
#if DART_LOADCELL_ENABLE
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    HX711_DelayInit();
    for (i = 0U; i < LC_CH_NUM; i++) {
        HX711_Init(&s_hx_hw[i]);
    }
#endif
}

/**
 * @brief  周期采样，CommunityTask 每 10ms 调用
 * @param  now 当前时刻 ms
 */
void Loadcell_Poll(uint32_t now)
{
#if DART_LOADCELL_ENABLE
    uint8_t i;
    int32_t raw;
    bool stuck;
    lc_fb_t fb;

    for (i = 0U; i < LC_CH_NUM; i++) {
        if (HX711_IsReady(&s_hx_hw[i]) != 0U) {
            raw = HX711_Read(&s_hx_hw[i]);
            /* NOTE: 读完第 25 个脉冲后 DOUT 应回高，仍低即卡低 */
            stuck = (HX711_IsReady(&s_hx_hw[i]) != 0U);
            Lc_Ch_Sample(&g_loadcell[i], raw, stuck, now, LOADCELL_FORCE_MAX_N);
            if (!stuck && (s_avg_mode != LC_AVG_IDLE) && ((s_avg_mask & (1U << i)) != 0U) &&
                (s_avg[i].cnt < LOADCELL_AVG_NUM)) {
                Lc_Avg_Add(&s_avg[i], raw);
            }
        } else {
            Lc_Ch_Timeout(&g_loadcell[i], now, LOADCELL_TIMEOUT_MS);
        }
    }
    Loadcell_Avg_Check();
    Loadcell_Handle_Cmd();

    fb = g_loadcell_fb;
    Lc_Feedback(&g_loadcell[0], &g_loadcell[1], g_loadcell_cmd.fb_sel,
                g_loadcell_cmd.cons_abs_n, g_loadcell_cmd.cons_rel, &fb);
    taskENTER_CRITICAL();
    g_loadcell_fb = fb;
    taskEXIT_CRITICAL();
#else
    (void)now;
#endif
}

/**
 * @brief  是否允许去皮(储能或流程中为 false)
 */
void Loadcell_Set_Tare_Allowed(bool allowed)
{
    s_tare_allowed = allowed;
}

/**
 * @brief  读取一路最近样本
 * @retval true 样本可用于力环
 */
bool Loadcell_Get(uint8_t ch, loadcell_sample_t *sample)
{
    if ((ch >= LC_CH_NUM) || (sample == NULL)) {
        return false;
    }
    taskENTER_CRITICAL();
    sample->force_n = g_loadcell[ch].force_n;
    sample->raw = g_loadcell[ch].raw;
    sample->stamp_ms = g_loadcell[ch].stamp_ms;
    sample->seq = g_loadcell[ch].seq;
    sample->valid = Lc_Ch_Usable(&g_loadcell[ch]);
    taskEXIT_CRITICAL();
    return sample->valid;
}

/**
 * @brief  读取力环反馈(任务上下文)
 */
void Loadcell_Get_Feedback(lc_fb_t *fb)
{
    taskENTER_CRITICAL();
    *fb = g_loadcell_fb;
    taskEXIT_CRITICAL();
}

/**
 * @brief  导出可保存参数
 */
void Loadcell_Get_Param(loadcell_param_t *param)
{
    uint8_t i;

    memset(param, 0, sizeof(*param));
    for (i = 0U; i < LC_CH_NUM; i++) {
        param->cal[i] = g_loadcell[i].cal;
    }
    param->fb_sel = g_loadcell_cmd.fb_sel;
    param->cons_abs_n = g_loadcell_cmd.cons_abs_n;
    param->cons_rel = g_loadcell_cmd.cons_rel;
}

/**
 * @brief  载入保存的参数(调度器启动前)
 * @note   载入的零点视为已去皮；非法值保持默认
 */
void Loadcell_Apply_Param(const loadcell_param_t *param)
{
    uint8_t i;

    for (i = 0U; i < LC_CH_NUM; i++) {
        if (Lc_Calib_Valid(&param->cal[i])) {
            g_loadcell[i].cal = param->cal[i];
            g_loadcell[i].tared = 1U;
        }
    }
    if (param->fb_sel < (uint8_t)LC_FB_SEL_NUM) {
        g_loadcell_cmd.fb_sel = param->fb_sel;
    }
    if (param->cons_abs_n > 0.0f) {
        g_loadcell_cmd.cons_abs_n = param->cons_abs_n;
    }
    if (param->cons_rel >= 0.0f) {
        g_loadcell_cmd.cons_rel = param->cons_rel;
    }
}
