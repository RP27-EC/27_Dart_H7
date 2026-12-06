/**
 * @file    check_loadcell.c
 * @brief   上位机纯逻辑检查：loadcell_logic.c 换算、断线、饱和、双路一致性、标定
 * @note    结论只表示"逻辑符合预期"，不代表功能或实机验证。
 */
#include <stdio.h>
#include "loadcell_logic.h"

static int s_fail = 0;
static int s_pass = 0;
#define CHECK(cond, msg) do { if (cond) { s_pass++; } else { s_fail++; \
    printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } } while (0)

static float Absf(float v) { return (v < 0.0f) ? -v : v; }

/* 台面标定值：8886.35 码/N，offset 29486(HX711_Test_H7 第 1 路) */
static void Setup(lc_ch_t *ch)
{
    Lc_Ch_Init(ch);
    ch->cal.offset = 29486;
    ch->cal.scale_cnt_per_n = 8886.35f;
    ch->cal.sign = 1;
    ch->tared = 1U;
}

int main(void)
{
    lc_ch_t c1, c2;
    lc_fb_t fb = {0};
    lc_avg_t avg;
    float scale = 0.0f;
    int i;

    printf("1. 换算与方向\n");
    Setup(&c1);
    Lc_Ch_Sample(&c1, 29486 + 435432, false, 100U, 490.0f);   /* 49 N */
    CHECK(Absf(c1.force_n - 49.0f) < 0.01f, "净值/系数应换算为 49 N");
    CHECK((c1.seq == 1U) && c1.online && Lc_Ch_Usable(&c1), "有效样本应在线可用");
    c1.cal.sign = -1;
    Lc_Ch_Sample(&c1, 29486 - 435432, false, 112U, 490.0f);
    CHECK(Absf(c1.force_n - 49.0f) < 0.01f, "sign=-1 应把受拉负读数变正");

    printf("2. 未标定、未去皮、饱和、卡低、超时\n");
    Lc_Ch_Init(&c2);
    Lc_Ch_Sample(&c2, 1000, false, 100U, 490.0f);
    CHECK(!Lc_Ch_Usable(&c2) && (c2.force_n == 0.0f), "未标定不可用，力为 0");
    Setup(&c2); c2.tared = 0U;
    Lc_Ch_Sample(&c2, 30000, false, 100U, 490.0f);
    CHECK(!Lc_Ch_Usable(&c2), "未去皮不可用");
    Setup(&c2);
    Lc_Ch_Sample(&c2, LC_RAW_MAX, false, 100U, 490.0f);
    CHECK(c2.saturated && !Lc_Ch_Usable(&c2) && (c2.sat_cnt == 1U), "饱和码不可用");
    Lc_Ch_Sample(&c2, 29486 + 8886 * 500, false, 112U, 490.0f);
    CHECK(c2.saturated, "超过 490 N 量程按饱和处理");
    Lc_Ch_Sample(&c2, 29486, false, 124U, 490.0f);
    Lc_Ch_Sample(&c2, 0, true, 136U, 490.0f);
    CHECK(!c2.online && c2.stuck && (c2.timeout_cnt == 1U) && (c2.seq == 3U), "DOUT 卡低判离线且不计样本");
    Setup(&c2);
    Lc_Ch_Sample(&c2, 29486, false, 100U, 490.0f);
    Lc_Ch_Timeout(&c2, 250U, 200U);
    CHECK(c2.online, "200 ms 内不判断线");
    Lc_Ch_Timeout(&c2, 301U, 200U);
    CHECK(!c2.online && (c2.timeout_cnt == 1U), "超过 200 ms 判断线");

    printf("3. 反馈来源与双路一致性\n");
    Setup(&c1); Setup(&c2);
    Lc_Ch_Sample(&c1, 29486 + 888635, false, 100U, 490.0f);    /* 100 N */
    Lc_Ch_Sample(&c2, 29486 + 888635 + 26659, false, 104U, 490.0f); /* 103 N */
    Lc_Feedback(&c1, &c2, LC_FB_SEL_MEAN, 5.0f, 0.05f, &fb);
    CHECK(fb.valid && (Absf(fb.force_n - 101.5f) < 0.05f), "差 3N 在 5N 内取均值");
    CHECK(fb.stamp_ms == 100U, "时刻取较旧一路");
    Lc_Ch_Sample(&c2, 29486 + 888635 + 88864, false, 116U, 490.0f); /* 110 N */
    Lc_Feedback(&c1, &c2, LC_FB_SEL_MEAN, 5.0f, 0.05f, &fb);
    CHECK(!fb.valid && (fb.reason == LC_FB_MISMATCH) && (fb.mismatch_cnt == 1U), "差 10N 超限判不可信");
    Lc_Feedback(&c1, &c2, LC_FB_SEL_MEAN, 5.0f, 0.10f, &fb);
    CHECK(fb.valid, "相对阈值 10% 时差 10N 可接受");
    c2.online = 0U;
    Lc_Feedback(&c1, &c2, LC_FB_SEL_MEAN, 5.0f, 0.05f, &fb);
    CHECK(!fb.valid && (fb.reason == LC_FB_CH2_BAD) && (fb.force_n == 0.0f), "缺一路不按零力也不输出");
    Lc_Feedback(&c1, &c2, LC_FB_SEL_CH1, 5.0f, 0.05f, &fb);
    CHECK(fb.valid && (Absf(fb.force_n - 100.0f) < 0.05f), "仅 CH1 时只看第 1 路");
    Lc_Feedback(&c1, &c2, LC_FB_SEL_CH2, 5.0f, 0.05f, &fb);
    CHECK(!fb.valid && (fb.reason == LC_FB_CH2_BAD), "仅 CH2 且离线时无效");
    Lc_Feedback(&c1, &c2, 7U, 5.0f, 0.05f, &fb);
    CHECK(!fb.valid && (fb.reason == LC_FB_SEL_BAD), "非法来源无效");

    printf("4. 平均与标定\n");
    Lc_Avg_Reset(&avg);
    for (i = 0; i < 80; i++) {
        Lc_Avg_Add(&avg, 29486 + ((i % 2) ? 100 : -100));
    }
    CHECK((avg.cnt == 80U) && (Lc_Avg_Mean(&avg) == 29486), "80 个样本均值");
    Setup(&c1);
    CHECK((Lc_Cal_Compute(&c1.cal, 29486 + 435432, 49.0f, &scale) == LC_CAL_OK) &&
          (Absf(scale - 8886.37f) < 0.1f), "挂 49N 应算出约 8886 码/N");
    CHECK(Lc_Cal_Compute(&c1.cal, 29486 + 435432, 0.0f, &scale) == LC_CAL_BAD_LOAD, "载荷 0 拒绝");
    CHECK(Lc_Cal_Compute(&c1.cal, 29486 - 435432, 49.0f, &scale) == LC_CAL_BAD_SIGN, "净值为负提示方向反");

    printf("5. 峰峰值与采样率统计\n");
    Setup(&c1);
    for (i = 0; i <= 80; i++) {   /* 80 Hz：每 12.5 ms 一个样本，共 1 s */
        Lc_Ch_Sample(&c1, 30000 + ((i % 2) ? 200 : -150), false,
                     (uint32_t)(1000 + (i * 25) / 2), 490.0f);
    }
    CHECK(c1.pp_cnt == 350U, "1 s 窗峰峰值应为 350 码");
    CHECK(c1.rate_hz == 80U, "80 Hz 输入应统计为 80 Hz");
    CHECK(c1.win_cnt == 0U, "结算后统计窗应清空");
    Lc_Ch_Sample(&c1, 0, true, 2100U, 490.0f);
    CHECK((c1.pp_cnt == 0U) && (c1.rate_hz == 0U), "卡低时统计清零");
    Setup(&c2);
    for (i = 0; i <= 80; i++) {
        Lc_Ch_Sample(&c2, 30000, false, (uint32_t)(1000 + (i * 25) / 2), 490.0f);
    }
    Lc_Ch_Timeout(&c2, 2300U, 200U);
    CHECK((c2.rate_hz == 0U) && (c2.pp_cnt == 0U) && !c2.online, "断线时统计清零");

    printf("6. 已标定通道去皮/标定加锁\n");
    Lc_Ch_Init(&c1);
    CHECK(Lc_Tare_Check(&c1, false, 5.0f) == LC_CAL_OK, "未标定通道去皮不加锁");
    CHECK(Lc_Cal_Check(&c1, false) == LC_CAL_OK, "未标定通道标定不加锁");
    Setup(&c1);
    Lc_Ch_Sample(&c1, 29486 + 8886, false, 100U, 490.0f);          /* 1 N */
    CHECK(Lc_Tare_Check(&c1, false, 5.0f) == LC_CAL_LOCKED, "已标定未解锁拒绝去皮");
    CHECK(Lc_Tare_Check(&c1, true, 5.0f) == LC_CAL_OK, "解锁且 1 N 允许去皮");
    CHECK(Lc_Cal_Check(&c1, false) == LC_CAL_LOCKED, "已标定未解锁拒绝标定");
    CHECK(Lc_Cal_Check(&c1, true) == LC_CAL_OK, "解锁后允许标定");
    Lc_Ch_Sample(&c1, 29486 + 8886 * 150, false, 112U, 490.0f);    /* 150 N 预紧 */
    CHECK(Lc_Tare_Check(&c1, true, 5.0f) == LC_CAL_LOADED, "受预紧 150 N 解锁也拒绝去皮");
    Lc_Ch_Sample(&c1, 29486 - 8886 * 6, false, 124U, 490.0f);      /* -6 N */
    CHECK(Lc_Tare_Check(&c1, true, 5.0f) == LC_CAL_LOADED, "负向超阈值同样拒绝");
    c1.cal.scale_cnt_per_n = 0.0f;
    CHECK(Lc_Tare_Check(&c1, false, 5.0f) == LC_CAL_OK, "scale 写 0 后按首次标定放行");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
