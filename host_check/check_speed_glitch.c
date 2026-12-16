/**
 * @brief  转速反馈拼字节毛刺过滤检查(被测：speed_glitch.h)
 */
#include <stdio.h>
#include <string.h>
#include "speed_glitch.h"

static int s_pass;
static int s_fail;

static void Check(bool ok, const char *msg)
{
    if (ok) {
        s_pass++;
    } else {
        s_fail++;
        printf("  [FAIL] %s\n", msg);
    }
}

static void Run(const int16_t *in, const int16_t *want, int n, uint32_t drop, const char *msg)
{
    speed_glitch_t f;
    bool ok = true;
    int i;

    memset(&f, 0, sizeof(f));
    for (i = 0; i < n; i++) {
        if (Speed_Glitch_Filter(&f, in[i]) != want[i]) {
            ok = false;
        }
    }
    Check(ok && (f.drop_cnt == drop), msg);
}

int main(void)
{
    /* 2026-12-16 实测片段 */
    const int16_t a[] = {4, 0, -252, 4, 4},       aw[] = {4, 0, 0, 4, 4};
    const int16_t b[] = {4, 4, 256, 0, 4},        bw[] = {4, 4, 4, 0, 4};
    const int16_t c[] = {-2010, -1798, -2054, -1800}, cw[] = {-2010, -1798, -1798, -1800};
    /* 真实阶跃保持：只晚一帧 */
    const int16_t d[] = {0, 256, 256, 256},       dw[] = {0, 0, 256, 256};
    /* 8000 rpm 起步实测的大跳变：差 627、406、315 照收 */
    const int16_t e[] = {2212, 2839, 3245, 3560}, ew[] = {2212, 2839, 3245, 3560};
    /* 真实加速恰好约 256：晚一帧后跟上 */
    const int16_t m[] = {2839, 3110, 3516},       mw[] = {2839, 2839, 3516};
    /* 持续每帧 +256：最多晚一帧，不会卡住 */
    const int16_t g[] = {0, 256, 512, 768, 1024}, gw[] = {0, 0, 512, 512, 1024};
    /* 首帧直接采用；边界值不溢出 */
    const int16_t h[] = {256, 250},               hw[] = {256, 250};
    const int16_t k[] = {-32768, 32767, -32768},  kw[] = {-32768, 32767, -32768};

    Run(a, aw, 5, 1U, "静止负跳应丢一帧");
    Run(b, bw, 5, 1U, "静止正跳应丢一帧");
    Run(c, cw, 4, 1U, "匀速中拼错应丢一帧");
    Run(d, dw, 4, 1U, "真实阶跃最多晚一帧");
    Run(e, ew, 4, 0U, "急加速大跳变不应丢");
    Run(m, mw, 3, 1U, "真实加速恰好约 256 只晚一帧");
    Run(g, gw, 5, 2U, "连续 256 不应卡住");
    Run(h, hw, 2, 0U, "首帧直接采用");
    Run(k, kw, 3, 0U, "边界值不溢出");

    printf("speed_glitch: pass %d, fail %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
