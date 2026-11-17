/**
 * @file    check_led_rule.c
 * @brief   上位机纯逻辑检查：led_rule.c 的单灯优先级与闪烁相位
 * @note    只检查颜色选择，不涉及 WS2812 时序；结论只表示"逻辑符合预期"。
 */
#include <stdio.h>
#include <string.h>
#include "led_rule.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) { s_pass++; }                                       \
        else { s_fail++; printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } \
    } while (0)

/* 快闪亮相 t=0，灭相 t=125；慢闪亮相 t=0，灭相 t=500 */
#define T_ON        (0U)
#define T_FAST_OFF  (125U)
#define T_SLOW_OFF  (500U)

static led_rule_in_t all_ok(void)
{
    led_rule_in_t in;
    memset(&in, 0, sizeof(in));
    in.rc_online = true;
    in.motors_online = true;
    return in;
}

int main(void)
{
    led_rule_in_t in;
    led_rule_out_t out;

    printf("1. 正常与等待状态\n");
    in = all_ok();
    out = Led_Rule_Select(&in, T_SLOW_OFF);
    CHECK(out.color == LED_COLOR_GREEN && out.on, "全在线应绿色常亮");
    in.motors_online = false;
    out = Led_Rule_Select(&in, T_SLOW_OFF);
    CHECK(out.color == LED_COLOR_BLUE && out.on, "仅遥控在线应蓝色常亮");
    in.rc_online = false;
    out = Led_Rule_Select(&in, T_ON);
    CHECK(out.color == LED_COLOR_BLUE && out.on, "遥控离线应蓝色慢闪(亮相)");
    out = Led_Rule_Select(&in, T_SLOW_OFF);
    CHECK(out.color == LED_COLOR_BLUE && !out.on, "遥控离线应蓝色慢闪(灭相)");

    printf("2. 储能优先级最高\n");
    in = all_ok();
    in.stored = true;
    in.fault = true;
    in.aborted = true;
    in.zeroing = true;
    in.energy_unknown = true;
    out = Led_Rule_Select(&in, T_ON);
    CHECK(out.color == LED_COLOR_RED && out.on, "储能+故障应红色快闪(亮相)");
    out = Led_Rule_Select(&in, T_FAST_OFF);
    CHECK(out.color == LED_COLOR_RED && !out.on, "储能+故障应红色快闪(灭相)");

    printf("3. 故障、中止、找零、未确认依次让位\n");
    in.stored = false;
    out = Led_Rule_Select(&in, T_FAST_OFF);
    CHECK(out.color == LED_COLOR_RED && out.on, "故障应红色常亮");
    in.fault = false;
    out = Led_Rule_Select(&in, T_ON);
    CHECK(out.color == LED_COLOR_RED && out.on, "中止应红色慢闪(亮相)");
    out = Led_Rule_Select(&in, T_SLOW_OFF);
    CHECK(out.color == LED_COLOR_RED && !out.on, "中止应红色慢闪(灭相)");
    in.aborted = false;
    out = Led_Rule_Select(&in, T_FAST_OFF);
    CHECK(out.color == LED_COLOR_GREEN && !out.on, "找零应绿色快闪(灭相)");
    in.zeroing = false;
    out = Led_Rule_Select(&in, T_ON);
    CHECK(out.color == LED_COLOR_YELLOW && out.on, "储能未确认应黄色慢闪(亮相)");
    out = Led_Rule_Select(&in, T_SLOW_OFF);
    CHECK(out.color == LED_COLOR_YELLOW && !out.on, "储能未确认应黄色慢闪(灭相)");

    printf("4. 储能时任何时刻都不显示绿色\n");
    {
        uint32_t t;
        int green_seen = 0;
        in = all_ok();
        in.stored = true;
        for (t = 0U; t < 2000U; t += 50U) {
            out = Led_Rule_Select(&in, t);
            if (out.color != LED_COLOR_RED) {
                green_seen = 1;
            }
        }
        CHECK(green_seen == 0, "储能期间颜色必须一直是红色");
    }

    printf("5. 空指针保护\n");
    out = Led_Rule_Select(NULL, T_ON);
    CHECK(out.color == LED_COLOR_RED && out.on, "NULL 应红色常亮");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
