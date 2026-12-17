/**
 * host_check：screen_text.h 文字表与选字逻辑检查(含事件环 tf_log.c)。
 * 只验证纯逻辑，不代表串口屏显示或实机通过。
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "screen_text.h"

static int s_ok;
static int s_fail;

#define CHECK(cond, msg)                                         \
    do {                                                         \
        if (cond) {                                              \
            s_ok++;                                              \
        } else {                                                 \
            s_fail++;                                            \
            printf("  [FAIL] %s (line %d)\n", msg, __LINE__);    \
        }                                                        \
    } while (0)

/* 文字合法：非空、GB2312 成对、24px 字库下不超过 max_px */
static bool Text_Ok(const char *s, int max_px)
{
    int px = 0;

    if ((s == NULL) || (*s == '\0')) {
        return false;
    }
    while (*s != '\0') {
        unsigned char c = (unsigned char)*s;

        if (c >= 0x80U) {
            unsigned char d = (unsigned char)s[1];

            if ((c < 0xA1U) || (c > 0xF7U) || (d < 0xA1U) || (d > 0xFEU)) {
                return false;
            }
            px += 24;
            s += 2;
        } else {
            if ((c == '"') || (c == '\\')) {
                return false;   /* 会打断屏指令 */
            }
            px += 12;
            s += 1;
        }
    }
    return px <= max_px;
}

static void Check_Tab(const char *const *tab, int num, int max_px, const char *name)
{
    int i;

    for (i = 0; i < num; i++) {
        if (!Text_Ok(tab[i], max_px)) {
            printf("  %s[%d]\n", name, i);
        }
        CHECK(Text_Ok(tab[i], max_px), "文字为空、非 GB2312 或超宽");
    }
}

int main(void)
{
    log_rec_t rec;
    char text[64];
    uint32_t i;

    printf("1. 文字表完整、为 GB2312、一行放得下\n");
    Check_Tab(s_fault_name, FAULT_NUM, 320, "fault_name");
    Check_Tab(s_fault_hint, FAULT_NUM, 408, "fault_hint");
    Check_Tab(s_note_name, SCREEN_NOTE_NUM, 320, "note_name");
    Check_Tab(s_note_hint, SCREEN_NOTE_NUM, 408, "note_hint");
    Check_Tab(s_fire_deny, SCREEN_FIRE_DENY_NUM, 200, "fire");
    Check_Tab(s_start_deny, SCREEN_START_DENY_NUM, 200, "start");
    Check_Tab(s_unload_deny, SCREEN_UNLOAD_DENY_NUM, 200, "unload");
    Check_Tab(s_fire_hint, SCREEN_FIRE_DENY_NUM, 408, "fire_hint");
    Check_Tab(s_start_hint, SCREEN_START_DENY_NUM, 408, "start_hint");
    Check_Tab(s_unload_hint, SCREEN_UNLOAD_DENY_NUM, 408, "unload_hint");
    Check_Tab(&s_abort_hint, 1, 408, "abort_hint");
    Check_Tab(s_force_err, SCREEN_FORCE_ERR_NUM, 200, "force");
    Check_Tab(&s_axis_err[1], SCREEN_AXIS_ERR_NUM - 1, 100, "axis");
    Check_Tab(s_step_name, SHOT_STEP_NUM, 200, "step");

    printf("2. 表长与枚举一致\n");
    CHECK(FIRE_DENY_CONFIRM == (1UL << (SCREEN_FIRE_DENY_NUM - 1U)), "发射拒绝原因数");
    CHECK(START_DENY_FEED_UNCAL == (1UL << (SCREEN_START_DENY_NUM - 1U)), "启动拒绝原因数");
    CHECK(OPEN_DENY_NOT_UP == (1UL << (SCREEN_UNLOAD_DENY_NUM - 1U)), "卸力拒绝原因数");
    CHECK(FORCE_ERR_CANCEL == (int)(SCREEN_FORCE_ERR_NUM - 1U), "力环失败原因数");
    CHECK(MECH_AXIS_ERR_OFFLINE == (int)(SCREEN_AXIS_ERR_NUM - 1U), "轴故障原因数");

    printf("3. 拒绝原因选字\n");
    Screen_Deny_Text(text, sizeof(text), FIRE_DENY_FAULT, FIRE_DENY_FAULT, s_fire_deny, SCREEN_FIRE_DENY_NUM);
    CHECK(strcmp(text, s_fire_deny[2]) == 0, "只有故障时显示有故障");
    Screen_Deny_Text(text, sizeof(text), FIRE_DENY_FAULT | FIRE_DENY_RC, FIRE_DENY_FAULT, s_fire_deny, SCREEN_FIRE_DENY_NUM);
    CHECK(strcmp(text, s_fire_deny[1]) == 0, "遥控离线引起的故障只报遥控离线");
    Screen_Deny_Text(text, sizeof(text), FIRE_DENY_YAW | FIRE_DENY_TENSION, 0U, s_fire_deny, SCREEN_FIRE_DENY_NUM);
    CHECK((strncmp(text, s_fire_deny[7], strlen(s_fire_deny[7])) == 0) && (strchr(text, '2') != NULL), "两条原因应注明 2 项");

    rec.ms = 0U;
    rec.code = LOG_EVT_FIRE_DENIED;
    rec.arg = (int32_t)(FIRE_DENY_FAULT | FIRE_DENY_TENSION);
    CHECK(Screen_Event_Hint(&rec) == s_fire_hint[8], "怎么办应与显示的原因是同一条");
    rec.arg = (int32_t)FIRE_DENY_FAULT;
    CHECK(Screen_Event_Hint(&rec) == s_fire_hint[2], "只有故障时提示看故障页");
    rec.code = LOG_EVT_START_DENIED;
    rec.arg = (int32_t)(START_DENY_ENERGY_STORED | START_DENY_FAULT);
    CHECK(Screen_Event_Hint(&rec) == s_start_hint[2], "已储能时提示卸力");
    rec.arg = 0;
    CHECK(Screen_Event_Hint(&rec)[0] == '\0', "没有原因位时不给提示");
    rec.code = LOG_EVT_SHOT_RELEASED;
    CHECK(Screen_Event_Hint(&rec)[0] == '\0', "正常事件不给提示");

    printf("4. 每种事件都有文字，加时间后一行放得下\n");
    for (i = 0U; i < (uint32_t)LOG_EVT_NUM; i++) {
        rec.code = (uint8_t)i;
        rec.ms = 0U;
        rec.arg = 1;
        if ((i == LOG_EVT_SHOT_STEP) || (i == LOG_EVT_MODE_CHANGE)) {
            continue;
        }
        Screen_Event_Text(text, sizeof(text), &rec);
        CHECK(Text_Ok(text, 456 - 72) && (strncmp(text, "EVT", 3U) != 0), "事件文字");
    }
    rec.code = LOG_EVT_FAULT_SET;
    rec.arg = 99;
    Screen_Event_Text(text, sizeof(text), &rec);
    CHECK(strcmp(text, "?") == 0, "故障码越界不越表");
    rec.code = LOG_EVT_FAULT_CLEAR;
    rec.arg = -1;
    Screen_Event_Text(text, sizeof(text), &rec);
    CHECK(text[0] != '\0', "负参数不越表");
    rec.code = LOG_EVT_START_DENIED;
    rec.arg = 0x1FF;
    Screen_Event_Text(text, sizeof(text), &rec);
    CHECK(Text_Ok(text, 408), "最长拒绝原因放得进总览页");

    rec.code = LOG_EVT_UNLOAD_DENIED;
    rec.arg = (int32_t)(OPEN_DENY_HOOKED | OPEN_DENY_NOT_UP);
    Screen_Event_Text(text, sizeof(text), &rec);
    CHECK(Text_Ok(text, 408), "打开被拒原因放得进总览页");

    printf("5. 最近事件环\n");
    CHECK(!Log_Rec_Get(0U, &rec), "没有事件时取不到");
    (void)Log_Event(LOG_EVT_SHOT_STEP, 3);
    (void)Log_Event(LOG_EVT_MODE_CHANGE, 1);
    (void)Log_Event(LOG_EVT_PRESET, 1);
    (void)Log_Event(LOG_EVT_SAFE_RETREAT, 0);
    CHECK(Log_Rec_Total() == 0U, "正常流程事件不占记录");
    for (i = 0U; i < 40U; i++) {
        (void)Log_Event(LOG_EVT_SHOT_RELEASED, (int32_t)i);
    }
    CHECK(Log_Rec_Get(0U, &rec) && (rec.arg == 39), "第 0 条为最新");
    CHECK(Log_Rec_Get(LOG_REC_MAX - 1U, &rec) && (rec.arg == 8), "最旧一条为 40-32=8");
    CHECK(!Log_Rec_Get(LOG_REC_MAX, &rec), "超出条数取不到");

    printf("结果：通过 %d，失败 %d\n", s_ok, s_fail);
    return (s_fail != 0) ? 1 : 0;
}
