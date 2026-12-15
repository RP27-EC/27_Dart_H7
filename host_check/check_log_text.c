/**
 * host_check：log_text.h 事件文字检查(表与上层枚举一致、掩码列全、不越界)。
 * 只验证纯逻辑，不代表日志板或实机通过。
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "log_text.h"
#include "fault.h"
#include "fire_gate.h"
#include "dart_fsm.h"
#include "force_ctrl.h"
#include "dart_app.h"

static int s_ok;
static int s_fail;

/* 期望整行文字一致 */
static void Expect(log_event_e code, int32_t arg, const char *want)
{
    char text[200];

    Log_Event_Text(text, sizeof(text), code, arg);
    if (strcmp(text, want) == 0) {
        s_ok++;
    } else {
        s_fail++;
        printf("  [FAIL] 得到 \"%s\"\n         期望 \"%s\"\n", text, want);
    }
}

/* 期望说明部分(最后一个空格之后)一致，用于逐个枚举核对 */
static void Expect_Word(log_event_e code, int32_t arg, const char *want)
{
    char text[200];
    const char *word;

    Log_Event_Text(text, sizeof(text), code, arg);
    word = strrchr(text, ' ') + 1;
    if (strcmp(word, want) == 0) {
        s_ok++;
    } else {
        s_fail++;
        printf("  [FAIL] 事件 %d arg=%ld 得到 %s，期望 %s\n", (int)code, (long)arg, word, want);
    }
}

static void Check(bool cond, const char *msg)
{
    if (cond) {
        s_ok++;
    } else {
        s_fail++;
        printf("  [FAIL] %s\n", msg);
    }
}

int main(void)
{
    char     text[200];
    char     guard[24];
    uint32_t code;
    size_t   len;

    printf("1. 表长与枚举一致\n");
    Check(LOG_TAB_NUM(s_evt_name) == LOG_EVT_NUM, "事件名表长");
    Check(LOG_TAB_NUM(s_log_mode) == DART_MODE_AUTO + 1U, "模式表长");
    Check(LOG_TAB_NUM(s_log_step) == SHOT_STEP_NUM, "步骤表长");
    Check(LOG_TAB_NUM(s_log_fault) == FAULT_NUM, "故障表长");
    Check((1UL << (LOG_TAB_NUM(s_log_fire_deny) - 1U)) == FIRE_DENY_CONFIRM, "释放拒绝表长");
    Check((1UL << (LOG_TAB_NUM(s_log_start_deny) - 1U)) == START_DENY_FEED_UNCAL, "启动拒绝表长");
    Check((1UL << (LOG_TAB_NUM(s_log_unload_deny) - 1U)) == OPEN_DENY_NOT_UP, "卸力拒绝表长");
    Check((1UL << (LOG_TAB_NUM(s_log_degrade) - 1U)) == DART_DEGRADE_VISION, "降级表长");
    Check(LOG_TAB_NUM(s_log_force_err) == FORCE_ERR_CANCEL + 1U, "力环失败表长");
    Check(LOG_TAB_NUM(s_log_reset) == DART_RESET_PIN + 1U, "复位原因表长");

    printf("2. 逐项顺序\n");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_MODE, "MODE");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_RC, "RC_OFFLINE");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_FAULT, "FAULT");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_MOTOR, "MOTOR_OFFLINE");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_NOT_ZEROED, "NOT_ZEROED");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_NOT_LOCKED, "TRIGGER_NOT_LOCKED");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_LOADER_POS, "LOADER_NOT_UP");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_YAW, "YAW_NOT_READY");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_TENSION, "TENSION_NOT_READY");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_FEEDER, "FEEDER_BUSY");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_JUDGE, "JUDGE");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_CONFIRM, "NO_CONFIRM");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_NOT_ZEROED, "NOT_ZEROED");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_ENERGY_UNKNOWN, "ENERGY_UNKNOWN");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_ENERGY_STORED, "ENERGY_STORED");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_MAGAZINE, "MAGAZINE_EMPTY");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_FAULT, "FAULT");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_MOTOR, "MOTOR_OFFLINE");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_BUSY, "FEEDER_BUSY");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_FEED_BROKEN, "FEED_BROKEN");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_FEED_UNCAL, "FEED_UNCALIBRATED");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_NOT_ZEROED, "LOADER_NOT_ZEROED");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_MOTOR, "LOADER_OFFLINE");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_FAULT, "AXIS_FAULT");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_TENSION, "TENSION_NOT_ZEROED");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_NOT_HOOKED, "FORCE_LOW_NOT_HOOKED");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_HOOKED, "FORCE_HIGH_HOOKED");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_FORCE_BAD, "FORCE_INVALID");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_NOT_UP, "LOADER_NOT_UP");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_RC_OFFLINE, "RC_OFFLINE");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_LOADER_L_OFFLINE, "LOADER_L_OFFLINE");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_LOADER_R_OFFLINE, "LOADER_R_OFFLINE");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_TENSION_OFFLINE, "TENSION_OFFLINE");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_YAW_OFFLINE, "YAW_OFFLINE");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_LOADER_AXIS, "LOADER_AXIS");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_TENSION_AXIS, "TENSION_AXIS");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_YAW_AXIS, "YAW_AXIS");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_SHOT_TIMEOUT, "SHOT_TIMEOUT");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_SHOT_REQUEST_REJECT, "SHOT_REQUEST_REJECT");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_FORCE_LOOP, "FORCE_LOOP");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_VISION_AIM, "VISION_AIM");
    Expect_Word(LOG_EVT_FAULT_CLEAR, FAULT_CAN_INIT, "CAN_INIT");
    Expect_Word(LOG_EVT_SHOT_STEP, SHOT_LOCK, "LOCK");
    Expect_Word(LOG_EVT_SHOT_STEP, SHOT_AIM_TENSION, "AIM_TENSION");
    Expect_Word(LOG_EVT_SHOT_STEP, SHOT_ARMED, "ARMED");
    Expect_Word(LOG_EVT_SHOT_ABORTED, SHOT_LOAD_DOWN, "LOAD_DOWN");
    Expect_Word(LOG_EVT_MODE_CHANGE, DART_MODE_SEMI_AUTO, "SEMI_AUTO");
    Expect_Word(LOG_EVT_FORCE_FAIL, FORCE_ERR_SENSOR, "SENSOR");
    Expect_Word(LOG_EVT_FORCE_FAIL, FORCE_ERR_TRIM_LIMIT, "TRIM_LIMIT");
    Expect_Word(LOG_EVT_DEGRADE, DART_DEGRADE_VISION, "VISION");
    Expect_Word(LOG_EVT_RESET, DART_RESET_SOFT, "SOFT");

    printf("3. 整行格式\n");
    Expect(LOG_EVT_START_DENIED, 51, "EVT START_DENIED arg=51 NOT_ZEROED|ENERGY_UNKNOWN|FAULT|MOTOR_OFFLINE");
    Expect(LOG_EVT_BOOT, 0x000200, "EVT BOOT arg=512 V0.2.0");
    Expect(LOG_EVT_SHOT_RELEASED, 2, "EVT RELEASED arg=2");
    Expect(LOG_EVT_PRESET, 0, "EVT PRESET arg=0 DENIED");
    Expect(LOG_EVT_PARK, 1, "EVT PARK arg=1 OK");
    Expect(LOG_EVT_SAFE_RETREAT, 1, "EVT SAFE_RETREAT arg=1 START");
    Expect(LOG_EVT_FIRE_DENIED, 0, "EVT FIRE_DENIED arg=0");

    printf("4. 越界\n");
    Expect(LOG_EVT_FAULT_SET, 99, "EVT FAULT_SET arg=99 ?");
    Expect(LOG_EVT_FAULT_SET, -1, "EVT FAULT_SET arg=-1 ?");
    Expect(LOG_EVT_START_DENIED, 1 << 20, "EVT START_DENIED arg=1048576 BIT20");
    Expect((log_event_e)LOG_EVT_NUM, 1, "EVT UNKNOWN arg=1");
    Log_Event_Text(text, sizeof(text), LOG_EVT_FIRE_DENIED, 0xFFF);
    Check((strlen(text) < sizeof(text) - 1U) && (strstr(text, "|NO_CONFIRM") != NULL), "全部原因一行放得下");
    for (code = 0U; code <= LOG_EVT_NUM; code++) {
        for (len = 1U; len <= 16U; len++) {
            memset(guard, 0x5A, sizeof(guard));
            Log_Event_Text(guard, len, (log_event_e)code, -1);
            if ((memchr(guard, '\0', len) == NULL) || (guard[len] != 0x5A)) {
                Check(false, "小缓冲越界或未结尾");
            }
        }
        for (len = 17U; len < sizeof(text); len++) {
            memset(text, 0x5A, sizeof(text));
            Log_Event_Text(text, len, (log_event_e)code, -1);
            if ((memchr(text, '\0', len) == NULL) || (text[len] != 0x5A)) {
                Check(false, "截断越界或未结尾");
            }
        }
    }

    printf("结果：通过 %d，失败 %d\n", s_ok, s_fail);
    return (s_fail != 0) ? 1 : 0;
}
