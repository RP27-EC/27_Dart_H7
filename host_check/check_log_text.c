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

/* 期望说明部分(冒号之后)一致，用于逐个枚举核对 */
static void Expect_Word(log_event_e code, int32_t arg, const char *want)
{
    char text[200];
    const char *word;

    Log_Event_Text(text, sizeof(text), code, arg);
    word = strstr(text, "：") + strlen("：");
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

/* UTF-8 完整：每个首字节后跟足够的续字节 */
static bool Utf8_Ok(const char *s)
{
    while (*s != '\0') {
        unsigned char c = (unsigned char)*s++;
        int n = (c < 0x80U) ? 0 : ((c & 0xE0U) == 0xC0U) ? 1 : ((c & 0xF0U) == 0xE0U) ? 2 : -1;

        if (n < 0) {
            return false;
        }
        for (; n > 0; n--) {
            if (((unsigned char)*s++ & 0xC0U) != 0x80U) {
                return false;
            }
        }
    }
    return true;
}

int main(void)
{
    char     text[200];
    char     guard[24];
    uint32_t code;
    size_t   len;

    printf("1. 表长与枚举一致\n");
    Check(LOG_TAB_NUM(s_log_mode) == DART_MODE_AUTO + 1U, "模式表长");
    Check(LOG_TAB_NUM(s_log_step) == SHOT_STEP_NUM, "步骤表长");
    Check(LOG_TAB_NUM(s_log_fault) == FAULT_NUM, "故障表长");
    Check((1UL << (LOG_TAB_NUM(s_log_fire_deny) - 1U)) == FIRE_DENY_CONFIRM, "释放拒绝表长");
    Check((1UL << (LOG_TAB_NUM(s_log_start_deny) - 1U)) == START_DENY_HOOK_ASK, "启动拒绝表长");
    Check((1UL << (LOG_TAB_NUM(s_log_unload_deny) - 1U)) == OPEN_DENY_NOT_UP, "卸力拒绝表长");
    Check((1UL << (LOG_TAB_NUM(s_log_degrade) - 1U)) == DART_DEGRADE_VISION, "降级表长");
    Check(LOG_TAB_NUM(s_log_force_err) == FORCE_ERR_CANCEL + 1U, "力环失败表长");
    Check(LOG_TAB_NUM(s_log_reset) == DART_RESET_PIN + 1U, "复位原因表长");

    printf("2. 逐项顺序\n");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_MODE, "不在半自动档");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_RC, "遥控离线");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_FAULT, "有故障");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_MOTOR, "电机离线");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_NOT_ZEROED, "未找零");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_NOT_LOCKED, "撒放器未锁止");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_LOADER_POS, "上膛没回位");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_YAW, "Yaw没到位");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_TENSION, "变力没到位");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_FEEDER, "供弹未结束");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_JUDGE, "裁判不允许");
    Expect_Word(LOG_EVT_FIRE_DENIED, FIRE_DENY_CONFIRM, "缺双控件确认");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_NOT_ZEROED, "未找零");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_ENERGY_UNKNOWN, "储能未确认");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_ENERGY_STORED, "已储能");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_MAGAZINE, "四发已打完");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_FAULT, "有故障");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_MOTOR, "电机离线");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_BUSY, "供弹未结束");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_FEED_BROKEN, "供弹中断过");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_FEED_UNCAL, "供弹未标定");
    Expect_Word(LOG_EVT_START_DENIED, START_DENY_HOOK_ASK, "测力断，未确认没扣着");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_NOT_ZEROED, "上膛未找零");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_MOTOR, "上膛电机离线");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_FAULT, "上膛或变力故障");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_TENSION, "变力未找零");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_NOT_HOOKED, "拉力低未扣住");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_HOOKED, "拉力高疑扣住");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_FORCE_BAD, "测力无效");
    Expect_Word(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_NOT_UP, "上膛不在顶部");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_RC_OFFLINE, "遥控离线");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_LOADER_L_OFFLINE, "上膛左电机离线");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_LOADER_R_OFFLINE, "上膛右电机离线");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_TENSION_OFFLINE, "变力电机离线");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_YAW_OFFLINE, "Yaw电机离线");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_LOADER_AXIS, "上膛轴超时或堵转");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_TENSION_AXIS, "变力轴超时或堵转");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_YAW_AXIS, "Yaw轴超时或堵转");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_SHOT_TIMEOUT, "单发步骤超时");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_SHOT_REQUEST_REJECT, "动作请求被拒");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_FORCE_LOOP, "力闭环失败");
    Expect_Word(LOG_EVT_FAULT_SET, FAULT_VISION_AIM, "视觉精瞄失败");
    Expect_Word(LOG_EVT_FAULT_CLEAR, FAULT_CAN_INIT, "CAN启动失败");
    Expect_Word(LOG_EVT_SHOT_STEP, SHOT_LOCK, "锁止");
    Expect_Word(LOG_EVT_SHOT_STEP, SHOT_AIM_TENSION, "瞄准调力");
    Expect_Word(LOG_EVT_SHOT_STEP, SHOT_ARMED, "待发");
    Expect_Word(LOG_EVT_SHOT_ABORTED, SHOT_LOAD_DOWN, "慢速下拉");
    Expect_Word(LOG_EVT_MODE_CHANGE, DART_MODE_SEMI_AUTO, "半自动");
    Expect_Word(LOG_EVT_FORCE_FAIL, FORCE_ERR_SENSOR, "测力无效");
    Expect_Word(LOG_EVT_FORCE_FAIL, FORCE_ERR_TRIM_LIMIT, "修正超限");
    Expect_Word(LOG_EVT_DEGRADE, DART_DEGRADE_VISION, "Yaw改用预设");
    Expect_Word(LOG_EVT_RESET, DART_RESET_SOFT, "软件复位");

    printf("3. 整行格式\n");
    Expect(LOG_EVT_START_DENIED, 51, "不能启动(51)：未找零、储能未确认、有故障、电机离线");
    Expect(LOG_EVT_UNLOAD_DENIED, UNLOAD_DENY_NOT_HOOKED, "不能卸力(16)：拉力低未扣住");
    Expect(LOG_EVT_UNLOAD_DENIED, OPEN_DENY_HOOKED, "不能打开撒放器(32)：拉力高疑扣住");
    Check(LOG_OPEN_DENY_MASK == (OPEN_DENY_HOOKED | OPEN_DENY_FORCE_BAD | OPEN_DENY_NOT_UP), "打开被拒位");
    Expect(LOG_EVT_BOOT, 0x000200, "开机：固件V0.2.0");
    Expect(LOG_EVT_SHOT_RELEASED, 2, "第2发：已发出释放命令");
    Expect(LOG_EVT_PRESET, 0, "找零后去记忆点：被拒");
    Expect(LOG_EVT_PARK, 1, "收机：执行");
    Expect(LOG_EVT_SAFE_RETREAT, 1, "断力前送回上膛：开始");
    Expect(LOG_EVT_FAULT_CLEAR, 0, "故障恢复：遥控离线");

    printf("4. 越界与截断\n");
    Expect(LOG_EVT_FAULT_SET, 99, "故障：未知(99)");
    Expect(LOG_EVT_FAULT_SET, -1, "故障：未知(4294967295)");
    Expect(LOG_EVT_START_DENIED, 1 << 20, "不能启动(1048576)：未知位20");
    Expect((log_event_e)LOG_EVT_NUM, 1, "未知事件18(1)");
    Log_Event_Text(text, sizeof(text), LOG_EVT_FIRE_DENIED, 0xFFF);
    Check(strcmp(text + strlen(text) - strlen("等"), "等") == 0, "原因过多时以\"等\"结尾");
    Check(Utf8_Ok(text), "截断后没有半个汉字");
    Log_Event_Text(text, sizeof(text), LOG_EVT_START_DENIED, 0x1FF);
    Check(strstr(text, "供弹未标定") != NULL, "启动被拒全部原因放得下");
    Log_Event_Text(text, sizeof(text), LOG_EVT_UNLOAD_DENIED, 0xFF);
    Check(strstr(text, "上膛不在顶部") != NULL, "卸力被拒全部原因放得下");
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
