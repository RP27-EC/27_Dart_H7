/**
 ******************************************************************************
 * @file    screen_protocol.c
 * @author  RobotPilots 镖架电控
 * @brief   串口屏接口实现
 * @version V1.9
 * @date    2026-12-16
 ******************************************************************************
 * @attention
 *  1. Screen_Rx 在 USART10 空闲中断中被调用，只把字节放进环形缓冲。
 *  2. Screen_Poll 在 CommunityTask(10ms)中调用：解析请求、执行调参、
 *     每次最多发起一组 DMA 发送(不阻塞)。上一组未发完时本周期不发。
 *  3. 发送内容为 TJC 文本指令，GB2312 编码，每条以 FF FF FF 结尾；
 *     写入的都是屏上全局控件，屏不在该页时也能写入。
 *  4. 中文字符串以 GB2312 字节转义写出(源文件为 UTF-8)，注释给出原文。
 *  5. V1.6：sys 页"保存到 Flash"(0x20 动作 1)转给 dart_param，下一周期
 *     执行；结果显示在 sys 页 t_msg 与 t_save。保存条件与调试器保存相同。
 *  6. V1.7(屏协议 V3)：变力位置在屏上以 0.01mm 显示和输入，主控内部仍用
 *     count，按 TENSION_CNT_PER_MM 换算。应用时某格与当前值换算后相同则
 *     保留原 count，避免只改别的格时记位值被舍入改动(误差≤0.005mm)。
 *  7. V1.8(屏协议 V4)：新增故障、记录、检查页；shot 页应用后若在安全档
 *     顺带保存 Flash。文字表与选字逻辑在 screen_text.h。
 *  8. V1.9(屏协议 V5)：Yaw 也可记位(动作 31~35)，规则与变力相同。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "screen_protocol.h"
#include <string.h>

#if DART_SCREEN_ENABLE
#include <stdarg.h>
#include <stdio.h>
#include "cmsis_os.h"
#include "drv_uart.h"
#include "screen_frame.h"
#include "screen_text.h"
#include "loader.h"
#include "trigger.h"
#include "yaw.h"
#include "tension.h"
#include "dart_motor.h"
#include "rc_sensor.h"
#include "dart_param.h"
#if DART_JUDGE_ENABLE
#include "judge_protocol.h"
#endif
#if DART_LOADCELL_ENABLE
#include "loadcell.h"
#endif
#endif

/* Exported variables --------------------------------------------------------*/
volatile screen_stat_t g_screen_stat;

#if DART_SCREEN_ENABLE
/* Private macro -------------------------------------------------------------*/
#define SCREEN_RING_SIZE          (256U)   /* 接收环形缓冲 B，须为 2 的幂 */
#define SCREEN_TX_BUF_LEN         (1024U)   /* 单组发送上限 B */
#define SCREEN_STATUS_PERIOD_MS   (200U)   /* 状态推送周期 ms */
#define SCREEN_LIST_PERIOD_MS     (1000U)  /* 列表无变化时重发 ms */
#define SCREEN_DENY_SHOW_MS       (30000U) /* 被拒提示显示时长 ms */
#define SCREEN_HINT_ALT_MS        (2000U)  /* 总览页 原因/怎么办 轮流显示 ms */
#define SCREEN_DIAG_ROWS          (3U)     /* 故障页每页条数 */
#define SCREEN_REC_ROWS           (7U)     /* 记录页每页条数 */
#define SCREEN_LINK_VAL           (3)      /* 每次推送写入的 lk */
#define SCREEN_YAW_CMM_ABS_MAX   (36000)  /* Yaw 输入上限 0.01mm */
#define SCREEN_TEN_CMM_ABS_MAX    (100000) /* 变力输入上限 0.01mm */

/* 文字颜色 RGB565，与 Screen/tools/layout.py 配色一致 */
#define COL_TEXT     (63391U)    /* 普通 */
#define COL_MUTED    (44440U)    /* 次要 */
#define COL_GOOD     (28409U)    /* 正常 */
#define COL_BAD      (64269U)    /* 故障 */
#define COL_WARN     (65002U)    /* 提醒 */

#define PUSH_MSG     (1U << 0)   /* 提示信息 */
#define PUSH_SHOT    (1U << 1)   /* 调参页参数回读 */
#define PUSH_STATUS  (1U << 2)   /* 周期状态 */

/* Private variables ---------------------------------------------------------*/
extern UART_HandleTypeDef huart10;   /* 串口屏 USART10 */

static uint8_t           s_ring[SCREEN_RING_SIZE];
static volatile uint16_t s_ring_head;     /* 中断写 */
static volatile uint16_t s_ring_tail;     /* Poll 读 */
static screen_parser_t   s_parser;

/* 发送缓冲随全部 RW/ZI 放在 AXI SRAM(见 DM-MC02.sct)，DMA 可访问 */
static uint8_t  s_tx_buf[SCREEN_TX_BUF_LEN] __attribute__((aligned(32)));
static uint16_t s_tx_len;                 /* 正在组的长度 */
static uint32_t s_pending;                /* 待推送组 PUSH_* */
static uint32_t s_last_status_ms;         /* 上次状态推送 ms */
static uint8_t  s_page;                   /* 屏当前页面 */
static uint8_t  s_msg_page;               /* 提示信息所在页 */
static const char *s_msg;                 /* 待推送提示(GB2312) */
static bool     s_save_wait;              /* 已转交保存，等结果 */
static uint32_t s_save_seen;              /* 转交时的 done_cnt */
static uint8_t  s_save_page;              /* 保存结果提示到的页面 */
static uint8_t  s_list_page;              /* 故障/记录页当前页，从 0 */
static uint32_t s_list_key;               /* 列表内容标识，变化即重发 */
static uint32_t s_list_ms;                /* 列表上次发送 ms */

/* 提示信息(GB2312) */
static const char s_msg_ok[]     = "\xD2\xD1\xD3\xA6\xD3\xC3";                 /* 已应用 */
static const char s_msg_nosave[] = "\xD2\xD1\xD3\xA6\xD3\xC3\xCE\xB4\xB1\xA3\xB4\xE6"; /* 已应用未保存 */
static const char s_msg_range[]  = "\xD4\xBD\xBD\xE7\xCE\xB4\xD3\xA6\xD3\xC3"; /* 越界未应用 */
static const char s_msg_nozero[] = "\xB1\xE4\xC1\xA6\xCE\xB4\xD5\xD2\xC1\xE3";   /* 变力未找零 */
static const char s_msg_offl[]   = "\xB1\xE4\xC1\xA6\xC0\xEB\xCF\xDF";   /* 变力离线 */
static const char s_msg_move[]   = "\xB1\xE4\xC1\xA6\xCE\xB4\xCD\xA3\xCE\xC8";   /* 变力未停稳 */
static const char s_msg_ynozero[] = "Yaw\xCE\xB4\xD5\xD2\xC1\xE3"; /* Yaw未找零 */
static const char s_msg_yoffl[]  = "Yaw\xC0\xEB\xCF\xDF";           /* Yaw离线 */
static const char s_msg_ymove[]  = "Yaw\xCE\xB4\xCD\xA3\xCE\xC8"; /* Yaw未停稳 */
static const char s_msg_busy[]   = "\xC1\xF7\xB3\xCC\xD6\xD0\xBE\xDC\xBE\xF8"; /* 流程中拒绝 */
static const char s_msg_unsup[]  = "\xD4\xDD\xB2\xBB\xD6\xA7\xB3\xD6";         /* 暂不支持 */
static const char s_msg_read[]   = "\xD2\xD1\xBB\xD8\xB6\xC1";                 /* 已回读 */
static const char s_msg_len[]    = "\xD6\xA1\xB3\xA4\xB6\xC8\xB4\xED\xCE\xF3"; /* 帧长度错误 */
static const char s_msg_saving[] = "\xB1\xA3\xB4\xE6\xD6\xD0";                 /* 保存中 */
static const char s_msg_saved[]  = "\xD2\xD1\xB1\xA3\xB4\xE6";                 /* 已保存 */
static const char s_msg_safe[]   = "\xD0\xE8\xB0\xB2\xC8\xAB\xB5\xB5";         /* 需安全档 */
static const char s_msg_sfail[]  = "\xB1\xA3\xB4\xE6\xCA\xA7\xB0\xDC";         /* 保存失败 */
static const char s_msg_wdg[]    = "\xBF\xB4\xC3\xC5\xB9\xB7\xBD\xFB\xD0\xB4"; /* 看门狗禁写 */
static const char s_msg_off[]    = "\xCE\xB4\xC6\xF4\xD3\xC3";                 /* 未启用 */
static const char s_msg_loaded[] = "\xD2\xD1\xD4\xD8\xC8\xEB";                 /* 已载入 */
static const char s_msg_oldld[]  = "\xBE\xC9\xB0\xE6\xD4\xD8\xC8\xEB";         /* 旧版载入 */
static const char s_msg_empty[]  = "\xCE\xDE\xBC\xC7\xC2\xBC";                 /* 无记录 */
static const char s_msg_novld[]  = "\xCE\xDE\xD3\xD0\xD0\xA7";                 /* 无有效 */
static const char s_msg_pbad[]   = "\xD4\xA4\xC9\xE8\xD4\xBD\xBD\xE7";         /* 预设越界 */

/* 模式名(GB2312)，下标 dart_mode_e */
static const char *const s_mode_name[] = {
    "\xB0\xB2\xC8\xAB",          /* 安全 */
    "\xCA\xD6\xB6\xAF",          /* 手动 */
    "\xB0\xEB\xD7\xD4\xB6\xAF",  /* 半自动 */
    "\xD7\xD4\xB6\xAF",          /* 自动 */
};

/* 运行档位名(GB2312 中文 / 系统页英文) */
#if (DART_RUN_MODE == DART_RUN_MATCH)
static const char s_run_name[] = "\xB1\xC8\xC8\xFC";   /* 比赛 */
#define SCREEN_RUN_EN   "MATCH"
#elif (DART_RUN_MODE == DART_RUN_DEBUG)
static const char s_run_name[] = "\xB5\xF7\xCA\xD4";   /* 调试 */
#define SCREEN_RUN_EN   "DEBUG"
#elif DART_TRAIN_REHEARSAL
static const char s_run_name[] = "\xB2\xCA\xC5\xC5";   /* 彩排 */
#define SCREEN_RUN_EN   "REHEAR"
#else
static const char s_run_name[] = "\xD1\xB5\xC1\xB7";   /* 训练 */
#define SCREEN_RUN_EN   "TRAIN"
#endif

/* 屏页面名，用于拼控件全名 */
static const char *const s_page_name[SCREEN_PAGE_NUM] = {
    "start", "main", "shot", "diag", "rec", "chk", "keybdB", "sys", "cover",
    "help1", "help2", "help3", "help4",
};

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  追加一条指令(自动加 FF FF FF)
 * @retval false 缓冲不足，本条未追加
 */
static bool Screen_Cmd(const char *fmt, ...)
{
    va_list args;
    int n;
    uint16_t room = (uint16_t)(SCREEN_TX_BUF_LEN - s_tx_len);

    if (room <= 3U) {
        return false;
    }
    va_start(args, fmt);
    n = vsnprintf((char *)&s_tx_buf[s_tx_len], room - 3U, fmt, args);
    va_end(args);
    if ((n < 0) || ((uint16_t)n >= (uint16_t)(room - 3U))) {
        return false;
    }
    s_tx_len = (uint16_t)(s_tx_len + (uint16_t)n);
    s_tx_buf[s_tx_len++] = 0xFFU;
    s_tx_buf[s_tx_len++] = 0xFFU;
    s_tx_buf[s_tx_len++] = 0xFFU;
    return true;
}

/**
 * @brief  预约一条提示，显示在 page 页的 t_msg
 */
static void Screen_Set_Msg(uint8_t page, const char *msg)
{
    s_msg_page = page;
    s_msg = msg;
    s_pending |= PUSH_MSG;
}

/**
 * @brief  浮点四舍五入到 int32
 */
static int32_t Screen_Round(float v)
{
    return (int32_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

/**
 * @brief  变力 count -> 0.01mm(四舍五入)
 */
static int32_t Screen_Cnt_To_Cmm(int32_t cnt)
{
    int64_t num = (int64_t)cnt * 100;
    int64_t half = TENSION_CNT_PER_MM / 2;

    return (int32_t)((num >= 0) ? ((num + half) / TENSION_CNT_PER_MM) : ((num - half) / TENSION_CNT_PER_MM));
}

/**
 * @brief  变力 0.01mm -> count；与 cur 换算相同时返回 cur
 * @param  cmm 屏上输入 0.01mm，调用方已限幅
 * @param  cur 当前 count
 */
static int32_t Screen_Cmm_To_Cnt(int32_t cmm, int32_t cur)
{
    int64_t num = (int64_t)cmm * TENSION_CNT_PER_MM;

    if (Screen_Cnt_To_Cmm(cur) == cmm) {
        return cur;
    }
    return (int32_t)((num >= 0) ? ((num + 50) / 100) : ((num - 50) / 100));
}

/**
 * @brief  组：调参页参数回读(当前 RAM 中的表)
 */
static void Screen_Build_Shot(void)
{
    float   yaw_mm[DART_SHOT_MAX];
    float   yaw_all;
    int32_t ten[DART_SHOT_MAX];
    int32_t ten_all;
    uint8_t i;

    Yaw_Get_Shot_Table(yaw_mm, &yaw_all);
    Tension_Get_Shot_Table(ten, &ten_all);
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        (void)Screen_Cmd("shot.x_y%u.val=%ld", (unsigned)(i + 1U), (long)Screen_Round(yaw_mm[i] * 100.0f));
        (void)Screen_Cmd("shot.x_t%u.val=%ld", (unsigned)(i + 1U), (long)Screen_Cnt_To_Cmm(ten[i]));
    }
    (void)Screen_Cmd("shot.x_ya.val=%ld", (long)Screen_Round(yaw_all * 100.0f));
    (void)Screen_Cmd("shot.x_ta.val=%ld", (long)Screen_Cnt_To_Cmm(ten_all));
}

/**
 * @brief  当前提醒位图，下标 screen_note_e
 */
static uint32_t Screen_Note_Mask(void)
{
    uint32_t mask = 0U;

#if DART_JUDGE_ENABLE && !DART_JUDGE_BYPASS
    if (!Judge_Is_Online()) {
        mask |= 1UL << SCREEN_NOTE_JUDGE;
    }
#endif
    if (!Loader_Axis()->zeroed || !Tension_Axis()->zeroed || !Yaw_Axis()->zeroed) {
        mask |= 1UL << SCREEN_NOTE_ZERO;
    }
#if DART_LOADCELL_ENABLE
    {
        loadcell_sample_t s1;
        loadcell_sample_t s2;

        if (!Loadcell_Get(0U, &s1) || !s1.valid || !Loadcell_Get(1U, &s2) || !s2.valid) {
            mask |= 1UL << SCREEN_NOTE_LOADCELL;
        } else if (Dart_Abs_F(s1.force_n - s2.force_n) > LOADCELL_NOTE_DIFF_N) {
            mask |= 1UL << SCREEN_NOTE_LC_DIFF;
        } else {
            /* 两路正常 */
        }
    }
#endif
    if (Dart_Fsm_Get()->energy == ENERGY_UNKNOWN) {
        mask |= 1UL << SCREEN_NOTE_ENERGY;
    }
    return mask;
}

/**
 * @brief  掩码中第 n 个(从 0)为 1 的位号，没有返回 32
 */
static uint8_t Screen_Nth_Bit(uint32_t mask, uint8_t n)
{
    uint8_t i;

    for (i = 0U; i < 32U; i++) {
        if ((mask & (1UL << i)) != 0U) {
            if (n == 0U) {
                break;
            }
            n--;
        }
    }
    return i;
}

/**
 * @brief  轴故障补充原因：堵转/超时/离线
 */
static const char *Screen_Axis_Why(uint8_t code)
{
    const mech_axis_t *axis;

    if (code == (uint8_t)FAULT_LOADER_AXIS) {
        axis = Loader_Axis();
    } else if (code == (uint8_t)FAULT_TENSION_AXIS) {
        axis = Tension_Axis();
    } else if (code == (uint8_t)FAULT_YAW_AXIS) {
        axis = Yaw_Axis();
    } else {
        return "";
    }
    return ((uint32_t)axis->err < SCREEN_AXIS_ERR_NUM) ? s_axis_err[axis->err] : "";
}

/**
 * @brief  列表页：内容变化、刚进页面或满 1 s 才需要重发
 */
static bool Screen_List_Due(uint32_t key, uint32_t now)
{
    if ((key == s_list_key) && ((now - s_list_ms) < SCREEN_LIST_PERIOD_MS)) {
        return false;
    }
    s_list_key = key;
    s_list_ms = now;
    return true;
}

/**
 * @brief  限制列表页码，并写页脚“共 n 条 当前/总页”
 */
static void Screen_List_Foot(const char *page, uint32_t total, uint32_t rows)
{
    uint32_t pages = (total == 0U) ? 1U : ((total + rows - 1U) / rows);

    if (s_list_page >= pages) {
        s_list_page = (uint8_t)(pages - 1U);
    }
    (void)Screen_Cmd("%s.t_sum.txt=\"\xB9\xB2%lu\xCC\xF5  %u/%lu\"", page, (unsigned long)total,
                     (unsigned)(s_list_page + 1U), (unsigned long)pages);
}

/**
 * @brief  组：故障页，故障在前、提醒在后，每条两行
 */
static void Screen_Build_Diag(uint32_t now)
{
    uint32_t fault = Fault_Get_Mask() & ((1UL << FAULT_NUM) - 1UL);
    uint32_t note = Screen_Note_Mask();
    uint8_t  nf = Screen_Count_Bits(fault);
    uint8_t  total = (uint8_t)(nf + Screen_Count_Bits(note));
    uint8_t  row;

    if (!Screen_List_Due((fault << 16) | (note << 8) | s_list_page, now)) {
        return;
    }
    Screen_List_Foot("diag", total, SCREEN_DIAG_ROWS);
    for (row = 0U; row < SCREEN_DIAG_ROWS; row++) {
        uint8_t idx = (uint8_t)(s_list_page * SCREEN_DIAG_ROWS + row);
        uint8_t bit;
        const char *name = "";
        const char *why = "";
        const char *hint = "";
        uint32_t color = COL_GOOD;

        if (idx < nf) {
            bit = Screen_Nth_Bit(fault, idx);
            name = s_fault_name[bit];
            why = Screen_Axis_Why(bit);
            hint = s_fault_hint[bit];
            color = COL_BAD;
        } else if (idx < total) {
            bit = Screen_Nth_Bit(note, (uint8_t)(idx - nf));
            name = s_note_name[bit];
            hint = s_note_hint[bit];
            color = COL_WARN;
        } else if (idx == 0U) {
            name = "\xC3\xBB\xD3\xD0\xB9\xCA\xD5\xCF";   /* 没有故障 */
        } else {
            /* 空行 */
        }
        (void)Screen_Cmd("diag.t_n%u.txt=\"%s %s\"", (unsigned)row, name, why);
        (void)Screen_Cmd("diag.t_n%u.pco=%lu", (unsigned)row, (unsigned long)color);
        (void)Screen_Cmd("diag.t_h%u.txt=\"%s\"", (unsigned)row, hint);
    }
}

/**
 * @brief  事件颜色
 */
static uint32_t Screen_Event_Color(uint8_t code)
{
    switch (code) {
    case LOG_EVT_FAULT_SET:
    case LOG_EVT_SHOT_ABORTED:
    case LOG_EVT_FORCE_FAIL:
        return COL_BAD;
    case LOG_EVT_FIRE_DENIED:
    case LOG_EVT_START_DENIED:
    case LOG_EVT_UNLOAD_DENIED:
    case LOG_EVT_DEGRADE:
    case LOG_EVT_SAFE_RETREAT:
    case LOG_EVT_PARK:
    case LOG_EVT_PRESET:
        return COL_WARN;
    case LOG_EVT_FAULT_CLEAR:
        return COL_GOOD;
    default:
        return COL_TEXT;
    }
}

/**
 * @brief  组：最近记录页，新的在上，时间为上电后 分:秒
 */
static void Screen_Build_Rec(uint32_t now)
{
    uint32_t all = Log_Rec_Total();
    uint32_t total = (all > LOG_REC_MAX) ? LOG_REC_MAX : all;
    uint8_t  row;

    if (!Screen_List_Due((all << 8) | s_list_page, now)) {
        return;
    }
    Screen_List_Foot("rec", total, SCREEN_REC_ROWS);
    for (row = 0U; row < SCREEN_REC_ROWS; row++) {
        log_rec_t rec;
        char      text[64];

        if (Log_Rec_Get((uint32_t)s_list_page * SCREEN_REC_ROWS + row, &rec)) {
            Screen_Event_Text(text, sizeof(text), &rec);
            (void)Screen_Cmd("rec.t_l%u.txt=\"%02lu:%02lu %s\"", (unsigned)row,
                             (unsigned long)(rec.ms / 60000U), (unsigned long)((rec.ms / 1000U) % 60U), text);
            (void)Screen_Cmd("rec.t_l%u.pco=%lu", (unsigned)row, (unsigned long)Screen_Event_Color(rec.code));
        } else {
            (void)Screen_Cmd("rec.t_l%u.txt=\"\"", (unsigned)row);
        }
    }
}

/**
 * @brief  检查页写一格：文字 + 颜色
 */
static void Screen_Chk_Cell(char col, uint8_t row, const char *text, uint32_t color)
{
    (void)Screen_Cmd("chk.%c%u.txt=\"%s\"", col, (unsigned)row, text);
    (void)Screen_Cmd("chk.%c%u.pco=%lu", col, (unsigned)row, (unsigned long)color);
}

/**
 * @brief  组：赛前检查页
 */
static void Screen_Build_Chk(void)
{
    static const char s_on[]  = "\xD4\xDA\xCF\xDF";     /* 在线 */
    static const char s_off[] = "\xC0\xEB\xCF\xDF";     /* 离线 */
    static const char s_z1[]  = "\xD2\xD1\xD5\xD2\xC1\xE3";   /* 已找零 */
    static const char s_z0[]  = "\xCE\xB4\xD5\xD2\xC1\xE3";   /* 未找零 */
    static const char s_lk1[] = "\xCB\xF8\xD6\xB9";     /* 锁止 */
    static const char s_lk0[] = "\xB4\xF2\xBF\xAA";     /* 打开 */
    static const char s_e2[]  = "\xD2\xD1\xB4\xA2\xC4\xDC";   /* 已储能 */
    static const char s_e1[]  = "\xCE\xDE\xB4\xA2\xC4\xDC";   /* 无储能 */
    static const char s_e0[]  = "\xCE\xB4\xC8\xB7\xC8\xCF";   /* 未确认 */
    trigger_state_e trig = Trigger_Get_State();
    energy_state_e energy = Dart_Fsm_Get()->energy;
    bool ok;
    uint8_t i;

    ok = (bool)RC_ONLINE;
    Screen_Chk_Cell('a', 0U, ok ? s_on : s_off, ok ? COL_GOOD : COL_BAD);
    for (i = 0U; i < (uint8_t)DART_MOTOR_NUM; i++) {
        ok = Dart_Motor_Is_Online((dart_motor_id_e)i);
        Screen_Chk_Cell('a', (uint8_t)(i + 1U), ok ? s_on : s_off, ok ? COL_GOOD : COL_BAD);
    }
#if DART_LOADCELL_ENABLE
    ok = (Screen_Note_Mask() & (1UL << SCREEN_NOTE_LOADCELL)) == 0U;
    Screen_Chk_Cell('a', 5U, ok ? s_on : s_off, ok ? COL_GOOD : COL_BAD);
#else
    Screen_Chk_Cell('a', 5U, s_msg_off, COL_MUTED);
#endif
#if DART_JUDGE_ENABLE
    ok = Judge_Is_Online();
    /* 非比赛档裁判离线不影响发射 */
    Screen_Chk_Cell('a', 6U, ok ? s_on : s_off, ok ? COL_GOOD : (DART_JUDGE_BYPASS ? COL_MUTED : COL_BAD));
#else
    Screen_Chk_Cell('a', 6U, s_msg_off, COL_MUTED);
#endif
    for (i = 0U; i < 3U; i++) {
        ok = (i == 0U) ? Loader_Axis()->zeroed : ((i == 1U) ? Tension_Axis()->zeroed : Yaw_Axis()->zeroed);
        Screen_Chk_Cell('b', i, ok ? s_z1 : s_z0, ok ? COL_GOOD : COL_WARN);
    }
    ok = (trig == TRIGGER_LOCKED) || (trig == TRIGGER_LOCKING);
    Screen_Chk_Cell('b', 3U, ok ? s_lk1 : s_lk0, COL_TEXT);
    if (energy == ENERGY_STORED) {
        Screen_Chk_Cell('b', 4U, s_e2, COL_BAD);
    } else if ((energy == ENERGY_RELEASED) && Dart_Fsm_Get()->hook_ok) {
        Screen_Chk_Cell('b', 4U, s_e1, COL_GOOD);
    } else {
        Screen_Chk_Cell('b', 4U, s_e0, COL_WARN);
    }
    (void)Screen_Cmd("chk.x_tr.val=%ld", (long)Screen_Cnt_To_Cmm(Tension_Axis()->pos));
    (void)Screen_Cmd("chk.x_yr.val=%ld", (long)Screen_Round(Yaw_Get_Mm() * 100.0f));
}

/**
 * @brief  总览页：本时段显示怎么办(true)还是原因(false)
 */
static bool Screen_Show_Hint(uint32_t now)
{
    return ((now / SCREEN_HINT_ALT_MS) & 1U) != 0U;
}

/**
 * @brief  总览页故障条：故障 > 提醒 > 正常，名称与怎么办轮流显示
 */
static void Screen_Build_Banner(uint32_t now)
{
    uint32_t fault = Fault_Get_Mask() & ((1UL << FAULT_NUM) - 1UL);
    uint32_t note = Screen_Note_Mask();
    uint8_t  total = (uint8_t)(Screen_Count_Bits(fault) + Screen_Count_Bits(note));
    const char *name = "\xD5\xFD\xB3\xA3";   /* 正常 */
    const char *hint = "";
    uint32_t color = COL_GOOD;
    uint8_t  bit;

    if (fault != 0U) {
        bit = Screen_Nth_Bit(fault, 0U);
        name = s_fault_name[bit];
        hint = s_fault_hint[bit];
        color = COL_BAD;
    } else if (note != 0U) {
        bit = Screen_Nth_Bit(note, 0U);
        name = s_note_name[bit];
        hint = s_note_hint[bit];
        color = COL_WARN;
    } else {
        /* 正常 */
    }
    if ((hint[0] != '\0') && Screen_Show_Hint(now)) {
        (void)Screen_Cmd("main.t_fault.txt=\"%s\"", hint);
    } else if (total > 1U) {
        (void)Screen_Cmd("main.t_fault.txt=\"%s \xB5\xC8%u\xCF\xEE\"", name, (unsigned)total);
    } else {
        (void)Screen_Cmd("main.t_fault.txt=\"%s\"", name);
    }
    (void)Screen_Cmd("main.t_fault.pco=%lu", (unsigned long)color);
}

/**
 * @brief  总览页“被拒”行：30 s 内最近一次被拒或中止，原因与怎么办轮流显示
 */
static void Screen_Build_Deny(uint32_t now)
{
    log_rec_t rec;
    uint32_t  i;
    uint32_t  color = COL_MUTED;
    char      text[64] = "--";
    const char *hint = "";

    for (i = 0U; Log_Rec_Get(i, &rec); i++) {
        if ((now > rec.ms) && ((now - rec.ms) >= SCREEN_DENY_SHOW_MS)) {
            break;
        }
        if ((rec.code == (uint8_t)LOG_EVT_FIRE_DENIED) || (rec.code == (uint8_t)LOG_EVT_START_DENIED) ||
            (rec.code == (uint8_t)LOG_EVT_UNLOAD_DENIED) || (rec.code == (uint8_t)LOG_EVT_SHOT_ABORTED)) {
            Screen_Event_Text(text, sizeof(text), &rec);
            hint = Screen_Event_Hint(&rec);
            color = COL_WARN;
            break;
        }
    }
    (void)Screen_Cmd("main.t_deny.txt=\"%s\"",
                     ((hint[0] != '\0') && Screen_Show_Hint(now)) ? hint : text);
    (void)Screen_Cmd("main.t_deny.pco=%lu", (unsigned long)color);
}

/**
 * @brief  组：总览页状态
 */
static void Screen_Build_Main(uint32_t now)
{
    const dart_fsm_t *fsm = Dart_Fsm_Get();
    float   yaw_mm[DART_SHOT_MAX];
    float   yaw_all;
    int32_t ten[DART_SHOT_MAX];
    int32_t ten_all;
    const char *mode = ((uint32_t)fsm->mode < (sizeof(s_mode_name) / sizeof(s_mode_name[0]))) ?
                       s_mode_name[fsm->mode] : "?";
    const char *step = ((uint32_t)fsm->step < (uint32_t)SHOT_STEP_NUM) ? s_step_name[fsm->step] : "?";
    int32_t f1 = 0;
    int32_t f2 = 0;
#if DART_LOADCELL_ENABLE
    loadcell_sample_t s1;
    loadcell_sample_t s2;
    bool v1 = Loadcell_Get(0U, &s1) && s1.valid;
    bool v2 = Loadcell_Get(1U, &s2) && s2.valid;

    f1 = v1 ? Screen_Round(s1.force_n * 10.0f) : 0;
    f2 = v2 ? Screen_Round(s2.force_n * 10.0f) : 0;
#endif

    (void)Screen_Cmd("main.t_run.txt=\"%s\"", s_run_name);
    (void)Screen_Cmd("main.t_state.txt=\"%s %s\"", mode, step);
    if ((fsm->shot_no >= 1U) && (fsm->shot_no <= DART_SHOT_MAX)) {
        (void)Screen_Cmd("main.t_shot.txt=\"\xB5\xDA%u\xB7\xA2 / %u\xB7\xA2\"", (unsigned)fsm->shot_no,
                         (unsigned)fsm->shots_released);
        Yaw_Get_Shot_Table(yaw_mm, &yaw_all);
        Tension_Get_Shot_Table(ten, &ten_all);
        (void)Screen_Cmd("main.x_ty.val=%ld", (long)Screen_Round((yaw_mm[fsm->shot_no - 1U] + yaw_all) * 100.0f));
        (void)Screen_Cmd("main.x_tt.val=%ld", (long)Screen_Cnt_To_Cmm(ten[fsm->shot_no - 1U] + ten_all));
    } else {
        (void)Screen_Cmd("main.t_shot.txt=\"\xB4\xF2\xCD\xEA / %u\xB7\xA2\"", (unsigned)fsm->shots_released);
    }
    Screen_Build_Banner(now);
    Screen_Build_Deny(now);
    (void)Screen_Cmd("main.x_f1.val=%ld", (long)f1);
    (void)Screen_Cmd("main.x_f2.val=%ld", (long)f2);
}

/**
 * @brief  保存结果 -> 提示文字
 */
static const char *Screen_Save_Text(uint8_t res)
{
    switch (res) {
    case DART_PARAM_RES_NONE:     return "--";
    case DART_PARAM_RES_OK:       return s_msg_saved;
    case DART_PARAM_RES_DENIED:   return s_msg_safe;
    case DART_PARAM_RES_WDG_ON:   return s_msg_wdg;
    case DART_PARAM_RES_DISABLED: return s_msg_off;
    default:                      return s_msg_sfail;
    }
}

/**
 * @brief  上电载入结果 -> 提示文字(预设表越界优先显示)
 */
static const char *Screen_Load_Text(void)
{
    if (g_dart_param.preset_load == 2U) {
        return s_msg_pbad;
    }
    switch (g_dart_param.load_result) {
    case DART_PARAM_RES_OK:       return s_msg_loaded;
    case DART_PARAM_RES_OLD_OK:   return s_msg_oldld;
    case DART_PARAM_RES_EMPTY:    return s_msg_empty;
    case DART_PARAM_RES_NO_VALID: return s_msg_novld;
    case DART_PARAM_RES_DISABLED: return s_msg_off;
    default:                      return "--";
    }
}

/**
 * @brief  组：系统页(版本、载入、保存)
 */
static void Screen_Build_Sys(void)
{
    (void)Screen_Cmd("sys.t_fw.txt=\"V%lu.%lu.%lu " SCREEN_RUN_EN "\"",
                     (unsigned long)((DART_FW_VERSION >> 16) & 0xFFU),
                     (unsigned long)((DART_FW_VERSION >> 8) & 0xFFU),
                     (unsigned long)(DART_FW_VERSION & 0xFFU));
    (void)Screen_Cmd("sys.n_pv.val=%u", (unsigned)DART_PARAM_VERSION);
    (void)Screen_Cmd("sys.t_load.txt=\"%s\"", Screen_Load_Text());
    (void)Screen_Cmd("sys.t_save.txt=\"%s\"", Screen_Save_Text(g_dart_param.last_result));
    (void)Screen_Cmd("sys.n_sc.val=%lu", (unsigned long)g_dart_param.save_cnt);
}

/**
 * @brief  转交 Flash 保存，结果提示到 page
 * @retval false 编译开关关闭
 */
static bool Screen_Request_Save(uint8_t page)
{
#if DART_PARAM_STORE_ENABLE
    Dart_Param_Request_Save();
    s_save_wait = true;
    s_save_seen = g_dart_param.done_cnt;
    s_save_page = page;
    return true;
#else
    (void)page;
    return false;
#endif
}

/**
 * @brief  记位被拒：记结果并提示
 */
static void Screen_Teach_Reject(screen_res_e res, const char *msg)
{
    g_screen_stat.last_result = (uint8_t)res;
    g_screen_stat.apply_reject++;
    Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, msg);
}

/**
 * @brief  记位成功：请求保存并回读新基准
 * @note   保存只在安全档执行，非安全档时 RAM 已生效、保存回“需安全档”。
 */
static void Screen_Teach_Done(void)
{
    g_screen_stat.last_result = (uint8_t)SCREEN_RES_OK;
    g_screen_stat.apply_ok++;
    Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, Screen_Request_Save((uint8_t)SCREEN_PAGE_SHOT) ?
                   s_msg_saving : s_msg_ok);
    s_pending |= PUSH_SHOT;
}

/**
 * @brief  动作 11~15：把变力当前位置记为第 1~4 发(15=四发)基准，并请求保存
 * @note   单发流程空闲、变力已找零、电机在线且静止(或安全档失能)才受理。
 */
static void Screen_Handle_Teach(uint8_t shot_no)
{
    tension_teach_e res;

    if (Dart_Fsm_Get()->step != SHOT_IDLE) {
        Screen_Teach_Reject(SCREEN_RES_BUSY, s_msg_busy);
        return;
    }
    taskENTER_CRITICAL();
    res = Tension_Teach_Shot(shot_no);
    taskEXIT_CRITICAL();
    switch (res) {
        case TENSION_TEACH_OK:
            Screen_Teach_Done();
            break;
        case TENSION_TEACH_OFFLINE:
            Screen_Teach_Reject(SCREEN_RES_OFFLINE, s_msg_offl);
            break;
        case TENSION_TEACH_NOT_ZEROED:
            Screen_Teach_Reject(SCREEN_RES_NOT_ZEROED, s_msg_nozero);
            break;
        case TENSION_TEACH_MOVING:
            Screen_Teach_Reject(SCREEN_RES_MOVING, s_msg_move);
            break;
        case TENSION_TEACH_RANGE:
        default:
            Screen_Teach_Reject(SCREEN_RES_RANGE, s_msg_range);
            break;
    }
}

/**
 * @brief  动作 31~35：把 Yaw 当前位置记为第 1~4 发(35=四发)基准，并请求保存
 * @note   受理条件同变力记位。
 */
static void Screen_Handle_Yaw_Teach(uint8_t shot_no)
{
    yaw_teach_e res;

    if (Dart_Fsm_Get()->step != SHOT_IDLE) {
        Screen_Teach_Reject(SCREEN_RES_BUSY, s_msg_busy);
        return;
    }
    taskENTER_CRITICAL();
    res = Yaw_Teach_Shot(shot_no);
    taskEXIT_CRITICAL();
    switch (res) {
        case YAW_TEACH_OK:
            Screen_Teach_Done();
            break;
        case YAW_TEACH_OFFLINE:
            Screen_Teach_Reject(SCREEN_RES_OFFLINE, s_msg_yoffl);
            break;
        case YAW_TEACH_NOT_ZEROED:
            Screen_Teach_Reject(SCREEN_RES_NOT_ZEROED, s_msg_ynozero);
            break;
        case YAW_TEACH_MOVING:
            Screen_Teach_Reject(SCREEN_RES_MOVING, s_msg_ymove);
            break;
        case YAW_TEACH_RANGE:
        default:
            Screen_Teach_Reject(SCREEN_RES_RANGE, s_msg_range);
            break;
    }
}

/**
 * @brief  处理 0x20 动作：1 保存 Flash；11~15 记变力、31~35 记 Yaw 当前位置；21/22 列表翻页
 */
static void Screen_Handle_Action(const screen_frame_t *fr)
{
    int32_t act;

    if (fr->len != 4U) {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_LEN;
        Screen_Set_Msg(s_page, s_msg_len);
        return;
    }
    act = Screen_Get_I32(fr->payload);
    if ((act >= SCREEN_ACT_TEACH_BASE + 1) && (act <= SCREEN_ACT_TEACH_BASE + (int32_t)DART_SHOT_MAX)) {
        Screen_Handle_Teach((uint8_t)(act - SCREEN_ACT_TEACH_BASE));
        return;
    }
    if (act == SCREEN_ACT_TEACH_ALL) {
        Screen_Handle_Teach(0U);
        return;
    }
    if ((act >= SCREEN_ACT_YAW_TEACH_BASE + 1) &&
        (act <= SCREEN_ACT_YAW_TEACH_BASE + (int32_t)DART_SHOT_MAX)) {
        Screen_Handle_Yaw_Teach((uint8_t)(act - SCREEN_ACT_YAW_TEACH_BASE));
        return;
    }
    if (act == SCREEN_ACT_YAW_TEACH_ALL) {
        Screen_Handle_Yaw_Teach(0U);
        return;
    }
    if ((act == SCREEN_ACT_PAGE_PREV) || (act == SCREEN_ACT_PAGE_NEXT)) {
        /* 上限在组帧时按条数截断 */
        if (act == SCREEN_ACT_PAGE_NEXT) {
            s_list_page++;
        } else if (s_list_page > 0U) {
            s_list_page--;
        } else {
            /* 已是第一页 */
        }
        s_list_ms = HAL_GetTick() - SCREEN_LIST_PERIOD_MS;
        s_pending |= PUSH_STATUS;
        return;
    }
    if (act != 1) {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_UNSUPPORTED;
        Screen_Set_Msg(s_page, s_msg_unsup);
        return;
    }
    if (Screen_Request_Save((uint8_t)SCREEN_PAGE_SYS)) {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_OK;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SYS, s_msg_saving);
    } else {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_UNSUPPORTED;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SYS, s_msg_off);
    }
}

/**
 * @brief  转交的保存已处理时提示结果
 */
static void Screen_Check_Save(void)
{
    if (!s_save_wait || (g_dart_param.done_cnt == s_save_seen)) {
        return;
    }
    s_save_wait = false;
    Screen_Set_Msg(s_save_page, Screen_Save_Text(g_dart_param.last_result));
    s_pending |= PUSH_STATUS;
}

/**
 * @brief  组：周期状态(按当前页面)
 */
static void Screen_Build_Status(uint32_t now)
{
    (void)Screen_Cmd("lk=%d", SCREEN_LINK_VAL);
    if (s_page == (uint8_t)SCREEN_PAGE_SHOT) {
        (void)Screen_Cmd("shot.x_yr.val=%ld", (long)Screen_Round(Yaw_Get_Mm() * 100.0f));
        (void)Screen_Cmd("shot.x_tr.val=%ld", (long)Screen_Cnt_To_Cmm(Tension_Axis()->pos));
    } else if (s_page == (uint8_t)SCREEN_PAGE_MAIN) {
        Screen_Build_Main(now);
    } else if (s_page == (uint8_t)SCREEN_PAGE_DIAG) {
        Screen_Build_Diag(now);
    } else if (s_page == (uint8_t)SCREEN_PAGE_REC) {
        Screen_Build_Rec(now);
    } else if (s_page == (uint8_t)SCREEN_PAGE_CHK) {
        Screen_Build_Chk();
    } else if (s_page == (uint8_t)SCREEN_PAGE_SYS) {
        Screen_Build_Sys();
    } else if (s_page == (uint8_t)SCREEN_PAGE_COVER) {
        /* 屏端按 v_tot 拆位显示，见 build_hmi.py */
        (void)Screen_Cmd("cover.v_tot.val=%lu", (unsigned long)g_shot_total.total);
    }
}

/**
 * @brief  处理 0x10：变力/Yaw 调参
 */
static void Screen_Handle_Shot(const screen_frame_t *fr)
{
    screen_shot_t sh;
    float   yaw_mm[DART_SHOT_MAX];
    float   yaw_all;
    int32_t ten[DART_SHOT_MAX];
    int32_t ten_cur[DART_SHOT_MAX];
    int32_t ten_all_cur;
    int32_t ten_all;
    uint8_t i;
    bool    ok;

    if (!Screen_Decode_Shot(fr, &sh)) {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_LEN;
        g_screen_stat.apply_reject++;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_len);
        return;
    }
    if (Dart_Fsm_Get()->step != SHOT_IDLE) {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_BUSY;
        g_screen_stat.apply_reject++;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_busy);
        return;
    }
    /* 先挡住离谱值，避免 deg->count 换算溢出 int32 */
    ok = (sh.yaw_all_cmm >= -SCREEN_YAW_CMM_ABS_MAX) && (sh.yaw_all_cmm <= SCREEN_YAW_CMM_ABS_MAX) &&
         (sh.ten_all_cmm >= -SCREEN_TEN_CMM_ABS_MAX) && (sh.ten_all_cmm <= SCREEN_TEN_CMM_ABS_MAX);
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        ok = ok && (sh.yaw_cmm[i] >= -SCREEN_YAW_CMM_ABS_MAX) && (sh.yaw_cmm[i] <= SCREEN_YAW_CMM_ABS_MAX) &&
             (sh.ten_cmm[i] >= -SCREEN_TEN_CMM_ABS_MAX) && (sh.ten_cmm[i] <= SCREEN_TEN_CMM_ABS_MAX);
    }
    if (!ok) {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_RANGE;
        g_screen_stat.apply_reject++;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_range);
        return;
    }
    Tension_Get_Shot_Table(ten_cur, &ten_all_cur);
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        yaw_mm[i] = (float)sh.yaw_cmm[i] / 100.0f;
        ten[i] = Screen_Cmm_To_Cnt(sh.ten_cmm[i], ten_cur[i]);
    }
    yaw_all = (float)sh.yaw_all_cmm / 100.0f;
    ten_all = Screen_Cmm_To_Cnt(sh.ten_all_cmm, ten_all_cur);

    /* 两张表都检查通过才一起写，避免只改一半 */
    ok = Yaw_Check_Shot_Table(yaw_mm, yaw_all) && Tension_Check_Shot_Table(ten, ten_all);
    if (ok) {
        taskENTER_CRITICAL();
        (void)Yaw_Set_Shot_Table(yaw_mm, yaw_all);
        (void)Tension_Set_Shot_Table(ten, ten_all);
        taskEXIT_CRITICAL();
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_OK;
        g_screen_stat.apply_ok++;
        /* 安全档且无输出时顺带写 Flash */
        if ((Dart_Fsm_Get()->mode == DART_MODE_SAFE) && !Dart_Fsm_Get()->output_enabled &&
            !Dart_Fsm_Get()->retreat_active && Screen_Request_Save((uint8_t)SCREEN_PAGE_SHOT)) {
            Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_saving);
        } else {
            Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_nosave);
        }
        s_pending |= PUSH_SHOT;     /* 回读实际生效值 */
    } else {
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_RANGE;
        g_screen_stat.apply_reject++;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_range);
    }
}

/**
 * @brief  处理一帧
 */
static void Screen_Handle_Frame(const screen_frame_t *fr, uint32_t now)
{
    g_screen_stat.last_cmd = fr->cmd;
    g_screen_stat.last_rx_ms = now;

    switch (fr->cmd) {
    case SCREEN_CMD_PAGE:
    case SCREEN_CMD_HB:
        if ((fr->len == 1U) && (fr->payload[0] < (uint8_t)SCREEN_PAGE_NUM)) {
            s_page = fr->payload[0];
            g_screen_stat.page = s_page;
            if (fr->cmd == SCREEN_CMD_PAGE) {
                /* 进入页面或按“读取”：立即推送一次 */
                if (s_page == (uint8_t)SCREEN_PAGE_SHOT) {
                    s_pending |= PUSH_SHOT;
                    Screen_Set_Msg(s_page, s_msg_read);
                }
                s_list_page = 0U;
                s_list_ms = now - SCREEN_LIST_PERIOD_MS;
                s_pending |= PUSH_STATUS;
            }
        }
        break;
    case SCREEN_CMD_SHOT:
        Screen_Handle_Shot(fr);
        break;
    case SCREEN_CMD_ACTION:
        Screen_Handle_Action(fr);
        break;
    default:
        break;
    }
}

/**
 * @brief  取出环形缓冲中的字节并解析
 */
static void Screen_Drain_Rx(uint32_t now)
{
    screen_frame_t fr;
    uint16_t head = s_ring_head;

    while (s_ring_tail != head) {
        uint8_t b = s_ring[s_ring_tail];

        s_ring_tail = (uint16_t)((s_ring_tail + 1U) & (SCREEN_RING_SIZE - 1U));
        if (Screen_Parser_Feed(&s_parser, b, &fr)) {
            g_screen_stat.frames = s_parser.ok;
            Screen_Handle_Frame(&fr, now);
        }
    }
    g_screen_stat.crc_err = s_parser.crc_err;
    g_screen_stat.len_err = s_parser.len_err;
}

/**
 * @brief  发送空闲时组一组并发起 DMA；优先级 提示 > 回读 > 状态
 */
static void Screen_Tx(uint32_t now)
{
    if ((now - s_last_status_ms) >= SCREEN_STATUS_PERIOD_MS) {
        s_last_status_ms = now;
        s_pending |= PUSH_STATUS;
    }
    if ((s_pending == 0U) || (huart10.gState != HAL_UART_STATE_READY)) {
        return;
    }
    s_tx_len = 0U;
    if ((s_pending & PUSH_MSG) != 0U) {
        s_pending &= ~PUSH_MSG;
        if ((s_msg != NULL) && (s_msg_page < (uint8_t)SCREEN_PAGE_NUM)) {
            (void)Screen_Cmd("%s.t_msg.txt=\"%s\"", s_page_name[s_msg_page], s_msg);
        }
    }
    if ((s_pending & PUSH_SHOT) != 0U) {
        s_pending &= ~PUSH_SHOT;
        Screen_Build_Shot();
    } else if ((s_pending & PUSH_STATUS) != 0U) {
        s_pending &= ~PUSH_STATUS;
        Screen_Build_Status(now);
    }
    if (s_tx_len == 0U) {
        return;
    }
    if (HAL_UART_Transmit_DMA(&huart10, s_tx_buf, s_tx_len) == HAL_OK) {
        g_screen_stat.tx_frames++;
    } else {
        g_screen_stat.tx_err++;
    }
}
#endif /* DART_SCREEN_ENABLE */

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  串口屏初始化
 */
void Screen_Init(void)
{
    memset((void *)&g_screen_stat, 0, sizeof(g_screen_stat));
#if DART_SCREEN_ENABLE
    s_ring_head = 0U;
    s_ring_tail = 0U;
    memset(&s_parser, 0, sizeof(s_parser));
    s_tx_len = 0U;
    s_pending = PUSH_STATUS;
    s_last_status_ms = 0U;
    s_page = (uint8_t)SCREEN_PAGE_MAIN;
    s_msg_page = (uint8_t)SCREEN_PAGE_MAIN;
    s_msg = NULL;
    s_save_wait = false;
    s_save_seen = 0U;
    s_save_page = (uint8_t)SCREEN_PAGE_SYS;
    s_list_page = 0U;
    s_list_key = 0U;
    s_list_ms = 0U;
    g_screen_stat.page = s_page;
#endif
}

/**
 * @brief  串口接收入口(中断上下文)：只放入环形缓冲
 * @param  buf 接收缓冲
 * @param  len 本次实际收到字节数
 */
void Screen_Rx(const uint8_t *buf, uint16_t len)
{
#if DART_SCREEN_ENABLE
    uint16_t i;
    uint16_t next;

    for (i = 0U; i < len; i++) {
        next = (uint16_t)((s_ring_head + 1U) & (SCREEN_RING_SIZE - 1U));
        if (next == s_ring_tail) {
            g_screen_stat.rx_overflow += (uint32_t)(len - i);
            break;
        }
        s_ring[s_ring_head] = buf[i];
        s_ring_head = next;
    }
    g_screen_stat.rx_bytes += len;
#else
    (void)buf;
    (void)len;
#endif
}

/**
 * @brief  周期处理：解析请求、推送显示
 * @param  now 当前时刻 ms
 */
void Screen_Poll(uint32_t now)
{
#if DART_SCREEN_ENABLE
    Screen_Drain_Rx(now);
    Screen_Check_Save();
    Screen_Tx(now);
#else
    (void)now;
#endif
}
