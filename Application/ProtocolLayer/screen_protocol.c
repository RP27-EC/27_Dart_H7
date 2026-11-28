/**
 ******************************************************************************
 * @file    screen_protocol.c
 * @author  RobotPilots 镖架电控
 * @brief   串口屏接口实现
 * @version V1.1
 * @date    2026-11-18
 ******************************************************************************
 * @attention
 *  1. Screen_Rx 在 USART10 空闲中断中被调用，只把字节放进环形缓冲。
 *  2. Screen_Poll 在 CommunityTask(10ms)中调用：解析请求、执行调参、
 *     每次最多发起一组 DMA 发送(不阻塞)。上一组未发完时本周期不发。
 *  3. 发送内容为 TJC 文本指令，GB2312 编码，每条以 FF FF FF 结尾；
 *     写入的都是屏上全局控件，屏不在该页时也能写入。
 *  4. 中文字符串以 GB2312 字节转义写出(源文件为 UTF-8)，注释给出原文。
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
#include "dart_fsm.h"
#include "fault.h"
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
#define SCREEN_TX_BUF_LEN         (384U)   /* 单组发送上限 B */
#define SCREEN_STATUS_PERIOD_MS   (200U)   /* 状态推送周期 ms */
#define SCREEN_LINK_VAL           (3)      /* 每次推送写入的 lk */
#define SCREEN_YAW_CDEG_ABS_MAX   (36000)  /* Yaw 输入上限 0.01deg */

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

/* 提示信息(GB2312) */
static const char s_msg_ok[]     = "\xD2\xD1\xD3\xA6\xD3\xC3";                 /* 已应用 */
static const char s_msg_range[]  = "\xD4\xBD\xBD\xE7\xCE\xB4\xD3\xA6\xD3\xC3"; /* 越界未应用 */
static const char s_msg_busy[]   = "\xC1\xF7\xB3\xCC\xD6\xD0\xBE\xDC\xBE\xF8"; /* 流程中拒绝 */
static const char s_msg_unsup[]  = "\xD4\xDD\xB2\xBB\xD6\xA7\xB3\xD6";         /* 暂不支持 */
static const char s_msg_read[]   = "\xD2\xD1\xBB\xD8\xB6\xC1";                 /* 已回读 */
static const char s_msg_len[]    = "\xD6\xA1\xB3\xA4\xB6\xC8\xB4\xED\xCE\xF3"; /* 帧长度错误 */

/* 模式名(GB2312)，下标 dart_mode_e */
static const char *const s_mode_name[] = {
    "\xB0\xB2\xC8\xAB",          /* 安全 */
    "\xCA\xD6\xB6\xAF",          /* 手动 */
    "\xB0\xEB\xD7\xD4\xB6\xAF",  /* 半自动 */
    "\xD7\xD4\xB6\xAF",          /* 自动 */
};

/* 单发步骤名(GB2312)，下标 shot_step_e */
static const char *const s_step_name[SHOT_STEP_NUM] = {
    "\xBF\xD5\xCF\xD0",                  /* 空闲 */
    "\xC9\xCF\xCC\xC5\xD7\xBC\xB1\xB8",  /* 上膛准备 */
    "\xBC\xF4\xB2\xE6\xCB\xCD\xEF\xDA",  /* 剪叉送镖 */
    "\xD4\xBD\xB9\xFD\xEF\xDA",          /* 越过镖 */
    "\xBB\xD8\xB9\xB4\xB9\xD2\xEF\xDA",  /* 回勾挂镖 */
    "\xBC\xF4\xB2\xE6\xC9\xFD\xC6\xF0",  /* 剪叉升起 */
    "\xBF\xEC\xCB\xD9\xC9\xCF\xCC\xC5",  /* 快速上膛 */
    "\xC2\xFD\xCB\xD9\xCF\xC2\xC0\xAD",  /* 慢速下拉 */
    "\xCB\xF8\xD6\xB9",                  /* 锁止 */
    "\xC9\xCF\xCC\xC5\xBB\xD8\xCE\xBB",  /* 上膛回位 */
    "\xC3\xE9\xD7\xBC\xB5\xF7\xC1\xA6",  /* 瞄准调力 */
    "\xB4\xFD\xB7\xA2",                  /* 待发 */
    "\xD2\xD1\xCA\xCD\xB7\xC5",          /* 已释放 */
    "\xB8\xB4\xCE\xBB",                  /* 复位 */
    "\xD2\xD1\xD6\xD0\xD6\xB9",          /* 已中止 */
};

/* 屏页面名，用于拼控件全名 */
static const char *const s_page_name[SCREEN_PAGE_NUM] = {
    "start", "main", "shot", "mech", "feed", "force", "keybdB", "sys", "cover",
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
 * @brief  组：调参页参数回读(当前 RAM 中的表)
 */
static void Screen_Build_Shot(void)
{
    float   yaw_deg[DART_SHOT_MAX];
    float   yaw_all;
    int32_t ten[DART_SHOT_MAX];
    int32_t ten_all;
    uint8_t i;

    Yaw_Get_Shot_Table(yaw_deg, &yaw_all);
    Tension_Get_Shot_Table(ten, &ten_all);
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        (void)Screen_Cmd("shot.x_y%u.val=%ld", (unsigned)(i + 1U), (long)Screen_Round(yaw_deg[i] * 100.0f));
        (void)Screen_Cmd("shot.n_t%u.val=%ld", (unsigned)(i + 1U), (long)ten[i]);
    }
    (void)Screen_Cmd("shot.x_ya.val=%ld", (long)Screen_Round(yaw_all * 100.0f));
    (void)Screen_Cmd("shot.n_ta.val=%ld", (long)ten_all);
}

/**
 * @brief  组：总览页状态
 */
static void Screen_Build_Main(void)
{
    const dart_fsm_t *fsm = Dart_Fsm_Get();
    uint32_t fault = Fault_Get_Mask();
    const char *mode = ((uint32_t)fsm->mode < (sizeof(s_mode_name) / sizeof(s_mode_name[0]))) ?
                       s_mode_name[fsm->mode] : "?";
    const char *step = ((uint32_t)fsm->step < (uint32_t)SHOT_STEP_NUM) ? s_step_name[fsm->step] : "?";
    bool lc_ok = false;
    int32_t f1 = 0;
    int32_t f2 = 0;
#if DART_LOADCELL_ENABLE
    loadcell_sample_t s1;
    loadcell_sample_t s2;
    bool v1 = Loadcell_Get(0U, &s1) && s1.valid;
    bool v2 = Loadcell_Get(1U, &s2) && s2.valid;

    f1 = v1 ? Screen_Round(s1.force_n * 10.0f) : 0;
    f2 = v2 ? Screen_Round(s2.force_n * 10.0f) : 0;
    lc_ok = v1 && v2;
#endif

    (void)Screen_Cmd("main.t_state.txt=\"%s %s\"", mode, step);
    if (fault == 0U) {
        (void)Screen_Cmd("main.t_fault.txt=\"--\"");
    } else {
        (void)Screen_Cmd("main.t_fault.txt=\"E%08lX\"", (unsigned long)fault);
    }
    (void)Screen_Cmd("main.n_shot.val=%u", (unsigned)fsm->shots_released);
    (void)Screen_Cmd("main.x_f1.val=%ld", (long)f1);
    (void)Screen_Cmd("main.x_f2.val=%ld", (long)f2);
#if DART_JUDGE_ENABLE
    (void)Screen_Cmd("main.t_judge.txt=\"%s\"", Judge_Is_Online() ? "OK" : "OFF");
#else
    (void)Screen_Cmd("main.t_judge.txt=\"--\"");
#endif
    (void)Screen_Cmd("main.t_rc.txt=\"%s\"", RC_ONLINE ? "OK" : "OFF");
    (void)Screen_Cmd("main.t_motor.txt=\"%s\"", Dart_Motor_All_Online() ? "OK" : "OFF");
    (void)Screen_Cmd("main.t_lc.txt=\"%s\"", lc_ok ? "OK" : "--");
}

/**
 * @brief  组：周期状态(按当前页面)
 */
static void Screen_Build_Status(void)
{
    (void)Screen_Cmd("lk=%d", SCREEN_LINK_VAL);
    if (s_page == (uint8_t)SCREEN_PAGE_SHOT) {
        (void)Screen_Cmd("shot.x_yr.val=%ld", (long)Screen_Round(Yaw_Get_Deg() * 100.0f));
        (void)Screen_Cmd("shot.n_tr.val=%ld", (long)Tension_Axis()->pos);
    } else if (s_page == (uint8_t)SCREEN_PAGE_MAIN) {
        Screen_Build_Main();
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
    float   yaw_deg[DART_SHOT_MAX];
    float   yaw_all;
    int32_t ten[DART_SHOT_MAX];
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
    ok = (sh.yaw_all_cdeg >= -SCREEN_YAW_CDEG_ABS_MAX) && (sh.yaw_all_cdeg <= SCREEN_YAW_CDEG_ABS_MAX);
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        ok = ok && (sh.yaw_cdeg[i] >= -SCREEN_YAW_CDEG_ABS_MAX) && (sh.yaw_cdeg[i] <= SCREEN_YAW_CDEG_ABS_MAX);
        yaw_deg[i] = (float)sh.yaw_cdeg[i] / 100.0f;
        ten[i] = sh.ten_cnt[i];
    }
    yaw_all = (float)sh.yaw_all_cdeg / 100.0f;

    /* 两张表都检查通过才一起写，避免只改一半 */
    ok = ok && Yaw_Check_Shot_Table(yaw_deg, yaw_all) && Tension_Check_Shot_Table(ten, sh.ten_all_cnt);
    if (ok) {
        taskENTER_CRITICAL();
        (void)Yaw_Set_Shot_Table(yaw_deg, yaw_all);
        (void)Tension_Set_Shot_Table(ten, sh.ten_all_cnt);
        taskEXIT_CRITICAL();
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_OK;
        g_screen_stat.apply_ok++;
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_SHOT, s_msg_ok);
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
                s_pending |= PUSH_STATUS;
            }
        }
        break;
    case SCREEN_CMD_SHOT:
        Screen_Handle_Shot(fr);
        break;
    case SCREEN_CMD_MECH:
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_MECH, s_msg_unsup);
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_UNSUPPORTED;
        break;
    case SCREEN_CMD_FEED:
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_FEED, s_msg_unsup);
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_UNSUPPORTED;
        break;
    case SCREEN_CMD_FORCE:
        Screen_Set_Msg((uint8_t)SCREEN_PAGE_FORCE, s_msg_unsup);
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_UNSUPPORTED;
        break;
    case SCREEN_CMD_ACTION:
        /* 保存在 sys 页、去皮在 force 页，提示发到当前页 */
        Screen_Set_Msg(s_page, s_msg_unsup);
        g_screen_stat.last_result = (uint8_t)SCREEN_RES_UNSUPPORTED;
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
        Screen_Build_Status();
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
    Screen_Tx(now);
#else
    (void)now;
#endif
}
