/**
 ******************************************************************************
 * @file    vision_protocol.c
 * @author  RobotPilots 镖架电控
 * @brief   小电脑/视觉接口(USB CDC)实现
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  1. Vision_Rx 在 USB 中断上下文中被调用，只拷贝进环形缓冲：
 *     head 只由中断写，tail 只由 CommunityTask 写，不加锁。
 *  2. g_vision 只在 CommunityTask 写；一帧的 err/found/rx_cnt 在临界区内
 *     一起更新，ControlTask(Yaw 精瞄)读到的三项属于同一帧。
 *  3. DART_VISION_ENABLE=0 时不解析、不回传。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "vision_protocol.h"
#include "tf_log.h"
#include <string.h>
#if DART_VISION_ENABLE
#include "cmsis_os.h"
#include "usbd_cdc_if.h"
#include "dart_fsm.h"
#include "judge_protocol.h"
#include "yaw.h"
#endif

/* Exported variables --------------------------------------------------------*/
volatile vision_stat_t g_vision;            /* 视觉接入状态 */

/* Private variables ---------------------------------------------------------*/
#if DART_VISION_ENABLE
static uint8_t s_ring[VISION_RING_LEN];     /* 接收环形缓冲 */
static volatile uint16_t s_head;            /* 写位置(中断) */
static volatile uint16_t s_tail;            /* 读位置(任务) */
static volatile uint32_t s_overflow;        /* 溢出字节(中断) */
static vision_parser_t s_parser;            /* 流式解析器 */
static uint32_t s_now;                      /* 解析回调用的时刻 */
static uint32_t s_tx_tick;                  /* 上次回传 ms */
static uint8_t  s_tx_seq;                   /* 回传帧序号 */
static uint8_t  s_tx_buf[VISION_TX_LEN];    /* 回传缓冲(USB 发送期间保持) */
#endif

/* Private functions ---------------------------------------------------------*/
#if DART_VISION_ENABLE
/**
 * @brief  解析出一帧：同一帧的三项在临界区内一起更新
 */
static void Vision_On_Frame(void *ctx, const vision_rx_t *rx)
{
    (void)ctx;
    taskENTER_CRITICAL();
    g_vision.yaw_err_deg = rx->yaw_err_deg;
    g_vision.found = rx->found;
    g_vision.rx_ms = s_now;
    g_vision.rx_cnt++;
    taskEXIT_CRITICAL();
}

/**
 * @brief  周期回传镖架状态
 */
static void Vision_Tx_Status(uint32_t now)
{
    vision_tx_t tx;
    const dart_fsm_t *fsm = Dart_Fsm_Get();

    if (!Dart_Time_Elapsed(now, s_tx_tick, VISION_TX_PERIOD_MS)) {
        return;
    }
    s_tx_tick = now;
    tx.mode = (uint8_t)fsm->mode;
    tx.step = (uint8_t)fsm->step;
    tx.shot_no = fsm->shot_no;
    tx.gate = (uint8_t)Judge_Get_Gate_State();
    tx.target = (uint8_t)Judge_Get_Target();
    tx.aim = (uint8_t)Yaw_Aim_Get();
    tx.yaw_deg = Yaw_Get_Deg();
    Vision_Encode_Tx(&tx, s_tx_seq, s_tx_buf);
    if (CDC_Transmit_HS(s_tx_buf, (uint16_t)VISION_TX_LEN) == USBD_OK) {
        s_tx_seq++;
        g_vision.tx_ok++;
    } else {
        g_vision.tx_busy++;
    }
}
#endif

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  视觉模块初始化(调度器启动前)
 */
void Vision_Init(void)
{
    memset((void *)&g_vision, 0, sizeof(g_vision));
#if DART_VISION_ENABLE
    Vision_Parser_Init(&s_parser);
    s_head = 0U;
    s_tail = 0U;
    s_overflow = 0U;
    s_tx_tick = 0U;
    s_tx_seq = 0U;
#endif
}

/**
 * @brief  USB CDC 接收入口(中断上下文)：只拷贝
 * @param  buf 数据
 * @param  len 长度 byte
 */
void Vision_Rx(const uint8_t *buf, uint32_t len)
{
#if DART_VISION_ENABLE
    uint32_t i;
    uint16_t head = s_head;
    uint16_t next;

    for (i = 0U; i < len; i++) {
        next = (uint16_t)((head + 1U) & (VISION_RING_LEN - 1U));
        if (next == s_tail) {
            s_overflow += (len - i);
            break;
        }
        s_ring[head] = buf[i];
        head = next;
    }
    s_head = head;
#else
    (void)buf;
    (void)len;
#endif
}

/**
 * @brief  周期处理：解析、在线判断、状态回传(CommunityTask 10ms)
 * @param  now 当前时刻 ms
 */
void Vision_Poll(uint32_t now)
{
#if DART_VISION_ENABLE
    static bool s_was_online = false;   /* 上次在线状态 */
    uint16_t head = s_head;
    uint16_t tail = s_tail;
    uint16_t n;

    s_now = now;
    while (tail != head) {
        n = (head > tail) ? (uint16_t)(head - tail) : (uint16_t)(VISION_RING_LEN - tail);
        Vision_Parser_Feed(&s_parser, &s_ring[tail], n, Vision_On_Frame, NULL);
        tail = (uint16_t)((tail + n) & (VISION_RING_LEN - 1U));
    }
    s_tail = tail;

    g_vision.online = ((g_vision.rx_cnt != 0U) &&
                       !Dart_Time_Elapsed(now, g_vision.rx_ms, VISION_OFFLINE_MS)) ? 1U : 0U;
    g_vision.crc8_err = s_parser.crc8_err;
    g_vision.crc16_err = s_parser.crc16_err;
    g_vision.ring_overflow = s_overflow;
    if ((g_vision.online != 0U) != s_was_online) {
        s_was_online = (g_vision.online != 0U);
        (void)Log_Printf(s_was_online ? LOG_LVL_INFO : LOG_LVL_WARN, "\xE5\xB0\x8F\xE7\x94\xB5\xE8\x84\x91%s",  /* 小电脑%s */
                         s_was_online ? "\xE4\xB8\x8A\xE7\xBA\xBF" : "\xE7\xA6\xBB\xE7\xBA\xBF");  /* 上线 | 离线 */
    }
    Vision_Tx_Status(now);
#else
    (void)now;
#endif
}

/**
 * @brief  视觉是否在线
 * @retval DART_VISION_ENABLE=0 时恒 false
 */
bool Vision_Is_Online(void)
{
    return g_vision.online != 0U;
}

/**
 * @brief  读取最近一帧 Yaw 偏差
 * @param  err_deg 输出偏差 deg
 * @param  rx_cnt  输出有效帧计数，与上次不同表示新帧
 * @retval true 在线且最近一帧找到目标
 * @note   ControlTask 调用；读写两端都在临界区内，三项属于同一帧
 */
bool Vision_Get_Yaw_Error(float *err_deg, uint32_t *rx_cnt)
{
    bool ok;

#if DART_VISION_ENABLE
    taskENTER_CRITICAL();
#endif
    ok = (g_vision.online != 0U) && (g_vision.found != 0U);
    *err_deg = g_vision.yaw_err_deg;
    *rx_cnt = g_vision.rx_cnt;
#if DART_VISION_ENABLE
    taskEXIT_CRITICAL();
#endif
    return ok;
}
