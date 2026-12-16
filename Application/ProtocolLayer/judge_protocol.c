/**
 ******************************************************************************
 * @file    judge_protocol.c
 * @author  RobotPilots 镖架电控
 * @brief   裁判系统接入实现
 * @version V1.1
 * @date    2026-11-17
 ******************************************************************************
 * @attention
 *  环形缓冲为单生产者(USART1 接收回调)单消费者(CommunityTask)，不加锁：
 *  head 只由中断写，tail 只由任务写。中断内不调用 FreeRTOS API。
 *  g_judge 只在 CommunityTask 写；ControlTask 读单个字段，不读整体结构。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "judge_protocol.h"
#include "tf_log.h"
#include <string.h>

/* Exported variables --------------------------------------------------------*/
judge_stat_t g_judge;                       /* 裁判接入状态 */

/* Private variables ---------------------------------------------------------*/
static uint8_t s_ring[JUDGE_RING_LEN];      /* 接收环形缓冲 */
static volatile uint16_t s_head;            /* 写位置(中断) */
static volatile uint16_t s_tail;            /* 读位置(任务) */
static volatile uint32_t s_overflow;        /* 溢出字节(中断) */
static judge_parser_t s_parser;             /* 流式解析器 */
static volatile bool s_permit_raw;          /* 最近许可结果 */
static uint32_t s_now;                      /* 解析回调用的时刻 */

/* Private functions ---------------------------------------------------------*/
static void Judge_On_Frame(void *ctx, uint16_t cmd_id, const uint8_t *data, uint16_t len)
{
    (void)ctx;
    (void)Judge_Decode(&g_judge.data, cmd_id, data, len, s_now);
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  裁判模块初始化(调度器启动前)
 */
void Judge_Init(void)
{
    memset(&g_judge, 0, sizeof(g_judge));
    Judge_Parser_Init(&s_parser);
    s_head = 0U;
    s_tail = 0U;
    s_overflow = 0U;
    s_permit_raw = false;
    g_judge.deny = JUDGE_DENY_OFFLINE;
}

/**
 * @brief  串口接收入口(中断上下文)：只拷贝
 * @param  buf 接收缓冲
 * @param  len 本次实际收到字节数
 */
void Judge_Rx(const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    uint16_t head = s_head;
    uint16_t next;

    for (i = 0U; i < len; i++) {
        next = (uint16_t)((head + 1U) & (JUDGE_RING_LEN - 1U));
        if (next == s_tail) {
            s_overflow += (uint32_t)(len - i);
            break;
        }
        s_ring[head] = buf[i];
        head = next;
    }
    s_head = head;
}

/**
 * @brief  周期处理：取出字节解析，更新在线与许可
 * @param  now 当前时刻 ms
 */
void Judge_Poll(uint32_t now)
{
    static bool s_was_online = false;   /* 上次在线状态 */
    judge_permit_cfg_t cfg;
    uint16_t head = s_head;
    uint16_t tail = s_tail;
    uint16_t n;

    s_now = now;
    while (tail != head) {
        n = (head > tail) ? (uint16_t)(head - tail) : (uint16_t)(JUDGE_RING_LEN - tail);
        Judge_Parser_Feed(&s_parser, &s_ring[tail], n, Judge_On_Frame, NULL);
        tail = (uint16_t)((tail + n) & (JUDGE_RING_LEN - 1U));
    }
    s_tail = tail;

    cfg.online_ms = JUDGE_ONLINE_TIMEOUT_MS;
    cfg.status_fresh_ms = JUDGE_STATUS_FRESH_MS;
    cfg.dart_cmd_fresh_ms = JUDGE_DART_CMD_FRESH_MS;
    cfg.dart_info_fresh_ms = JUDGE_DART_INFO_FRESH_MS;
    cfg.require_remain = (JUDGE_REQUIRE_REMAIN_TIME != 0);
    g_judge.deny = Judge_Permit_Eval(&g_judge.data, &cfg, now);
    g_judge.online = ((g_judge.deny & JUDGE_DENY_OFFLINE) == 0U) ? 1U : 0U;
    g_judge.permit_raw = (g_judge.deny == 0U) ? 1U : 0U;
    g_judge.test_bypass = DART_JUDGE_BYPASS ? 1U : 0U;
    g_judge.frames_ok = s_parser.frames_ok;
    g_judge.crc8_err = s_parser.crc8_err;
    g_judge.crc16_err = s_parser.crc16_err;
    g_judge.ring_overflow = s_overflow;
    s_permit_raw = (g_judge.permit_raw != 0U);

    if ((g_judge.online != 0U) != s_was_online) {
        s_was_online = (g_judge.online != 0U);
        (void)Log_Printf(s_was_online ? LOG_LVL_INFO : LOG_LVL_WARN, "\xE8\xA3\x81\xE5\x88\xA4\xE7\xB3\xBB\xE7\xBB\x9F%s\xEF\xBC\x8C\xE6\x9C\xBA\xE5\x99\xA8\xE4\xBA\xBAID %u",  /* 裁判系统%s，机器人ID %u */
                         s_was_online ? "\xE4\xB8\x8A\xE7\xBA\xBF" : "\xE7\xA6\xBB\xE7\xBA\xBF", g_judge.data.robot_id);  /* 上线 | 离线 */
    }
}

/**
 * @brief  裁判数据是否在线
 */
bool Judge_Is_Online(void)
{
    return g_judge.online != 0U;
}

/**
 * @brief  裁判侧是否允许本次释放
 * @retval 调试、训练档恒 true；比赛档按比赛中、舱门全开、剩余时间与新鲜度
 */
bool Judge_Fire_Permit(void)
{
#if DART_JUDGE_BYPASS
    /* WARNING: 非比赛档旁路，上场必须用比赛档 */
    (void)s_permit_raw;
    return true;
#else
    return s_permit_raw;
#endif
}

/**
 * @brief  读取闸门状态(数据陈旧时为 UNKNOWN)
 */
judge_gate_e Judge_Get_Gate_State(void)
{
    if ((g_judge.deny & (JUDGE_DENY_OFFLINE | JUDGE_DENY_GATE_DATA)) != 0U) {
        return JUDGE_GATE_UNKNOWN;
    }
    switch (g_judge.data.gate_raw) {
        case JUDGE_GATE_RAW_OPEN:   return JUDGE_GATE_OPEN;
        case JUDGE_GATE_RAW_CLOSED: return JUDGE_GATE_CLOSED;
        case JUDGE_GATE_RAW_MOVING: return JUDGE_GATE_MOVING;
        default:                    return JUDGE_GATE_UNKNOWN;
    }
}

/**
 * @brief  读取选定目标(无 0x0105 或离线时为 UNKNOWN)
 */
judge_target_e Judge_Get_Target(void)
{
    if (((g_judge.deny & JUDGE_DENY_OFFLINE) != 0U) || (g_judge.data.have_dart_info == 0U)) {
        return JUDGE_TARGET_UNKNOWN;
    }
    switch (g_judge.data.target_sel) {
        case 0U: return JUDGE_TARGET_OUTPOST;
        case 1U: return JUDGE_TARGET_BASE_FIXED;
        case 2U: return JUDGE_TARGET_BASE_RAND_FIXED;
        case 3U: return JUDGE_TARGET_BASE_RAND_MOVE;
        case 4U: return JUDGE_TARGET_BASE_END_MOVE;
        default: return JUDGE_TARGET_UNKNOWN;
    }
}
