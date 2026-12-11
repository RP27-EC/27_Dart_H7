/**
 ******************************************************************************
 * @file    judge_protocol.h
 * @author  RobotPilots 镖架电控
 * @brief   裁判系统接入(2027 通信协议 V1.0.0，USART1)
 * @version V1.1
 * @date    2026-11-17
 ******************************************************************************
 * @attention
 *  链路：妙板 USART1 PA9 TX / PA10 RX(3 针口)，115200 8N1，DMA 空闲接收；
 *  接电源管理模块 User 串口，只接 GND/TX/RX。PA9/PA10 耐 5V。
 *  (2026-11-17 由 UART7 改到 USART1。)
 *  1. Judge_Rx 在串口/DMA 中断里只把字节拷进环形缓冲；Judge_Poll 在
 *     CommunityTask 解析，结果放在 g_judge(MemRW3 观察)。
 *  2. 舱门全开、比赛中、发射剩余时间必须来自有效且新鲜的裁判帧；
 *     离线或过期时一律视为不允许(拒绝原因见 g_judge.deny)。
 *  3. 调试、训练档(DART_JUDGE_BYPASS)下 Judge_Fire_Permit 旁路为允许，
 *     但解析和 g_judge.deny 照常更新，可先观察再关旁路。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __JUDGE_PROTOCOL_H
#define __JUDGE_PROTOCOL_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"
#include "judge_frame.h"

/* Exported macro ------------------------------------------------------------*/
#define JUDGE_RING_LEN          (1024U)  /* 接收环形缓冲，2 的幂 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  镖架闸门状态(业务抽象)
 */
typedef enum {
    JUDGE_GATE_UNKNOWN = 0,  /* 未知/数据无效 */
    JUDGE_GATE_CLOSED,       /* 关闭 */
    JUDGE_GATE_MOVING,       /* 开启或关闭中，禁止发射 */
    JUDGE_GATE_OPEN,         /* 全开 */
} judge_gate_e;

/**
 * @brief  打击目标(业务抽象，来自 0x0105 bit6-8)
 */
typedef enum {
    JUDGE_TARGET_UNKNOWN = 0,      /* 未知/数据无效 */
    JUDGE_TARGET_OUTPOST,          /* 前哨站(含开局默认/未选定) */
    JUDGE_TARGET_BASE_FIXED,       /* 基地固定靶 */
    JUDGE_TARGET_BASE_RAND_FIXED,  /* 基地随机固定靶 */
    JUDGE_TARGET_BASE_RAND_MOVE,   /* 基地随机移动靶 */
    JUDGE_TARGET_BASE_END_MOVE,    /* 基地末端移动靶 */
} judge_target_e;

/**
 * @brief  裁判接入状态(MemRW3 观察)
 */
typedef struct {
    judge_data_t data;       /* 解码数据 */
    uint32_t deny;           /* 许可拒绝原因 judge_deny_e，0=允许 */
    uint8_t  online;         /* 1:在线 */
    uint8_t  permit_raw;     /* 1:不含测试旁路时允许 */
    uint8_t  test_bypass;    /* 1:测试模式旁路生效 */
    uint8_t  reserved;       /* 保留 */
    uint32_t frames_ok;      /* 校验通过帧数 */
    uint32_t crc8_err;       /* 帧头错误数 */
    uint32_t crc16_err;      /* 整包错误数 */
    uint32_t ring_overflow;  /* 环形缓冲溢出字节 */
} judge_stat_t;

/* Exported variables --------------------------------------------------------*/
extern judge_stat_t g_judge;

/* Exported functions --------------------------------------------------------*/
void Judge_Init(void);
void Judge_Rx(const uint8_t *buf, uint16_t len);
void Judge_Poll(uint32_t now);
bool Judge_Is_Online(void);
bool Judge_Fire_Permit(void);
judge_gate_e Judge_Get_Gate_State(void);
judge_target_e Judge_Get_Target(void);

#endif /* __JUDGE_PROTOCOL_H */
