/**
 ******************************************************************************
 * @file    judge_frame.h
 * @author  RobotPilots 镖架电控
 * @brief   裁判系统帧解析、镖架相关命令解码与发射许可判定(纯逻辑)
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  依据《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0(20261029)》：
 *  帧 = frame_header(5：SOF 0xA5、data_length 2、seq 1、CRC8 1) + cmd_id 2
 *       + data n + CRC16 2(整包)，小端。
 *  只解码镖架用到的命令：
 *    0x0001 比赛状态(1Hz)：bit0-3 类型、bit4-7 阶段(4=比赛中)、剩余时间 s
 *    0x0105 飞镖发射相关(1Hz)：发射剩余时间 s；dart_info bit0-2 最近命中、
 *           bit3-5 对方被击中次数、bit6-8 选定目标
 *    0x020A 飞镖选手端指令(3Hz)：发射站状态 1 关闭 / 2 开关中 / 0 已开启；
 *           切换目标时剩余时间、最后确定发射指令时剩余时间
 *    0x0201 机器人性能体系：robot_id(8 红方飞镖 / 108 蓝方飞镖)
 *  不依赖 HAL，CRC 用 AlgorithmLayer/crc.c。
 *  NOTE: "发射剩余时间>0"作为窗口条件的含义未经联调确认，由
 *        JUDGE_REQUIRE_REMAIN_TIME 控制。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __JUDGE_FRAME_H
#define __JUDGE_FRAME_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported macro ------------------------------------------------------------*/
#define JUDGE_SOF               (0xA5U)   /* 帧起始字节 */
#define JUDGE_HEADER_LEN        (5U)      /* 帧头字节数 */
#define JUDGE_DATA_MAX          (128U)    /* 接受的最大 data 长度 */
#define JUDGE_FRAME_MAX         (JUDGE_HEADER_LEN + 2U + JUDGE_DATA_MAX + 2U) /* 最大帧长 */

#define JUDGE_CMD_GAME_STATUS   (0x0001U) /* 比赛状态 */
#define JUDGE_CMD_DART_INFO     (0x0105U) /* 飞镖发射相关 */
#define JUDGE_CMD_ROBOT_STATUS  (0x0201U) /* 机器人性能体系 */
#define JUDGE_CMD_DART_CMD      (0x020AU) /* 飞镖选手端指令 */

#define JUDGE_PROGRESS_RUNNING  (4U)      /* 比赛阶段：比赛中 */
#define JUDGE_GATE_RAW_OPEN     (0U)      /* 0x020A：已开启 */
#define JUDGE_GATE_RAW_CLOSED   (1U)      /* 0x020A：关闭 */
#define JUDGE_GATE_RAW_MOVING   (2U)      /* 0x020A：开启或关闭中 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  流式解析器
 */
typedef struct {
    uint8_t  buf[JUDGE_FRAME_MAX];   /* 拼帧缓冲 */
    uint16_t len;                    /* 已缓存字节数 */
    uint32_t frames_ok;              /* 校验通过帧数 */
    uint32_t crc8_err;               /* 帧头 CRC8 错误数 */
    uint32_t crc16_err;              /* 整包 CRC16 错误数 */
    uint32_t len_err;                /* data 长度超限数 */
    uint32_t drop_bytes;             /* 同步时丢弃字节数 */
} judge_parser_t;

/**
 * @brief  解码后的裁判数据(MemRW3 观察)
 */
typedef struct {
    uint8_t  game_type;          /* 比赛类型 1=超级对抗赛 */
    uint8_t  game_progress;      /* 阶段 0~5，4=比赛中 */
    uint16_t stage_remain_s;     /* 当前阶段剩余 s */
    uint8_t  gate_raw;           /* 发射站状态 0开 1关 2开关中 */
    uint8_t  dart_remain_s;      /* 己方飞镖发射剩余时间 s */
    uint16_t dart_info;          /* 0x0105 原始位段 */
    uint8_t  last_hit;           /* 最近命中目标 0~6 */
    uint8_t  opp_hit_cnt;        /* 对方被击中计次 0~4 */
    uint8_t  target_sel;         /* 选定目标 0~4 */
    uint8_t  robot_id;           /* 本机 ID，8 红/108 蓝飞镖 */
    uint16_t target_change_s;    /* 切换目标时比赛剩余 s */
    uint16_t launch_cmd_s;       /* 最后确定发射指令时剩余 s */
    uint32_t any_ms;             /* 最近任一有效帧 ms */
    uint32_t status_ms;          /* 最近 0x0001 ms */
    uint32_t dart_info_ms;       /* 最近 0x0105 ms */
    uint32_t dart_cmd_ms;        /* 最近 0x020A ms */
    uint32_t robot_ms;           /* 最近 0x0201 ms */
    uint8_t  have_status;        /* 1:收到过 0x0001 */
    uint8_t  have_dart_info;     /* 1:收到过 0x0105 */
    uint8_t  have_dart_cmd;      /* 1:收到过 0x020A */
    uint8_t  have_any;           /* 1:收到过任一有效帧 */
    uint32_t launch_cmd_cnt;     /* 发射指令时间变化次数 */
} judge_data_t;

/**
 * @brief  许可判定的时间阈值
 */
typedef struct {
    uint32_t online_ms;          /* 任一帧超时 ms */
    uint32_t status_fresh_ms;    /* 0x0001 新鲜度 ms */
    uint32_t dart_cmd_fresh_ms;  /* 0x020A 新鲜度 ms */
    uint32_t dart_info_fresh_ms; /* 0x0105 新鲜度 ms */
    bool     require_remain;     /* 要求发射剩余时间>0 */
} judge_permit_cfg_t;

/**
 * @brief  许可拒绝原因位
 */
typedef enum {
    JUDGE_DENY_OFFLINE   = (1UL << 0),  /* 离线 */
    JUDGE_DENY_STATUS    = (1UL << 1),  /* 无/陈旧比赛状态 */
    JUDGE_DENY_NOT_RUN   = (1UL << 2),  /* 不在比赛中 */
    JUDGE_DENY_GATE_DATA = (1UL << 3),  /* 无/陈旧 0x020A */
    JUDGE_DENY_GATE      = (1UL << 4),  /* 发射站未全开 */
    JUDGE_DENY_INFO_DATA = (1UL << 5),  /* 无/陈旧 0x0105 */
    JUDGE_DENY_REMAIN    = (1UL << 6),  /* 发射剩余时间为 0 */
} judge_deny_e;

/* 解析出一帧时的回调 */
typedef void (*judge_frame_cb_t)(void *ctx, uint16_t cmd_id, const uint8_t *data, uint16_t len);

/* Exported functions --------------------------------------------------------*/
void     Judge_Parser_Init(judge_parser_t *p);
void     Judge_Parser_Feed(judge_parser_t *p, const uint8_t *data, uint16_t n,
                           judge_frame_cb_t cb, void *ctx);
bool     Judge_Decode(judge_data_t *d, uint16_t cmd_id, const uint8_t *data, uint16_t len,
                      uint32_t now);
uint32_t Judge_Permit_Eval(const judge_data_t *d, const judge_permit_cfg_t *cfg, uint32_t now);

#endif /* __JUDGE_FRAME_H */
