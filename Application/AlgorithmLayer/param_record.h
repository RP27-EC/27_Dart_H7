/**
 ******************************************************************************
 * @file    param_record.h
 * @author  RobotPilots 镖架电控
 * @brief   参数记录纯逻辑：定长槽、CRC32、追加写扫描
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  不依赖 HAL。一个扇区按 PARAM_SLOT_SIZE 字节切成若干槽，只追加写：
 *  1. 每槽 = 16 字节头(magic/version/size/seq/保留) + 载荷 + 末尾 4 字节 CRC32，
 *     CRC 覆盖槽内除最后 4 字节外的全部字节。
 *  2. 扫描时全 0xFF 的槽为空槽，第一个空槽就是下次写入位置；
 *     头或 CRC 不对的槽(如掉电写了一半)跳过，取 seq 最大的有效槽。
 *  3. 没有空槽时由调用方擦除整个扇区后从第 0 槽写。
 *  4. Param_Auto_Save_Due：值变化后静置一段时间再存、失败后退避重试的
 *     判定，供自动保存使用。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __PARAM_RECORD_H
#define __PARAM_RECORD_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported macro ------------------------------------------------------------*/
#define PARAM_SLOT_SIZE      (256U)          /* 槽长，32 字节整数倍 */
#define PARAM_HEAD_SIZE      (16U)           /* 槽头字节数 */
#define PARAM_PAYLOAD_MAX    (PARAM_SLOT_SIZE - PARAM_HEAD_SIZE - 4U) /* 载荷上限 */
#define PARAM_MAGIC          (0x50524144UL)  /* "DARP" 小端 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  槽头
 */
typedef struct {
    uint32_t magic;          /* PARAM_MAGIC */
    uint16_t version;        /* 载荷布局版本 */
    uint16_t size;           /* 载荷字节数 */
    uint32_t seq;            /* 写入序号，递增 */
    uint32_t reserved;       /* 保留，写 0 */
} param_head_t;

/**
 * @brief  扫描结果
 */
typedef struct {
    int32_t  last_valid;     /* 最新有效槽号，-1 无 */
    int32_t  next_free;      /* 下一个空槽号，-1 已满 */
    uint32_t last_seq;       /* 最新有效槽 seq */
    uint32_t bad_slots;      /* 非空但校验失败的槽数 */
} param_scan_t;

/* Exported functions --------------------------------------------------------*/
uint32_t Param_Crc32(const uint8_t *data, uint32_t len);
void Param_Slot_Seal(uint8_t *slot, uint16_t version, uint32_t seq,
                     const void *payload, uint16_t size);
bool Param_Slot_Check(const uint8_t *slot, uint16_t version, uint16_t size);
bool Param_Slot_Is_Empty(const uint8_t *slot);
void Param_Scan(const uint8_t *base, uint32_t slot_num, uint16_t version, uint16_t size,
                param_scan_t *res);
bool Param_Auto_Save_Due(bool allowed, uint32_t value, uint32_t saved,
                         uint32_t now, uint32_t change_ms, uint32_t delay_ms,
                         bool failed, uint32_t fail_ms, uint32_t retry_ms);

#endif /* __PARAM_RECORD_H */
