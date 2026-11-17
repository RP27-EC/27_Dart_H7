/**
 ******************************************************************************
 * @file    param_record.c
 * @author  RobotPilots 镖架电控
 * @brief   参数记录纯逻辑实现
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  CRC32 为 IEEE 802.3 反射多项式 0xEDB88320，初值与结果异或 0xFFFFFFFF，
 *  逐位计算，不占查表空间(只在上电和保存时运行)。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "param_record.h"
#include <string.h>

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  CRC32(IEEE)
 */
uint32_t Param_Crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t bit;

    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++) {
            crc = ((crc & 1UL) != 0UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

/**
 * @brief  组装一个完整槽(未用字节填 0xFF)
 * @param  slot    输出缓冲，PARAM_SLOT_SIZE 字节
 * @param  size    载荷字节数，<= PARAM_PAYLOAD_MAX
 */
void Param_Slot_Seal(uint8_t *slot, uint16_t version, uint32_t seq,
                     const void *payload, uint16_t size)
{
    param_head_t head;
    uint32_t crc;

    if (size > PARAM_PAYLOAD_MAX) {
        size = (uint16_t)PARAM_PAYLOAD_MAX;
    }
    memset(slot, 0xFF, PARAM_SLOT_SIZE);
    head.magic = PARAM_MAGIC;
    head.version = version;
    head.size = size;
    head.seq = seq;
    head.reserved = 0U;
    memcpy(slot, &head, sizeof(head));
    memcpy(slot + PARAM_HEAD_SIZE, payload, size);
    crc = Param_Crc32(slot, PARAM_SLOT_SIZE - 4U);
    memcpy(slot + PARAM_SLOT_SIZE - 4U, &crc, sizeof(crc));
}

/**
 * @brief  槽是否为本版本、本长度的有效记录
 */
bool Param_Slot_Check(const uint8_t *slot, uint16_t version, uint16_t size)
{
    param_head_t head;
    uint32_t crc;

    memcpy(&head, slot, sizeof(head));
    if ((head.magic != PARAM_MAGIC) || (head.version != version) || (head.size != size)) {
        return false;
    }
    memcpy(&crc, slot + PARAM_SLOT_SIZE - 4U, sizeof(crc));
    return crc == Param_Crc32(slot, PARAM_SLOT_SIZE - 4U);
}

/**
 * @brief  槽是否全为 0xFF(擦除态)
 */
bool Param_Slot_Is_Empty(const uint8_t *slot)
{
    uint32_t i;

    for (i = 0U; i < PARAM_SLOT_SIZE; i++) {
        if (slot[i] != 0xFFU) {
            return false;
        }
    }
    return true;
}

/**
 * @brief  扫描扇区
 * @param  base     扇区起始地址(或 RAM 镜像)
 * @param  slot_num 槽数
 * @note   追加写：遇到第一个空槽即停止，之后的槽不再检查
 */
void Param_Scan(const uint8_t *base, uint32_t slot_num, uint16_t version, uint16_t size,
                param_scan_t *res)
{
    uint32_t i;
    const uint8_t *slot;
    param_head_t head;

    res->last_valid = -1;
    res->next_free = -1;
    res->last_seq = 0U;
    res->bad_slots = 0U;
    for (i = 0U; i < slot_num; i++) {
        slot = base + (i * PARAM_SLOT_SIZE);
        if (Param_Slot_Is_Empty(slot)) {
            res->next_free = (int32_t)i;
            return;
        }
        if (!Param_Slot_Check(slot, version, size)) {
            res->bad_slots++;
            continue;
        }
        memcpy(&head, slot, sizeof(head));
        if ((res->last_valid < 0) || ((int32_t)(head.seq - res->last_seq) > 0)) {
            res->last_valid = (int32_t)i;
            res->last_seq = head.seq;
        }
    }
}

/**
 * @brief  自动保存是否到期
 * @param  allowed   当前允许擦写(如 SAFE 且电机无输出)
 * @param  value     当前值
 * @param  saved     已存入 Flash 的值
 * @param  now       当前时刻 ms
 * @param  change_ms 当前值最近一次变化的时刻 ms
 * @param  delay_ms  变化后需静置的时间 ms
 * @param  failed    上一次自动保存失败
 * @param  fail_ms   上一次失败的时刻 ms
 * @param  retry_ms  失败后的重试间隔 ms
 * @retval true 现在应保存
 * @note   时刻用无符号差值比较，tick 回绕后仍正确。
 */
bool Param_Auto_Save_Due(bool allowed, uint32_t value, uint32_t saved,
                         uint32_t now, uint32_t change_ms, uint32_t delay_ms,
                         bool failed, uint32_t fail_ms, uint32_t retry_ms)
{
    if (!allowed || (value == saved)) {
        return false;
    }
    if ((now - change_ms) < delay_ms) {
        return false;
    }
    if (failed && ((now - fail_ms) < retry_ms)) {
        return false;
    }
    return true;
}
