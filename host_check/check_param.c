/**
 * @file    check_param.c
 * @brief   上位机纯逻辑检查：param_record.c 槽封装、校验、追加扫描
 * @note    用 RAM 数组模拟擦除后的扇区；结论只表示"逻辑符合预期"，不代表 Flash 实机读写正常。
 */
#include <stdio.h>
#include <string.h>
#include "param_record.h"

static int s_fail = 0;
static int s_pass = 0;
#define CHECK(cond, msg) do { if (cond) { s_pass++; } else { s_fail++; \
    printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } } while (0)

#define SLOTS  (8U)
static uint8_t s_sector[SLOTS * PARAM_SLOT_SIZE];

typedef struct { float a; int32_t b; uint8_t c[20]; } payload_t;

int main(void)
{
    payload_t pl = { 1.5f, -7, { 1, 2, 3 } };
    payload_t out;
    param_scan_t sc;
    uint32_t i;
    const uint8_t crc_ref[] = "123456789";

    printf("1. CRC32 与封装\n");
    CHECK(Param_Crc32(crc_ref, 9U) == 0xCBF43926UL, "CRC32(\"123456789\") 应为标准值 0xCBF43926");
    memset(s_sector, 0xFF, sizeof(s_sector));
    Param_Scan(s_sector, SLOTS, 2U, (uint16_t)sizeof(pl), &sc);
    CHECK((sc.last_valid == -1) && (sc.next_free == 0), "空扇区：无记录，从 0 槽写");
    Param_Slot_Seal(&s_sector[0], 2U, 1U, &pl, (uint16_t)sizeof(pl));
    CHECK(Param_Slot_Check(&s_sector[0], 2U, (uint16_t)sizeof(pl)), "封装后应校验通过");
    CHECK(!Param_Slot_Check(&s_sector[0], 3U, (uint16_t)sizeof(pl)), "版本不符应无效");
    CHECK(!Param_Slot_Check(&s_sector[0], 2U, (uint16_t)(sizeof(pl) + 4U)), "长度不符应无效");
    memcpy(&out, &s_sector[PARAM_HEAD_SIZE], sizeof(out));
    CHECK((out.a == 1.5f) && (out.b == -7) && (out.c[2] == 3U), "载荷原样取回");

    printf("2. 追加写、坏槽跳过、写满\n");
    pl.b = 2;
    Param_Slot_Seal(&s_sector[PARAM_SLOT_SIZE], 2U, 2U, &pl, (uint16_t)sizeof(pl));
    Param_Scan(s_sector, SLOTS, 2U, (uint16_t)sizeof(pl), &sc);
    CHECK((sc.last_valid == 1) && (sc.next_free == 2) && (sc.last_seq == 2U), "取 seq 最大的槽");
    /* 模拟掉电：第 2 槽只写了前 32 字节 */
    Param_Slot_Seal(&s_sector[2U * PARAM_SLOT_SIZE], 2U, 3U, &pl, (uint16_t)sizeof(pl));
    memset(&s_sector[2U * PARAM_SLOT_SIZE + 32U], 0xFF, PARAM_SLOT_SIZE - 32U);
    Param_Scan(s_sector, SLOTS, 2U, (uint16_t)sizeof(pl), &sc);
    CHECK((sc.last_valid == 1) && (sc.bad_slots == 1U) && (sc.next_free == 3), "半写槽跳过，仍用上一条");
    for (i = 3U; i < SLOTS; i++) {
        Param_Slot_Seal(&s_sector[i * PARAM_SLOT_SIZE], 2U, 10U + i, &pl, (uint16_t)sizeof(pl));
    }
    Param_Scan(s_sector, SLOTS, 2U, (uint16_t)sizeof(pl), &sc);
    CHECK((sc.next_free == -1) && (sc.last_valid == (int32_t)(SLOTS - 1U)), "写满时无空槽，需擦除");
    s_sector[(SLOTS - 1U) * PARAM_SLOT_SIZE + 20U] ^= 0x01U;
    Param_Scan(s_sector, SLOTS, 2U, (uint16_t)sizeof(pl), &sc);
    CHECK(sc.last_valid == (int32_t)(SLOTS - 2U), "最新槽位翻转后回退到上一条");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
