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

    printf("3. V2 记录后追加 V3 记录(布局升级兼容)\n");
    {
        typedef struct { float a; int32_t b; uint8_t c[20]; uint32_t total; } payload3_t;
        payload3_t p3;
        memset(s_sector, 0xFF, sizeof(s_sector));
        Param_Slot_Seal(&s_sector[0], 2U, 1U, &pl, (uint16_t)sizeof(pl));
        Param_Slot_Seal(&s_sector[PARAM_SLOT_SIZE], 2U, 2U, &pl, (uint16_t)sizeof(pl));
        Param_Scan(s_sector, SLOTS, 3U, (uint16_t)sizeof(p3), &sc);
        CHECK((sc.last_valid == -1) && (sc.next_free == 2) && (sc.bad_slots == 2U),
              "只有 V2 记录时按 V3 扫：无有效记录，接在 V2 后面写");
        Param_Scan(s_sector, SLOTS, 2U, (uint16_t)sizeof(pl), &sc);
        CHECK(sc.last_valid == 1, "按 V2 扫能取到最新 V2 记录(兼容载入)");
        memset(&p3, 0, sizeof(p3));
        p3.total = 1234U;
        Param_Slot_Seal(&s_sector[2U * PARAM_SLOT_SIZE], 3U, 1U, &p3, (uint16_t)sizeof(p3));
        Param_Scan(s_sector, SLOTS, 3U, (uint16_t)sizeof(p3), &sc);
        CHECK((sc.last_valid == 2) && (sc.next_free == 3), "写入 V3 后按 V3 扫取到它");
        memcpy(&p3, &s_sector[2U * PARAM_SLOT_SIZE + PARAM_HEAD_SIZE], sizeof(p3));
        CHECK(p3.total == 1234U, "V3 计数原样取回");
    }

    printf("4. 自动保存时机 Param_Auto_Save_Due\n");
    CHECK(!Param_Auto_Save_Due(false, 5U, 4U, 10000U, 0U, 3000U, false, 0U, 30000U), "不允许擦写时不存");
    CHECK(!Param_Auto_Save_Due(true, 5U, 5U, 10000U, 0U, 3000U, false, 0U, 30000U), "值与 Flash 相同不存");
    CHECK(!Param_Auto_Save_Due(true, 5U, 4U, 2999U, 0U, 3000U, false, 0U, 30000U), "静置未满 3 s 不存");
    CHECK(Param_Auto_Save_Due(true, 5U, 4U, 3000U, 0U, 3000U, false, 0U, 30000U), "静置满 3 s 存");
    CHECK(!Param_Auto_Save_Due(true, 5U, 4U, 20000U, 0U, 3000U, true, 5000U, 30000U), "失败后 30 s 内不重试");
    CHECK(Param_Auto_Save_Due(true, 5U, 4U, 35000U, 0U, 3000U, true, 5000U, 30000U), "失败满 30 s 后重试");
    CHECK(Param_Auto_Save_Due(true, 5U, 4U, 1000U, 0xFFFFF000UL, 3000U, false, 0U, 30000U),
          "tick 回绕后静置时间仍按差值算");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
