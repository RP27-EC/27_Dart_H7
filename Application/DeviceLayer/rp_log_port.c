/**
 ******************************************************************************
 * @file    rp_log_port.c
 * @brief   RP_Log 的妙板串口后端：DMA 发送，静态发送缓冲
 * @attention
 *  上游 RP_Log_Work 把栈上缓冲区的地址交给 RP_Log_Transmit。
 *  DMA 发送时函数已返回，这块栈内存会被覆盖，所以这里先拷贝到静态缓冲区。
 *  妙板用 UART7(PE8 TX，4 针 GH 口，带 5V；PE7 不接)，日志模块固定 115200 8N1。
 *  依赖 CubeMX 已配置 UART7 TX DMA(DMA2_Stream0)，并开启 DMA 流中断和 UART7 中断。
 *  2026-11-17 由 USART10 改到 UART7：PE7/PE8 不耐 5V，日志板只收不发，无输入风险。
 *  s_tx_buf 随全部 RW/ZI 放在 AXI SRAM(见 DM-MC02.sct)，DMA 可访问；D-Cache 关闭。
 ******************************************************************************
 */
#include "rp_log_port.h"
#include "RP_Log.h"
#include "usart.h"
#include <string.h>

#define RP_LOG_UART (&huart7)  /* 日志串口 UART7 */

static uint8_t s_tx_buf[RP_LOG_ENTRY_MAX_SIZE]; /* DMA 发送缓冲 */

/**
 * @brief  覆盖 RP_Log.c 中的弱定义，启动一次 DMA 发送
 * @param  data   待发送数据
 * @param  length 字节数，不超过 RP_LOG_ENTRY_MAX_SIZE
 * @retval 0 已启动；-1 串口忙或启动失败
 */
int RP_Log_Transmit(const uint8_t *data, uint16_t length)
{
    if (length > sizeof(s_tx_buf)) {
        length = (uint16_t)sizeof(s_tx_buf);
    }
    if (RP_LOG_UART->gState != HAL_UART_STATE_READY) {
        return -1;
    }
    memcpy(s_tx_buf, data, length);
    if (HAL_UART_Transmit_DMA(RP_LOG_UART, s_tx_buf, length) != HAL_OK) {
        return -1;
    }
    return 0;
}

/**
 * @brief  查询串口发送是否空闲
 * @retval 1 空闲；0 发送中
 */
uint8_t RP_Log_Port_Is_Idle(void)
{
    return (RP_LOG_UART->gState == HAL_UART_STATE_READY) ? 1U : 0U;
}

/**
 * @brief  日志线程周期调用，串口空闲时发送一条
 * @note   上游在发送失败时把日志放回队尾，会打乱顺序，因此忙时不取出。
 */
void RP_Log_Port_Work(void)
{
    if (RP_Log_Port_Is_Idle() != 0U) {
        g_rp_log.work(&g_rp_log);
    }
}
