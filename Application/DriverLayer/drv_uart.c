/**
 ******************************************************************************
 * @file    drv_uart.c
 * @author  RobotPilots 镖架电控
 * @brief   妙板 UART 驱动实现(ReceiveToIdle DMA)
 * @version V1.1
 * @date    2026-11-17
 ******************************************************************************
 * @attention
 *  1. HAL 在空闲中断(UART 中断)或缓冲满(DMA 中断)时调用
 *     HAL_UARTEx_RxEventCallback；普通模式下此时接收已结束，必须重启。
 *  2. 发生 ORE/FE/NE/PE 等错误时 HAL 会中止 DMA 接收并调用
 *     HAL_UART_ErrorCallback，这里同样重启，丢弃当前不完整帧。
 *  3. 回调只做分发和统计，具体协议在 config_uart.c 中实现。
 *  4. UART7 只做 RP_Log 发送(rp_log_port.c，TX DMA)，不启动接收；
 *     PE7 为 TT 脚且不接线，不在本文件查表。
 *  5. USART10 给串口屏，USART1 给裁判，UART8(扩展 IO)给 2.4G DL20，
 *     接收方式相同。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_uart.h"

/* Private variables ---------------------------------------------------------*/
/* 32 字节对齐：以后开 D-Cache 时便于按 Cache 行维护 */
static uint8_t s_uart5_rxbuf[UART5_RX_BUF_LEN]   __attribute__((aligned(32)));
static uint8_t s_usart1_rxbuf[USART1_RX_BUF_LEN]   __attribute__((aligned(32)));
static uint8_t s_uart8_rxbuf[UART8_RX_BUF_LEN]     __attribute__((aligned(32)));
static uint8_t s_usart10_rxbuf[USART10_RX_BUF_LEN] __attribute__((aligned(32)));

/* Exported variables --------------------------------------------------------*/
volatile drv_uart_stat_t g_uart5_stat;    /* UART5 DBUS 统计 */
volatile drv_uart_stat_t g_usart1_stat;   /* USART1 裁判统计 */
volatile drv_uart_stat_t g_uart8_stat;    /* UART8 2.4G 统计 */
volatile drv_uart_stat_t g_usart10_stat;  /* USART10 串口屏统计 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  按句柄取接收缓冲、长度与统计结构
 * @param  huart 串口句柄
 * @param  buf   输出：缓冲地址
 * @param  len   输出：缓冲长度
 * @retval 统计结构指针；未启用接收的串口返回 NULL
 */
static volatile drv_uart_stat_t *Drv_Uart_Lookup(const UART_HandleTypeDef *huart,
                                                 uint8_t **buf, uint16_t *len)
{
    if (huart == &huart5) {
        *buf = s_uart5_rxbuf;
        *len = (uint16_t)UART5_RX_BUF_LEN;
        return &g_uart5_stat;
    }
    if (huart == &huart1) {
        *buf = s_usart1_rxbuf;
        *len = (uint16_t)USART1_RX_BUF_LEN;
        return &g_usart1_stat;
    }
    if (huart == &huart8) {
        *buf = s_uart8_rxbuf;
        *len = (uint16_t)UART8_RX_BUF_LEN;
        return &g_uart8_stat;
    }
    if (huart == &huart10) {
        *buf = s_usart10_rxbuf;
        *len = (uint16_t)USART10_RX_BUF_LEN;
        return &g_usart10_stat;
    }
    return NULL;
}

/**
 * @brief  启动(或重启)一路 DMA 空闲接收
 * @param  huart 串口句柄
 * @retval 无
 */
static void Drv_Uart_Rx_Start(UART_HandleTypeDef *huart)
{
    uint8_t *buf = NULL;
    uint16_t len = 0U;
    volatile drv_uart_stat_t *stat = Drv_Uart_Lookup(huart, &buf, &len);

    if (stat == NULL) {
        return;
    }
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, buf, len) != HAL_OK) {
        stat->restart_fail++;
        return;
    }
    /* 只要空闲和满两种事件，不要半传输事件 */
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  启动 UART5/USART1/UART8/USART10 的 DMA 空闲接收
 * @param  无
 * @retval 无
 * @note   在 MX_xxx_UART_Init 之后、调度器启动之前调用一次
 */
void DRV_UART_Init(void)
{
    Drv_Uart_Rx_Start(&huart5);
    Drv_Uart_Rx_Start(&huart1);
    Drv_Uart_Rx_Start(&huart8);
    Drv_Uart_Rx_Start(&huart10);
}

/* HAL callbacks -------------------------------------------------------------*/
/**
 * @brief  接收事件回调：分发本次数据并重启接收
 * @param  huart 串口句柄
 * @param  Size  本次缓冲内有效字节数
 * @retval 无
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint8_t *buf = NULL;
    uint16_t len = 0U;
    volatile drv_uart_stat_t *stat = Drv_Uart_Lookup(huart, &buf, &len);

    if (stat == NULL) {
        return;
    }
    if (Size > len) {
        Size = len;
    }
    stat->rx_event++;
    stat->rx_bytes += Size;

    if (huart == &huart5) {
        UART5_rxDataHandler(buf, Size);
    } else if (huart == &huart1) {
        USART1_rxDataHandler(buf, Size);
    } else if (huart == &huart8) {
        UART8_rxDataHandler(buf, Size);
    } else {
        USART10_rxDataHandler(buf, Size);
    }
    Drv_Uart_Rx_Start(huart);
}

/**
 * @brief  串口错误回调：计数并重启接收
 * @param  huart 串口句柄
 * @retval 无
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uint8_t *buf = NULL;
    uint16_t len = 0U;
    volatile drv_uart_stat_t *stat = Drv_Uart_Lookup(huart, &buf, &len);

    if (stat == NULL) {
        return;
    }
    stat->err_cnt++;
    /* 阻塞型错误时 HAL 已中止接收；非阻塞型时接收仍在进行，不重复启动 */
    if (huart->RxState == HAL_UART_STATE_READY) {
        Drv_Uart_Rx_Start(huart);
    }
}

/* rxData Handler [Weak] functions -------------------------------------------*/
/**
 * @brief  [__WEAK] UART5 接收处理，由 config_uart.c 实现
 */
__weak void UART5_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
    (void)rxBuf;
    (void)len;
}

/**
 * @brief  [__WEAK] USART1 接收处理，由 config_uart.c 实现
 */
__weak void USART1_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
    (void)rxBuf;
    (void)len;
}

/**
 * @brief  [__WEAK] UART8 接收处理，由 config_uart.c 实现
 */
__weak void UART8_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
    (void)rxBuf;
    (void)len;
}

/**
 * @brief  [__WEAK] USART10 接收处理，由 config_uart.c 实现
 */
__weak void USART10_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
    (void)rxBuf;
    (void)len;
}
