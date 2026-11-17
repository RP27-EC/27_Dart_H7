/**
 ******************************************************************************
 * @file    drv_uart.h
 * @author  RobotPilots 镖架电控
 * @brief   妙板 UART 驱动：DMA 空闲接收与回调分发
 * @version V1.1
 * @date    2026-11-17
 ******************************************************************************
 * @attention
 *  1. 串口分配(2026-11-17 起，接 24 针扩展 IO)：
 *     UART5   PD2 RX            DBUS 遥控，100 kbps 9E2(MX 配置)
 *     USART1  PA9 TX / PA10 RX  裁判系统，115200 8N1(3 针口)
 *     UART7   PE8 TX            RP_Log 外置 TF 日志板，只发不收(4 针 GH 口)
 *     UART8   PE1 TX / PE0 RX   2.4G DL20(扩展 IO 17/15 脚)，仅测试
 *     USART10 PE3 TX / PE2 RX   串口屏，115200 8N1(4 针 GH 口)
 *     UART9   PD15 / PD14       扩展板备用口，不初始化
 *     凡外部信号进主控的 RX 均为耐 5V 引脚；PE7(TT)不接、不启动接收。
 *  2. 接收用 HAL_UARTEx_ReceiveToIdle_DMA(DMA 普通模式)，空闲或缓冲满
 *     时进入 HAL_UARTEx_RxEventCallback，分发后立即重启接收；关闭 DMA
 *     半传输中断，避免一帧被切成两段。
 *  3. 缓冲区随全部 RW/ZI 放在 AXI SRAM(见 DM-MC02.sct)，DMA 可访问；
 *     D-Cache 关闭，无需 Cache 维护。
 *  4. WARNING: 模板 MX_DMA_Init 把 DMA1_Stream3~7、DMA2_Stream0~4 优先级设为 0，高于
 *     FreeRTOS 可屏蔽上限 5。缓冲满时回调在该 DMA 中断里执行，因此
 *     xxx_rxDataHandler 内不得调用任何 FreeRTOS API。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_UART_H
#define __DRV_UART_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported macro ------------------------------------------------------------*/
#define UART5_RX_BUF_LEN     (36U)    /* DBUS 帧 18 B 的 2 倍 */
#define USART1_RX_BUF_LEN    (128U)   /* 裁判单次最大接收 */
#define UART8_RX_BUF_LEN     (128U)   /* 2.4G 单次最大接收 */
#define USART10_RX_BUF_LEN   (128U)   /* 串口屏单次最大接收 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 接收统计(只增不减，供 MemRW3/Ozone 观察)
 */
typedef struct {
    uint32_t rx_event;     /* 进入接收回调次数 */
    uint32_t rx_bytes;     /* 累计接收字节数 */
    uint32_t err_cnt;      /* 错误回调次数 */
    uint32_t restart_fail; /* 重启接收失败次数 */
} drv_uart_stat_t;

/* Exported variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart8;
extern UART_HandleTypeDef huart10;
extern volatile drv_uart_stat_t g_uart5_stat;
extern volatile drv_uart_stat_t g_usart1_stat;
extern volatile drv_uart_stat_t g_uart8_stat;
extern volatile drv_uart_stat_t g_usart10_stat;

/* Exported functions --------------------------------------------------------*/
void DRV_UART_Init(void);
void UART5_rxDataHandler(uint8_t *rxBuf, uint16_t len);
void USART1_rxDataHandler(uint8_t *rxBuf, uint16_t len);
void UART8_rxDataHandler(uint8_t *rxBuf, uint16_t len);
void USART10_rxDataHandler(uint8_t *rxBuf, uint16_t len);

#endif /* __DRV_UART_H */
