/**
 ******************************************************************************
 * @file    drv_can.c
 * @author  RobotPilots 镖架电控
 * @brief   FDCAN 驱动(经典 CAN 帧)实现
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  1. 过滤器：标准帧 0x201~0x20B 进 FIFO0，其余标准帧/扩展帧/远程帧拒收。
 *  2. 接收中断里一次取空 FIFO0，只做拷贝并调用协议层回调，不做控制计算。
 *  3. Bus-Off 时硬件置 INIT 停止收发；回调里计数并清 INIT 重新接入总线。
 *  4. 发送失败(发送 FIFO 满或 HAL 报错)只计数并返回 HAL_ERROR，
 *     由上层离线判定负责停机，驱动不重试、不阻塞。
 *  5. 启动失败时把出错步骤记在 init_err，上层据此报 FAULT_CAN_INIT；
 *     不重试，避免与 FDCAN 初始化状态机冲突。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_can.h"

/* Private macro -------------------------------------------------------------*/
#define DRV_CAN_FILTER_ID_LOW    (0x201U)  /* 电调反馈 ID 下限 */
#define DRV_CAN_FILTER_ID_HIGH   (0x20BU)  /* 电调反馈 ID 上限 */

/* Exported variables --------------------------------------------------------*/
volatile drv_can_stat_t g_can1_stat;   /* FDCAN1 收发统计 */
volatile drv_can_stat_t g_can2_stat;   /* FDCAN2 收发统计 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  按句柄取统计结构
 * @param  hcan FDCAN 句柄
 * @retval 统计结构指针，未知句柄返回 NULL
 */
static volatile drv_can_stat_t *Drv_Can_Stat(const FDCAN_HandleTypeDef *hcan)
{
    if (hcan == &hfdcan1) {
        return &g_can1_stat;
    }
    if (hcan == &hfdcan2) {
        return &g_can2_stat;
    }
    return NULL;
}

/**
 * @brief  配置单路 FDCAN 的过滤器、通知并启动
 * @param  hcan FDCAN 句柄
 * @retval 0 成功；否则为第一个失败的步骤：1 过滤器、2 全局过滤、
 *         3 接收通知、4 Bus-Off 通知、5 启动
 */
static uint32_t Drv_Can_Start_One(FDCAN_HandleTypeDef *hcan)
{
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = DRV_CAN_FILTER_ID_LOW;
    filter.FilterID2    = DRV_CAN_FILTER_ID_HIGH;
    if (HAL_FDCAN_ConfigFilter(hcan, &filter) != HAL_OK) {
        return 1U;
    }

    /* 不匹配的标准帧、扩展帧、远程帧全部拒收 */
    if (HAL_FDCAN_ConfigGlobalFilter(hcan, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return 2U;
    }
    if (HAL_FDCAN_ActivateNotification(hcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK) {
        return 3U;
    }
    if (HAL_FDCAN_ActivateNotification(hcan, FDCAN_IT_BUS_OFF, 0U) != HAL_OK) {
        return 4U;
    }
    if (HAL_FDCAN_Start(hcan) != HAL_OK) {
        return 5U;
    }
    return 0U;
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  启动 FDCAN1/FDCAN2(MX_FDCANx_Init 之后、Dart_Motor_Init 之后调用)
 * @param  无
 * @retval 无
 */
void CAN_Filter_Init(void)
{
    g_can1_stat.init_err = Drv_Can_Start_One(&hfdcan1);
    g_can2_stat.init_err = Drv_Can_Start_One(&hfdcan2);
}

/**
 * @brief  FDCAN1、FDCAN2 是否都启动成功
 */
bool CAN_Init_Ok(void)
{
    return (g_can1_stat.init_err == 0U) && (g_can2_stat.init_err == 0U);
}

/**
 * @brief  发送一帧经典 CAN 标准数据帧(8 字节)
 * @param  hcan  FDCAN 句柄
 * @param  stdId 标准帧 ID
 * @param  dat   8 字节数据
 * @retval HAL_OK 已进入发送 FIFO；HAL_ERROR 句柄无效、FIFO 满或 HAL 报错
 * @note   进入 FIFO 不代表电调已收到并执行
 */
HAL_StatusTypeDef CAN_SendData(CAN_HandleTypeDef *hcan, uint32_t stdId, uint8_t *dat)
{
    FDCAN_TxHeaderTypeDef header;
    volatile drv_can_stat_t *stat = Drv_Can_Stat(hcan);

    if ((stat == NULL) || (dat == NULL)) {
        return HAL_ERROR;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(hcan) == 0U) {
        stat->tx_fail++;
        return HAL_ERROR;
    }

    header.Identifier          = stdId;
    header.IdType              = FDCAN_STANDARD_ID;
    header.TxFrameType         = FDCAN_DATA_FRAME;
    header.DataLength          = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch       = FDCAN_BRS_OFF;
    header.FDFormat            = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    header.MessageMarker       = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(hcan, &header, dat) != HAL_OK) {
        stat->tx_fail++;
        return HAL_ERROR;
    }
    stat->tx_ok++;
    return HAL_OK;
}

/* HAL callbacks -------------------------------------------------------------*/
/**
 * @brief  FIFO0 新消息回调：取空 FIFO0 并分发到协议层
 * @param  hfdcan     FDCAN 句柄
 * @param  RxFifo0ITs 触发的 FIFO0 中断标志
 * @retval 无
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[8];
    volatile drv_can_stat_t *stat = Drv_Can_Stat(hfdcan);

    if (((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) || (stat == NULL)) {
        return;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
            break;
        }
        /* 只处理 8 字节标准数据帧，与 C 板 bxCAN 版本一致 */
        if ((header.IdType != FDCAN_STANDARD_ID) ||
            (header.RxFrameType != FDCAN_DATA_FRAME) ||
            (header.DataLength != FDCAN_DLC_BYTES_8)) {
            continue;
        }
        stat->rx_cnt++;
        if (hfdcan == &hfdcan1) {
            CAN1_rxDataHandler(header.Identifier, data);
        } else {
            CAN2_rxDataHandler(header.Identifier, data);
        }
    }
}

/**
 * @brief  错误状态回调：Bus-Off 后计数并重新接入总线
 * @param  hfdcan          FDCAN 句柄
 * @param  ErrorStatusITs  触发的错误状态中断标志
 * @retval 无
 * @note   Bus-Off 时硬件自动置 CCCR.INIT；清零后控制器需检测到
 *         129 次 11 个隐性位才恢复收发，期间电机会因心跳超时判离线。
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    volatile drv_can_stat_t *stat = Drv_Can_Stat(hfdcan);

    if (((ErrorStatusITs & FDCAN_IT_BUS_OFF) == 0U) || (stat == NULL)) {
        return;
    }
    stat->bus_off++;
    CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
}

/* rxData Handler [Weak] functions -------------------------------------------*/
/**
 * @brief  [__WEAK] FDCAN1 接收处理，由协议层 can_protocol.c 实现
 */
__weak void CAN1_rxDataHandler(uint32_t canId, uint8_t *rxBuf)
{
    (void)canId;
    (void)rxBuf;
}

/**
 * @brief  [__WEAK] FDCAN2 接收处理，由协议层 can_protocol.c 实现
 */
__weak void CAN2_rxDataHandler(uint32_t canId, uint8_t *rxBuf)
{
    (void)canId;
    (void)rxBuf;
}
