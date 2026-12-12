/**
 ******************************************************************************
 * @file    drv_hx711.c
 * @author  RobotPilots 镖架电控
 * @brief   HX711 两线时序驱动(GPIO 软件时序，A 通道增益 128)
 * @version V0.1
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  时序依据 HX711 数据手册：SCK 高、低电平各 >= 0.2 us，高电平 <= 50 us；
 *  本驱动每个半周期取 1 us，读一次约 25 x 2 us = 50 us。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#include "drv_hx711.h"

/* Private macro -------------------------------------------------------------*/
#define HX711_HALF_PERIOD_US   (1u)    /* SCK 半周期 us */
#define HX711_PULSE_A128       (25u)   /* 24 位数据 + 1 个选通道 */

/* Private variables ---------------------------------------------------------*/
static uint32_t cycles_per_us;   /* DWT 每微秒周期数 */

/* Private functions ---------------------------------------------------------*/
static void hx711_delay_us(uint32_t us)
{
	uint32_t start = DWT->CYCCNT;
	uint32_t wait  = us * cycles_per_us;

	while ((DWT->CYCCNT - start) < wait)
	{
	}
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  打开 DWT 周期计数器作微秒延时(调度器启动前调用一次)
 * @note   Cortex-M7 的 DWT 需先写 LAR 解锁才能使能 CYCCNT。
 */
void HX711_DelayInit(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->LAR = 0xC5ACCE55u;
	DWT->CYCCNT = 0u;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	cycles_per_us = SystemCoreClock / 1000000u;
	if (cycles_per_us == 0u)
	{
		cycles_per_us = 1u;
	}
}

/**
 * @brief  配置一路 HX711 的引脚：SCK 推挽输出并拉低，DOUT 上拉输入
 * @note   SCK 保持低电平 HX711 才处于工作状态；DOUT 上拉使断线时
 *         读到高电平(未就绪)，由上层按超时判定断线。
 */
void HX711_Init(const hx711_hw_t *hw)
{
	GPIO_InitTypeDef init = {0};

	HAL_GPIO_WritePin(hw->sck_port, hw->sck_pin, GPIO_PIN_RESET);

	init.Pin   = hw->sck_pin;
	init.Mode  = GPIO_MODE_OUTPUT_PP;
	init.Pull  = GPIO_NOPULL;
	init.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(hw->sck_port, &init);

	init.Pin  = hw->dt_pin;
	init.Mode = GPIO_MODE_INPUT;
	init.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(hw->dt_port, &init);
}

/**
 * @brief  DOUT 为低表示有新数据可读
 */
uint8_t HX711_IsReady(const hx711_hw_t *hw)
{
	return (HAL_GPIO_ReadPin(hw->dt_port, hw->dt_pin) == GPIO_PIN_RESET) ? 1u : 0u;
}

/**
 * @brief  读一次 24 位补码，并选通下一次为 A 通道增益 128
 * @note   调用前必须确认 HX711_IsReady 为 1。每个脉冲的高电平期间关中断约 1.5 us。
 * @retval 符号扩展后的原始码，范围 HX711_RAW_MIN ~ HX711_RAW_MAX
 */
int32_t HX711_Read(const hx711_hw_t *hw)
{
	uint32_t value = 0u;
	uint32_t primask;
	uint32_t i;

	/* NOTE: 只在 SCK 高电平期间关中断：SCK 高 >60 us 芯片会掉电，
	 * 低电平没有上限，被中断打断只会拉长读取时间 */
	for (i = 0u; i < HX711_PULSE_A128; i++)
	{
		primask = __get_PRIMASK();
		__disable_irq();
		hw->sck_port->BSRR = hw->sck_pin;
		hx711_delay_us(HX711_HALF_PERIOD_US);
		if (i < 24u)
		{
			value <<= 1;
			if ((hw->dt_port->IDR & hw->dt_pin) != 0u)
			{
				value |= 1u;
			}
		}
		hw->sck_port->BSRR = (uint32_t)hw->sck_pin << 16;
		__set_PRIMASK(primask);
		hx711_delay_us(HX711_HALF_PERIOD_US);
	}

	/* 24 位补码符号扩展到 32 位 */
	if ((value & 0x800000u) != 0u)
	{
		value |= 0xFF000000u;
	}
	return (int32_t)value;
}
