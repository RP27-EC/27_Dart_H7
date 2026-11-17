/**
 ******************************************************************************
 * @file    drv_pwm.c
 * @author  RobotPilots 镖架电控
 * @brief   妙板四路舵机 PWM 驱动(TIM1 + TIM2)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  1. 启动时比较值为 0(无脉冲)，由 servo 层在初始化时写入初始脉宽。
 *  2. TIM1 是高级定时器，HAL_TIM_PWM_Start 会置 BDTR.MOE 打开主输出。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_pwm.h"

/* Private macro -------------------------------------------------------------*/
#define PWM_SERVO_COUNT_HZ    (1000000U)  /* 计数频率，1 计数=1µs */

/* Private typedef -----------------------------------------------------------*/
/**
 * @brief 逻辑通道到定时器通道的映射
 */
typedef struct {
    TIM_HandleTypeDef *htim;   /* 定时器句柄 */
    uint32_t           channel;/* HAL 通道号 */
} pwm_servo_map_t;

/* Private variables ---------------------------------------------------------*/
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

static const pwm_servo_map_t s_pwm_map[PWM_SERVO_CH_NUM] = {
    [PWM_SERVO_CH1] = { &htim1, TIM_CHANNEL_1 },
    [PWM_SERVO_CH2] = { &htim1, TIM_CHANNEL_3 },
    [PWM_SERVO_CH3] = { &htim2, TIM_CHANNEL_1 },
    [PWM_SERVO_CH4] = { &htim2, TIM_CHANNEL_3 },
};

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  按实际定时器时钟把 PSC 设为 1 MHz 计数
 * @param  htim 定时器句柄
 * @retval 无
 */
static void Drv_Pwm_Set_1MHz(TIM_HandleTypeDef *htim)
{
    uint32_t clk = DRV_Tim_Get_Clock(htim->Instance);

    if (clk < PWM_SERVO_COUNT_HZ) {
        return;   /* 时钟异常时保留 tim.c 初值 */
    }
    __HAL_TIM_SET_PRESCALER(htim, (clk / PWM_SERVO_COUNT_HZ) - 1U);
    /* 产生更新事件，让新 PSC 立即生效 */
    htim->Instance->EGR = TIM_EGR_UG;
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  计算定时器内核时钟
 * @param  instance TIMx 外设地址
 * @retval 定时器时钟 Hz
 * @note   RCC_CFGR.TIMPRE=0：APB 分频为 1 时等于 PCLK，否则为 2×PCLK；
 *         TIMPRE=1：分频 ≤2 时等于 HCLK，否则为 4×PCLK。
 *         TIM1/8/15/16/17 在 APB2，其余通用定时器在 APB1。
 */
uint32_t DRV_Tim_Get_Clock(const TIM_TypeDef *instance)
{
    RCC_ClkInitTypeDef clk_cfg;
    uint32_t flash_latency;
    uint32_t pclk;
    uint32_t div_is_1;
    uint32_t div_le_2;

    HAL_RCC_GetClockConfig(&clk_cfg, &flash_latency);
    if ((instance == TIM1) || (instance == TIM8) || (instance == TIM15) ||
        (instance == TIM16) || (instance == TIM17)) {
        pclk = HAL_RCC_GetPCLK2Freq();
        div_is_1 = (clk_cfg.APB2CLKDivider == RCC_APB2_DIV1) ? 1U : 0U;
        div_le_2 = (div_is_1 || (clk_cfg.APB2CLKDivider == RCC_APB2_DIV2)) ? 1U : 0U;
    } else {
        pclk = HAL_RCC_GetPCLK1Freq();
        div_is_1 = (clk_cfg.APB1CLKDivider == RCC_APB1_DIV1) ? 1U : 0U;
        div_le_2 = (div_is_1 || (clk_cfg.APB1CLKDivider == RCC_APB1_DIV2)) ? 1U : 0U;
    }

    if ((RCC->CFGR & RCC_CFGR_TIMPRE) == 0U) {
        return (div_is_1 != 0U) ? pclk : (2U * pclk);
    }
    return (div_le_2 != 0U) ? HAL_RCC_GetHCLKFreq() : (4U * pclk);
}

/**
 * @brief  重算 PSC 并启动四路舵机 PWM 输出
 * @param  无
 * @retval 无
 * @note   在 MX_TIM1_Init / MX_TIM2_Init 之后、调度器启动之前调用一次
 */
void PWM_Servo_Init(void)
{
    uint8_t ch_index;

    Drv_Pwm_Set_1MHz(&htim1);
    Drv_Pwm_Set_1MHz(&htim2);
    for (ch_index = 0U; ch_index < (uint8_t)PWM_SERVO_CH_NUM; ch_index++) {
        __HAL_TIM_SET_COMPARE(s_pwm_map[ch_index].htim, s_pwm_map[ch_index].channel, 0U);
        (void)HAL_TIM_PWM_Start(s_pwm_map[ch_index].htim, s_pwm_map[ch_index].channel);
    }
}

/**
 * @brief  写入一路舵机脉宽
 * @param  ch       通道编号
 * @param  pulse_us 高电平宽度，单位 µs(1 计数 = 1µs)
 * @retval 无
 */
void PWM_Servo_Set_Pulse(pwm_servo_ch_e ch, uint16_t pulse_us)
{
    if (ch >= PWM_SERVO_CH_NUM) {
        return;
    }
    __HAL_TIM_SET_COMPARE(s_pwm_map[ch].htim, s_pwm_map[ch].channel, pulse_us);
}
