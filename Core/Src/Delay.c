/*
 * Delay.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */

#include "stm32f1xx_hal.h"
#include "Delay.h"
#include "motor.h"

/**
* @brief  微秒级延时
* @param  xus 延时时长，范围：0~233015
* @retval 无
*/
void Delay_us(uint32_t xus)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	uint32_t start = DWT->CYCCNT;
	uint32_t cycles = (SystemCoreClock / 1000000U) * xus;
	while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}

/**
* @brief  毫秒级延时
* @param  xms 延时时长，范围：0~4294967295
* @retval 无
*/
void Delay_ms(uint32_t xms)
{
	while(xms--)
	{
		if (Motor_PollOperatorStop() != 0U) return;
		Delay_us(1000);
	}
}

/**
* @brief  秒级延时
* @param  xs 延时时长，范围：0~4294967295
* @retval 无
*/
void Delay_s(uint32_t xs)
{
	while(xs--)
	{
		if (Motor_PollOperatorStop() != 0U) return;
		Delay_ms(1000);
	}
}
