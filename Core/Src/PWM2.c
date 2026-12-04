#include "stm32f1xx_hal.h"                  // Device header

static TIM_HandleTypeDef htim;

void PWM2_Init(void)
{
	/*开启时钟*/
	__HAL_RCC_TIM1_CLK_ENABLE();			//TIM1挂在APB2总线，开启其时钟
	__HAL_RCC_GPIOA_CLK_ENABLE();			//开启GPIOA的时钟

	GPIO_InitTypeDef GPIO_InitStructure = {0};
	GPIO_InitStructure.Mode = GPIO_MODE_AF_PP;				//复用推挽输出
	GPIO_InitStructure.Pin = GPIO_PIN_8 | GPIO_PIN_9;		//TIM1_CH1，TIM_CH2
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStructure);

	htim.Instance = TIM1;
	htim.Init.Prescaler = 720 - 1;
	htim.Init.Period = 100 - 1;
	htim.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	HAL_TIM_PWM_Init(&htim);

	TIM_OC_InitTypeDef config = {0};
	config.OCMode = TIM_OCMODE_PWM1;
	config.OCPolarity = TIM_OCPOLARITY_HIGH;
	HAL_TIM_PWM_ConfigChannel(&htim, &config, TIM_CHANNEL_1);
	HAL_TIM_PWM_ConfigChannel(&htim, &config, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim, TIM_CHANNEL_2);

	/* TIM1 是高级定时器：必须置位 BDTR.MOE，PA8/PA9 才会真正输出 PWM */
	__HAL_TIM_MOE_ENABLE(&htim);
}

void PWM2_SetCompare1(uint16_t Compare)
{
	__HAL_TIM_SET_COMPARE(&htim, TIM_CHANNEL_1, Compare);		//设置TIM1的CCR1寄存器（通道1）
}

void PWM2_SetCompare2(uint16_t Compare)
{
	__HAL_TIM_SET_COMPARE(&htim, TIM_CHANNEL_2, Compare);		//设置TIM1的CCR2寄存器（通道2）
}
/*
 * PWM2.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


