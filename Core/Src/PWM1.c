#include "stm32f1xx_hal.h"                  // Device header

static TIM_HandleTypeDef htim;

void PWM1_Init(void)
{
	/*开启时钟*/
	__HAL_RCC_TIM2_CLK_ENABLE();			//开启TIM2的时钟
	__HAL_RCC_GPIOA_CLK_ENABLE();			//开启GPIOA的时钟

	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure = {0};
	GPIO_InitStructure.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStructure.Pin = GPIO_PIN_0 | GPIO_PIN_1;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStructure);							//将PA1引脚初始化为复用推挽输出

	htim.Instance = TIM2;
	htim.Init.Prescaler = 72 - 1;
	htim.Init.Period = 20000 - 1;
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

}

void PWM1_SetCompare1(uint16_t Compare)
{
	__HAL_TIM_SET_COMPARE(&htim, TIM_CHANNEL_1, Compare);		//设置CCR2的值
}
void PWM1_SetCompare2(uint16_t Compare)
{
	__HAL_TIM_SET_COMPARE(&htim, TIM_CHANNEL_2, Compare);		//设置CCR2的值
}
/*
 * PWM1.c
 *
 *      Author: lenovo
 */


