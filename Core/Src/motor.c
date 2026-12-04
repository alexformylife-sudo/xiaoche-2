#include "stm32f1xx_hal.h"
#include <stdlib.h>

/* ---- 引脚定义（按实际接线修改） ---- */

/* 注意：HAL 宏名统一是 GPIO_PIN_x（不带端口名），端口见右侧注释 */
#define MOTOR_L_IN1_PIN     GPIO_PIN_0    /* 左电机方向1，PB0 */
#define MOTOR_L_IN2_PIN     GPIO_PIN_1    /* 左电机方向2，PB1 */

#define MOTOR_R_IN1_PIN     GPIO_PIN_7    /* 右电机方向1，PA7 */
#define MOTOR_R_IN2_PIN     GPIO_PIN_6    /* 右电机方向2，PA6 */

/* ---- PWM 周期（TIM1 ARR），占空比范围 0~MOTOR_PWM_MAX ---- */
#define MOTOR_PWM_MAX       100

#include "PWM2.h"

/* 供 OLED 显示：记录两轮最新速度（有符号，-100~100） */
int8_t g_speed1 = 0;
int8_t g_speed2 = 0;

/*
 * Motor.c —— 直流电机驱动（TB6612）
 *
 * 左电机：方向脚 PB0(AIN1) / PB1(AIN2)，速度由 TIM1_CH1(PA8) 给 PWM
 * 右电机：方向脚 PB6(BIN2) / PB7(BIN1)，速度由 TIM1_CH2(PA9) 给 PWM
 * 速度范围：-100~100，负数表示反转
 * 底层 PWM 由 PWM2.c（TIM1）提供
 */

void Motor_Init(void)
{
	/*开启GPIOB时钟*/
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*方向脚：PB0/PB1/PB6/PB7 推挽输出*/
	GPIO_InitTypeDef GPIO_InitStructure = {0};
	GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStructure.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStructure);

	PWM2_Init();		/*初始化电机底层PWM（TIM1 CH1/CH2）*/
}

/**
  * @brief  设置左电机速度
  * @param  Speed -100~100，正数正转、负数反转、0停止
  */
void Motor_SetSpeed1(int8_t Speed)
{
	g_speed1 = Speed;
	if (Speed >= 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
		PWM2_SetCompare1((uint16_t)Speed);
	}
	else
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
		PWM2_SetCompare1((uint16_t)(-Speed));
	}
}

/**
  * @brief  设置右电机速度
  * @param  Speed -100~100，正数正转、负数反转、0停止
  */
void Motor_SetSpeed2(int8_t Speed)
{
	g_speed2 = Speed;
	if (Speed >= 0)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
		PWM2_SetCompare2((uint16_t)Speed);
	}
	else
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
		PWM2_SetCompare2((uint16_t)(-Speed));
	}
}

/**
  * @brief  两电机停止（PWM归零）
  */
void Motor_Stop(void)
{
	g_speed1 = 0;
	g_speed2 = 0;
	PWM2_SetCompare1(0);
	PWM2_SetCompare2(0);
}

/*
 * Motor.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


