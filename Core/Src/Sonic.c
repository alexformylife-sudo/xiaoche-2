#include "stm32f1xx_hal.h"                  // Device header
#include "Sonic.h"
#include "Delay.h"
#include "motor.h"                          // sonic_road() 用到 Motor_SetSpeed1/2

/**
  * 本文件：双路超声波测距（HC-SR04），用 TIM4 做 1MHz 计时基准 + GPIO 轮询回波
  *
  * 硬件接线（根据你的要求）：
  *   第1路：Trig = PB3 ，Echo = PB8
  *   第2路：Trig = PA15，Echo = PB9
  * 注意：PB3 / PA15 是 JTAG 调试脚，必须关闭 JTAG 才能当普通 GPIO 用，
  *       初始化里已调用 __HAL_AFIO_REMAP_SWJ_NOJTAG() 释放（SWD 下载仍可用）。
  *
  * 测距原理（大白话）：
  *   1) Trig 发一个 10us 的高电平脉冲，告诉模块"测一次"；
  *   2) 模块发出超声波，Echo 脚会拉高，直到回波返回才拉低；
  *   3) Echo 高电平持续的时间 × 声速 ÷ 2 = 距离（÷2 是因为声音走了来回）。
  *   4) TIM4 配成 1MHz，数 1 个 = 1us，所以：距离(cm) = 计数 × 0.017
  */


static TIM_HandleTypeDef htim4;     // TIM4：1MHz 自由计数器

/**
  * 函    数：超声波初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：TIM4 挂在 APB1，其定时器时钟为 72MHz。
  *           预分频 72-1 → 1MHz（每 1 个计数 = 1us）；重装载 65535 取满量程。
  */
void Sonic_Init(void)
{
	/*开启时钟*/
	__HAL_RCC_TIM4_CLK_ENABLE();		//开启TIM4时钟
	__HAL_RCC_GPIOA_CLK_ENABLE();		//开启GPIOA时钟（PA15 Trig2）
	__HAL_RCC_GPIOB_CLK_ENABLE();		//开启GPIOB时钟（PB3 Trig1 / PB8 PB9 Echo）
	__HAL_RCC_AFIO_CLK_ENABLE();		//开启AFIO时钟（关闭JTAG要用）

	/*释放PB3、PA15：关闭JTAG，保留SWD（下载调试不受影响）*/
	__HAL_AFIO_REMAP_SWJ_NOJTAG();

	GPIO_InitTypeDef GPIO_InitStructure = {0};

	/*Trig脚：PB3、PA15 推挽输出，先拉低*/
	HAL_GPIO_WritePin(SONIC1_TRIG_PORT, SONIC1_TRIG_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(SONIC2_TRIG_PORT, SONIC2_TRIG_PIN, GPIO_PIN_RESET);
	GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
	GPIO_InitStructure.Pin = SONIC1_TRIG_PIN;
	HAL_GPIO_Init(SONIC1_TRIG_PORT, &GPIO_InitStructure);
	GPIO_InitStructure.Pin = SONIC2_TRIG_PIN;
	HAL_GPIO_Init(SONIC2_TRIG_PORT, &GPIO_InitStructure);

	/*Echo脚：PB8、PB9 输入，下拉（没回波时为低电平）*/
	GPIO_InitStructure.Mode = GPIO_MODE_INPUT;
	GPIO_InitStructure.Pull = GPIO_PULLDOWN;
	GPIO_InitStructure.Pin = SONIC1_ECHO_PIN | SONIC2_ECHO_PIN;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStructure);

	/*TIM4时基：72MHz / 72 = 1MHz，每计数1us，周期约65.5ms（足够测4米）*/
	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 72 - 1;
	htim4.Init.Period = 65535;
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	HAL_TIM_Base_Init(&htim4);
	HAL_TIM_Base_Start(&htim4);			//启动自由计数
}

/**
  * 函    数：测一路超声波的距离
  * 参    数：trig_port/pin → 触发脚；echo_port/pin → 回波脚
  * 返 回 值：距离（cm）；超时返回 SONIC_TIMEOUT_CM
  */
static float Sonic_Measure(GPIO_TypeDef *trig_port, uint16_t trig_pin,
                            GPIO_TypeDef *echo_port, uint16_t echo_pin)
{
	uint32_t tick;
	uint16_t t0, t1;

	/*1) 发 10us 触发脉冲*/
	HAL_GPIO_WritePin(trig_port, trig_pin, GPIO_PIN_RESET);
	Delay_us(2);
	HAL_GPIO_WritePin(trig_port, trig_pin, GPIO_PIN_SET);
	Delay_us(10);
	HAL_GPIO_WritePin(trig_port, trig_pin, GPIO_PIN_RESET);

	/*2) 等 Echo 由低变高（回波开始），超时30ms视为无回波*/
	tick = HAL_GetTick();
	while (HAL_GPIO_ReadPin(echo_port, echo_pin) == GPIO_PIN_RESET)
	{
		if (Motor_PollOperatorStop() != 0U || HAL_GetTick() - tick > 30) return SONIC_TIMEOUT_CM;
	}
	t0 = __HAL_TIM_GET_COUNTER(&htim4);		//记录回波开始时刻

	/*3) 等 Echo 由高变低（回波结束），超时30ms*/
	tick = HAL_GetTick();
	while (HAL_GPIO_ReadPin(echo_port, echo_pin) == GPIO_PIN_SET)
	{
		if (Motor_PollOperatorStop() != 0U || HAL_GetTick() - tick > 30) return SONIC_TIMEOUT_CM;
	}
	t1 = __HAL_TIM_GET_COUNTER(&htim4);		//记录回波结束时刻

	/*4) 高电平持续时间 × 0.017 = 距离(cm)，用uint16_t差值自动处理计数回绕*/
	return (float)(uint16_t)(t1 - t0) * 0.017f;
}

/**
  * 函    数：第1路测距（Trig=PB3, Echo=PB8）
  * 返 回 值：距离（cm）
  */
float Sonic_GetValue1(void)
{
	return Sonic_Measure(SONIC1_TRIG_PORT, SONIC1_TRIG_PIN, SONIC1_ECHO_PORT, SONIC1_ECHO_PIN);
}

/**
  * 函    数：第2路测距（Trig=PA15, Echo=PB9）
  * 返 回 值：距离（cm）
  */
float Sonic_GetValue2(void)
{
	return Sonic_Measure(SONIC2_TRIG_PORT, SONIC2_TRIG_PIN, SONIC2_ECHO_PORT, SONIC2_ECHO_PIN);
}



uint8_t sonic_road(void)
{
    float distance;
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return 0U;
    distance = Sonic_GetValue1(); /* one measurement per decision */
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return 0U;
    if (distance <= 0.0f || distance == SONIC_TIMEOUT_CM) {
        /* No verified safe wall-following fallback; stop rather than steering blind. */
        Motor_LatchStop(MOTOR_STOP_ULTRASONIC);
        return 0U;
    }
    if (distance <= 5.0f) {
        Motor_SetSpeed1(15);
        Motor_SetSpeed2(0);
        Delay_ms(300);
    } else if (distance >= 10.0f) {
        Motor_SetSpeed1(0);
        Motor_SetSpeed2(15);
        Delay_ms(300);
    } else {
        Motor_SetSpeed1(20);
        Motor_SetSpeed2(20);
    }
    return Motor_GetStopReason() == MOTOR_STOP_NONE;
}
/*
 * Sonic.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


