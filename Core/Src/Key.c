#include "stm32f1xx_hal.h"                  // Device header
#include "Delay.h"

void Key_Init(void)
{
	/*开启时钟*/
	__HAL_RCC_GPIOB_CLK_ENABLE();		//开启GPIOB的时钟
	__HAL_RCC_GPIOA_CLK_ENABLE();		//开启GPIOA的时钟

	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure = {0};
	GPIO_InitStructure.Mode = GPIO_MODE_INPUT;
	GPIO_InitStructure.Pull = GPIO_PULLUP;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;

	/* GPIOA：PA10、PA11 上拉输入（注意：HAL 里宏名统一是 GPIO_PIN_x，不带端口名） */
	GPIO_InitStructure.Pin = GPIO_PIN_10 | GPIO_PIN_11;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* GPIOB：PB5 上拉输入 */
	GPIO_InitStructure.Pin = GPIO_PIN_5;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/* PA11 and PA10 are the confirmed control keys; PB5 must not mask a stop. */
uint8_t Key_ControlPressed(void)
{
    return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11) == GPIO_PIN_RESET ||
            HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET);
}

/* 非阻塞按键扫描：只在按键"按下的那一瞬间"返回一次键码，绝不死等松手。
   原因：原实现用 while(引脚==0) 死等松手，若某个按键引脚被外设长期拉低
   （如 PA10 接了串口/视觉），程序会永久卡死在这里，主循环后面的循迹全不执行。
   改为边沿检测 + 状态锁存 + 200ms 防重复间隔（消抖）：
   - 锁存保证按住不放只触发一次；松手后下次按下才再触发；
   - 200ms 间隔过滤机械抖动，避免一次按压被识别成多次导致翻转偶数次(关不掉)。 */
uint8_t Key_GetNum(void)
{
	static uint8_t key1_lock = 0, key2_lock = 0, key3_lock = 0;  /* 按下状态锁存 */
	static uint32_t last_key_tick = 0;                          /* 上次触发时刻(消抖) */
	uint8_t KeyNum = 0;		//定义变量，默认键码值为0
	uint32_t now = HAL_GetTick();

	/* 距上次有效按键不足 200ms，一律不响应（消抖 + 防连按） */
	if (now - last_key_tick < 200) return 0;

	/* KEY1: PA11 */
	if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11) == 0)
	{
		if (!key1_lock) { KeyNum = 1; key1_lock = 1; last_key_tick = now; }
	}
	else key1_lock = 0;                                  /* 松手：解锁 */

	/* KEY2: PB5 */
	if (KeyNum == 0 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == 0)
	{
		if (!key2_lock) { KeyNum = 2; key2_lock = 1; last_key_tick = now; }
	}
	else if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) != 0) key2_lock = 0;

	/* KEY3: PA10 */
	if (KeyNum == 0 && HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == 0)
	{
		if (!key3_lock) { KeyNum = 1; key3_lock = 1; last_key_tick = now; }
	}
	else if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) != 0) key3_lock = 0;

	return KeyNum;			//返回键码值，如果没有按键按下，所有if都不成立，则键码为默认值0
}
/*
 * Key.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


