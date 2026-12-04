#include "stm32f1xx_hal.h"                  // Device header
#include "Irtracking.h"
#include "Delay.h"
#include "motor.h"

extern uint8_t road;   //判断在第几路段，定义在 main.c，此处只引用

void Irtracking_Init(void)
{
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();	//开启GPIO内部时钟（PC13/14/15 循迹脚要用到 GPIOC）

	GPIO_InitTypeDef GPIO_InitStructure = {0};
	GPIO_InitStructure.Mode = GPIO_MODE_INPUT;
	GPIO_InitStructure.Pull = GPIO_PULLUP;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;

	GPIO_InitStructure.Pin =GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 ;
	HAL_GPIO_Init(GPIOA,&GPIO_InitStructure);					//GPIO初始化

	GPIO_InitStructure.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
	HAL_GPIO_Init(GPIOC,&GPIO_InitStructure);
}


/*
 * 统一读取循迹探头，并把结果归一化成上层熟悉的语义：
 *   0 = 压线（有效），1 = 未压线
 *
 * 这样 main.c 里所有 "== 0 / == 1" 的判断完全不用改。
 * 黑线触发时模块压黑线输出 0，白线触发时模块压白线输出 1，
 * 由 TRACK_ACTIVE_WHITE 宏决定是否需要取反。
 */
static uint8_t Track_Get(GPIO_TypeDef *port, uint16_t pin)
{
	uint8_t level = HAL_GPIO_ReadPin(port, pin);

#if TRACK_ACTIVE_WHITE
	/* 白线触发：压白线为高电平 -> 归一化返回 0 */
	return (level == GPIO_PIN_SET) ? 0u : 1u;
#else
	/* 黑线触发：压黑线为低电平 -> 原样返回 */
	return level;
#endif
}

uint8_t Left_Irtracking_Get1(void)
{
	return Track_Get(GPIOC, GPIO_PIN_15);
}

uint8_t Right_Irtracking_Get1(void)
{
	return Track_Get(GPIOA, GPIO_PIN_5);
}

uint8_t Left_Irtracking_Get2(void)
{
	return Track_Get(GPIOC, GPIO_PIN_14);
}

uint8_t Right_Irtracking_Get2(void)
{
	return Track_Get(GPIOA, GPIO_PIN_6);
}

uint8_t Left_Irtracking_Get3(void)
{
	return Track_Get(GPIOC, GPIO_PIN_13);
}

uint8_t Right_Irtracking_Get3(void)
{
	return Track_Get(GPIOA, GPIO_PIN_7);
}

uint8_t Mid_Irtracking_Get0(void)
{
	return Track_Get(GPIOA, GPIO_PIN_4);
}
void running(void)//基础运动：加权偏差 + 保底给速度
{
	int16_t err_sum = 0;   /* 偏差累加：左探头为负、右探头为正 */
	uint8_t  cnt = 0;      /* 压线探头数量 */
	int16_t  left, right;
	int16_t  base = 17;

	/* 先读一次七路探头，避免多次读取期间状态抖动 */
	uint8_t l3 = Left_Irtracking_Get3();
	uint8_t l2 = Left_Irtracking_Get2();
	uint8_t l1 = Left_Irtracking_Get1();
	uint8_t mid = Mid_Irtracking_Get0();
	uint8_t r1 = Right_Irtracking_Get1();
	uint8_t r2 = Right_Irtracking_Get2();
	uint8_t r3 = Right_Irtracking_Get3();

	/* 扫到全白(出轨)：延时确认后倒车；第六段超声波区继续直行 */
	if(l3 == 1 && l2 == 1 && l1 == 1 && mid == 1 && r1 == 1 && r2 == 1 && r3 == 1)
	{
		/* 2026-11-28：200ms→400ms，熬过急弯瞬间的全白丢线，避免弯中误倒车 */
		Delay_ms(400);
		if(Left_Irtracking_Get3() == 1 && Left_Irtracking_Get2() == 1 && Left_Irtracking_Get1() == 1 &&
		   Mid_Irtracking_Get0() == 1 && Right_Irtracking_Get1() == 1 && Right_Irtracking_Get2() == 1 &&
		   Right_Irtracking_Get3() == 1)
		{
			if(road == 5)
			{
				Motor_SetSpeed1(10);
				Motor_SetSpeed2(10);
			}
			else
			{
				/* 2026-11-28：倒车 100ms→50ms，减少弯中倒车把车甩出赛道 */
				Motor_SetSpeed1(-10);
				Motor_SetSpeed2(-10);
				Delay_ms(50);
			}
		}
		return;
	}

	/* 加权偏差：只有压线(=0)的探头参与，中间探头权重为0 */
	if(l3 == 0) { err_sum -= 3; cnt++; }
	if(l2 == 0) { err_sum -= 2; cnt++; }
	if(l1 == 0) { err_sum -= 1; cnt++; }
	if(mid == 0) { cnt++; }
	if(r1 == 0) { err_sum += 1; cnt++; }
	if(r2 == 0) { err_sum += 2; cnt++; }
	if(r3 == 0) { err_sum += 3; cnt++; }

	/* 保底：只要看到黑线(cnt>0)就给速度，不再要求"四路全白" */
	if(cnt > 0)
	{
		int16_t err = err_sum;
		/* 2026-11-28：限幅 ±4→±6，保留外侧三路满偏的区分度，改善大角度弯转向 */
		if(err > 6)  err = 6;    /* 限幅，避免多路压线时修正过猛 */
		if(err < -6) err = -6;

		if(road == 2 || road == 3 || road == 5) base = 15;

		/* err<0 黑线在左 → 右轮快，左转追线；err>0 黑线在右 → 左轮快，右转追线 */
		/* 2026-11-28：修正系数 5→8，满偏时一正一反，急弯能掰过来 */
		left  = base + err * 6;
		right = base - err * 6;

		if(left  > 100) left  = 100;
		if(left  < -100) left = -100;
		if(right > 100) right = 100;
		if(right < -100) right = -100;

		Motor_SetSpeed1((int8_t)left);
		Motor_SetSpeed2((int8_t)right);
	}
	/* cnt==0 且非全白：理论上不会发生，保持上次速度 */
}
/*
 * Irtracking.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


