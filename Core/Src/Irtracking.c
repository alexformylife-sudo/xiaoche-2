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

enum {
    LINE_NORMAL_BASE_PWM = 17,
    LINE_SLOW_BASE_PWM = 15,
    LINE_MAX_ERROR = 6,
    LINE_PWM_PER_ERROR = 6,
    LINE_MAX_PWM = 100
};

static int16_t clamp_symmetric(int16_t value, int16_t limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

LineFollowerProfile LineFollower_ProfileForRoad(uint8_t road_id)
{
    return (road_id == 2U || road_id == 3U || road_id == 5U)
        ? LINE_FOLLOW_PROFILE_SLOW : LINE_FOLLOW_PROFILE_NORMAL;
}

LineFollowerCommand LineFollower_Update(const IrTrackSnapshot *snapshot,
                                        LineFollowerProfile profile)
{
    LineFollowerCommand command = {0};
    const uint8_t l3_on = snapshot->l3 == 0U;
    const uint8_t l2_on = snapshot->l2 == 0U;
    const uint8_t l1_on = snapshot->l1 == 0U;
    const uint8_t mid_on = snapshot->mid == 0U;
    const uint8_t r1_on = snapshot->r1 == 0U;
    const uint8_t r2_on = snapshot->r2 == 0U;
    const uint8_t r3_on = snapshot->r3 == 0U;
    if (!(l3_on || l2_on || l1_on || mid_on || r1_on || r2_on || r3_on)) {
        return command;
    }

    const int16_t weighted_error = -3 * l3_on - 2 * l2_on - l1_on
                                     + r1_on + 2 * r2_on + 3 * r3_on;
    const int16_t correction_pwm = clamp_symmetric(weighted_error, LINE_MAX_ERROR)
                                  * LINE_PWM_PER_ERROR;
    const int16_t base_pwm = (profile == LINE_FOLLOW_PROFILE_SLOW)
        ? LINE_SLOW_BASE_PWM : LINE_NORMAL_BASE_PWM;

    /* 左侧压线为负偏差：左轮慢、右轮快，向左找线。 */
    command.left_pwm = (int8_t)clamp_symmetric(base_pwm + correction_pwm, LINE_MAX_PWM);
    command.right_pwm = (int8_t)clamp_symmetric(base_pwm - correction_pwm, LINE_MAX_PWM);
    command.valid = 1U;
    return command;
}

static IrTrackSnapshot Irtracking_ReadSnapshot(void)
{
    IrTrackSnapshot sample;
    /* 逐句取样，保留原始的实际读脚顺序。 */
    sample.l3 = Left_Irtracking_Get3();
    sample.l2 = Left_Irtracking_Get2();
    sample.l1 = Left_Irtracking_Get1();
    sample.mid = Mid_Irtracking_Get0();
    sample.r1 = Right_Irtracking_Get1();
    sample.r2 = Right_Irtracking_Get2();
    sample.r3 = Right_Irtracking_Get3();
    return sample;
}

void running(void)
{
    const IrTrackSnapshot sample = Irtracking_ReadSnapshot();

    /* 丢线策略还留在硬件适配层，因为它会等待、重采样并写电机。 */
    if(sample.l3 == 1 && sample.l2 == 1 && sample.l1 == 1 && sample.mid == 1 &&
       sample.r1 == 1 && sample.r2 == 1 && sample.r3 == 1)
    {
        /* 避免把急弯中短暂失线当成必须倒车。 */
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
                Motor_SetSpeed1(-10);
                Motor_SetSpeed2(-10);
                Delay_ms(50);
            }
        }
        return;
    }

    const LineFollowerCommand command = LineFollower_Update(
        &sample, LineFollower_ProfileForRoad(road));
    if (command.valid != 0U) {
        Motor_SetSpeed1(command.left_pwm);
        Motor_SetSpeed2(command.right_pwm);
    }
}

/*
 * Irtracking.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


