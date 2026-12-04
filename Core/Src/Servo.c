#include "stm32f1xx_hal.h"
#include<stdint.h>
#include "PWM1.h"
#include "Servo.h"
#include "motor.h"
#include "Delay.h"

extern uint8_t block;   /* 定义在 main.c，此处只引用 */

void Servo_Init(void)
{
	PWM1_Init();									//初始化舵机的底层PWM
}
void Servo_SetAngle1(float Angle)
{
    (void)Motor_PollOperatorStop();
    MotorStopReason reason = Motor_GetStopReason();
    /* Preserve the baseline boot commands; a terminal stop freezes new commands. */
    if (reason != MOTOR_STOP_NONE && reason != MOTOR_STOP_DISARMED) return;
	PWM1_SetCompare1(Angle / 180 * 2000 + 500);	//设置占空比
												//将角度线性变换，对应到舵机要求的占空比范围上
}
void Servo_SetAngle2(float Angle)
{
    (void)Motor_PollOperatorStop();
    MotorStopReason reason = Motor_GetStopReason();
    /* Preserve the baseline boot commands; a terminal stop freezes new commands. */
    if (reason != MOTOR_STOP_NONE && reason != MOTOR_STOP_DISARMED) return;
	/* 2026-11-29 改法B：基准脉宽 500us→1200us，整体平移起点（方向不变）
	   原来 0°=500us(0°端)，现在 0°=1200us(约63°端)；角度每+1°脉宽仍+11.1us
	   注意：Angle 超过 117° 时脉宽会超过 2500us 打到底，本项目最大只用到 69° */
	PWM1_SetCompare2(Angle / 180 * 2000 + 300);	//设置占空比
												//将角度线性变换，对应到舵机要求的占空比范围上
}



void block_get(void)//抓取物块
{
	Motor_SetSpeed1(0);
	Motor_SetSpeed2(0);
	Delay_ms(500);
	Servo_SetAngle1(100);
	Delay_ms(1000);
	Servo_SetAngle2(64);
	Delay_ms(1500);
	Servo_SetAngle1(30);
	Delay_ms(1300);
	Servo_SetAngle2(64);
	if (Motor_GetStopReason() == MOTOR_STOP_NONE) block = 1;
}

void block_release(void)//释放物块
{
	Servo_SetAngle2(64);
	Motor_SetSpeed1(30);
	Motor_SetSpeed2(0);
	Delay_ms(500);
	Servo_SetAngle1(100);
	Delay_ms(1000);
	Servo_SetAngle2(0);
	Delay_ms(1000);
	Servo_SetAngle1(30);
	if (Motor_GetStopReason() == MOTOR_STOP_NONE) block = 0;
}

/* Servo.c
 *
 *  Created on: Nov 22, 2026
 *      Author: lenovo
 */


