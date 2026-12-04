/*
 * moter.h
 *
 *  Created on: Nov 22, 2026
 *      Author: lenovo
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

void Motor_Init(void);
void Motor_SetSpeed1(int8_t Speed);
void Motor_SetSpeed2(int8_t Speed);
void Motor_Stop(void);

/* 两轮最新速度，供 OLED 显示 */
extern int8_t g_speed1;
extern int8_t g_speed2;

#endif /* INC_MOTOR_H_ */
