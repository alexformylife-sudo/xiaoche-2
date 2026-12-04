/*
 * moter.h
 *
 *  Created on: Nov 22, 2026
 *      Author: lenovo
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include <stdint.h>

typedef enum {
    MOTOR_STOP_NONE = 0,
    MOTOR_STOP_DISARMED,
    MOTOR_STOP_OPERATOR,
    MOTOR_STOP_FINISH,
    MOTOR_STOP_FAULT,
    MOTOR_STOP_ULTRASONIC,
    MOTOR_STOP_PLACEMENT
} MotorStopReason;

void Motor_Init(void);
uint8_t Motor_Arm(void);
void Motor_LatchStop(MotorStopReason reason);
MotorStopReason Motor_GetStopReason(void);
uint8_t Motor_PollOperatorStop(void);
void Motor_SetSpeed1(int8_t Speed);
void Motor_SetSpeed2(int8_t Speed);

/* 左后右顺序发布；两个单轮保护仍各自执行。该接口不是原子写入。 */
void Motor_ApplyPair(int8_t left_pwm, int8_t right_pwm);
void Motor_Stop(void);

/* 两轮最新速度，供 OLED 显示 */
extern int8_t g_speed1;
extern int8_t g_speed2;

#endif /* INC_MOTOR_H_ */
