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



enum {
    PICKUP_WHEELS_STOPPED_MS = 500U,
    PICKUP_LIFT_AT_100_MS = 1000U,
    PICKUP_GRIP_AT_64_MS = 1500U,
    PICKUP_LIFT_AT_30_MS = 1300U
};

static const float k_pickup_lift_first_deg = 100.0f;
static const float k_pickup_grip_deg = 64.0f;
static const float k_pickup_lift_second_deg = 30.0f;

typedef enum {
    PICKUP_IDLE,
    PICKUP_WAIT_WHEELS_STOPPED,
    PICKUP_WAIT_FIRST_LIFT,
    PICKUP_WAIT_FIRST_GRIP,
    PICKUP_WAIT_SECOND_LIFT
} PickupPhase;

static PickupPhase s_pickup_phase;
static uint32_t s_pickup_hold_started_ms;

ServoPickupResult Servo_PickupCancel(void)
{
    /* Leave the servos holding the last commanded position. */
    s_pickup_phase = PICKUP_IDLE;
    return SERVO_PICKUP_CANCELLED;
}

static ServoPickupResult pickup_begin_hold(PickupPhase phase)
{
    if (Motor_PollOperatorStop() != 0U ||
        Motor_GetStopReason() != MOTOR_STOP_NONE) return Servo_PickupCancel();
    /* A late tick never shortens the next hold. */
    s_pickup_hold_started_ms = HAL_GetTick();
    s_pickup_phase = phase;
    return SERVO_PICKUP_RUNNING;
}

ServoPickupResult Servo_PickupStart(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return Servo_PickupCancel();
    if (s_pickup_phase != PICKUP_IDLE) return SERVO_PICKUP_RUNNING;
    Motor_SetSpeed1(0);
    Motor_SetSpeed2(0);
    return pickup_begin_hold(PICKUP_WAIT_WHEELS_STOPPED);
}

ServoPickupResult Servo_PickupTick(void)
{
    uint32_t hold_ms;
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return Servo_PickupCancel();
    switch (s_pickup_phase) {
    case PICKUP_WAIT_WHEELS_STOPPED: hold_ms = PICKUP_WHEELS_STOPPED_MS; break;
    case PICKUP_WAIT_FIRST_LIFT: hold_ms = PICKUP_LIFT_AT_100_MS; break;
    case PICKUP_WAIT_FIRST_GRIP: hold_ms = PICKUP_GRIP_AT_64_MS; break;
    case PICKUP_WAIT_SECOND_LIFT: hold_ms = PICKUP_LIFT_AT_30_MS; break;
    default: return SERVO_PICKUP_CANCELLED;
    }
    if ((uint32_t)(HAL_GetTick() - s_pickup_hold_started_ms) < hold_ms)
        return SERVO_PICKUP_RUNNING;

    switch (s_pickup_phase) {
    case PICKUP_WAIT_WHEELS_STOPPED:
        Servo_SetAngle1(k_pickup_lift_first_deg);
        return pickup_begin_hold(PICKUP_WAIT_FIRST_LIFT);
    case PICKUP_WAIT_FIRST_LIFT:
        Servo_SetAngle2(k_pickup_grip_deg);
        return pickup_begin_hold(PICKUP_WAIT_FIRST_GRIP);
    case PICKUP_WAIT_FIRST_GRIP:
        Servo_SetAngle1(k_pickup_lift_second_deg);
        return pickup_begin_hold(PICKUP_WAIT_SECOND_LIFT);
    case PICKUP_WAIT_SECOND_LIFT:
        Servo_SetAngle2(k_pickup_grip_deg);
        if (Motor_PollOperatorStop() != 0U ||
            Motor_GetStopReason() != MOTOR_STOP_NONE) return Servo_PickupCancel();
        s_pickup_phase = PICKUP_IDLE;
        return SERVO_PICKUP_SEQUENCE_DONE;
    default:
        return Servo_PickupCancel();
    }
}

void block_get(void)//抓取物块
{
    if (s_pickup_phase != PICKUP_IDLE) return;
    Motor_SetSpeed1(0);
    Motor_SetSpeed2(0);
    Delay_ms(PICKUP_WHEELS_STOPPED_MS);
    Servo_SetAngle1(k_pickup_lift_first_deg);
    Delay_ms(PICKUP_LIFT_AT_100_MS);
    Servo_SetAngle2(k_pickup_grip_deg);
    Delay_ms(PICKUP_GRIP_AT_64_MS);
    Servo_SetAngle1(k_pickup_lift_second_deg);
    Delay_ms(PICKUP_LIFT_AT_30_MS);
    Servo_SetAngle2(k_pickup_grip_deg);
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


