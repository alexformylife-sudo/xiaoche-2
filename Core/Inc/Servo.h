/*
 * SERVO.h
 *
 *  Created on: Nov 22, 2026
 *      Author: lenovo
 */

#ifndef INC_SERVO_H_
#define INC_SERVO_H_

/*引脚配置*/
#define SERVO1_PORT  GPIOA
#define SERVO1_PIN   GPIO_PIN_0  //一号舵机升降
#define SERVO2_PORT  GPIOA
#define SERVO2_PIN   GPIO_PIN_1  //二号舵机夹爪
/*角度范围*/
#define SERVO_ANGLE_MIN       0.0f
#define SERVO_ANGLE_MAX       180.0f
#define SERVO_ANGLE_DEFAULT   90.0f  //上电即90度
/*脉宽参数*/
#define SERVO_PULSE_MIN     500   //0.5ms-0度
#define SERVO_PULSE_MID     1500  //1.5ms-90度
#define SERVO_PULSE_MAX     2500  //2.5ms-180度
/*PWM周期*/
#define SERVO_PWM_PERIOD    2000  //20ms  50hz/*
/*函数声明*/
void Servo_Init(void);
void Servo_SetAngle1(float Angle);
void Servo_SetAngle2(float Angle);

typedef enum {
    SERVO_PICKUP_RUNNING,
    SERVO_PICKUP_SEQUENCE_DONE,
    SERVO_PICKUP_CANCELLED
} ServoPickupResult;

ServoPickupResult Servo_PickupStart(void);
ServoPickupResult Servo_PickupTick(void);
ServoPickupResult Servo_PickupCancel(void);

/* 保留同步夹取入口；正式赛程使用上面的分步接口。 */
void block_get(void);
void block_release(void);

#endif /* INC_SERVO_H_ */
