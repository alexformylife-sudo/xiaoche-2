/*
 * Sonic.h
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */

#ifndef INC_SONIC_H_
#define INC_SONIC_H_

/* 第1路引脚：Trig=PB3, Echo=PB9 */
#define SONIC1_TRIG_PORT GPIOB
#define SONIC1_TRIG_PIN  GPIO_PIN_3
#define SONIC1_ECHO_PORT GPIOB
#define SONIC1_ECHO_PIN  GPIO_PIN_9

/* 第2路引脚：Trig=PA15, Echo=PB8 */
#define SONIC2_TRIG_PORT GPIOA
#define SONIC2_TRIG_PIN  GPIO_PIN_15
#define SONIC2_ECHO_PORT GPIOB
#define SONIC2_ECHO_PIN  GPIO_PIN_8

#define SONIC_TIMEOUT_CM  999.0f    // 测不到回波时返回的值（视为"前方无墙"）

void Sonic_Init(void);
float Sonic_GetValue1(void);
float Sonic_GetValue2(void);
void sonic_road(void);              /* 超声波循墙（实现在 Sonic.c） */


#endif /* INC_SONIC_H_ */
