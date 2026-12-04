/*
 * Key.h
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */

#ifndef INC_KEY_H_
#define INC_KEY_H_

#include <stdint.h>

void Key_Init(void);
uint8_t Key_ControlPressed(void);
uint8_t Key_GetNum(void);

#endif /* INC_KEY_H_ */
