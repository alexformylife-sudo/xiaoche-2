/*
 * road.h
 *
 *  Created on: Nov 26, 2026
 *      Author: lenovo
 */

#ifndef INC_ROAD_H_
#define INC_ROAD_H_

#include <stdint.h>

/* 保留可读写的旧符号；生产赛段推进只在 road.c 内写入。 */
extern uint8_t road;

void road_1(void);
void road_2(void);
uint8_t Road_R2ReversePending(void);
void Road_CancelR2Reverse(void);
/* R2 fast path covers both confirmation and the active pickup sequence. */
uint8_t Road_R2PickupPending(void);
void Road_CancelR2Pickup(void);
void road_3(void);
uint8_t Road_R3CrossPending(void);
void Road_CancelR3Cross(void);
void road_4(void);
void road_5(void);
void road_6(void);
void road_7(void);
uint8_t Road_R7FinishPending(void);
void Road_CancelR7Finish(void);

extern volatile uint8_t g_placement_used_fallback;


#endif /* INC_ROAD_H_ */
