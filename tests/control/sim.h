#ifndef CONTROL_TEST_SIM_H
#define CONTROL_TEST_SIM_H

#include "stm32f1xx_hal.h"

enum {
    TRACK_L3 = 1U << 0,
    TRACK_L2 = 1U << 1,
    TRACK_L1 = 1U << 2,
    TRACK_M = 1U << 3,
    TRACK_R1 = 1U << 4,
    TRACK_R2 = 1U << 5,
    TRACK_R3 = 1U << 6,
    TRACK_CENTER = TRACK_L1 | TRACK_M | TRACK_R1,
    TRACK_ALL = 127U
};

typedef struct {
    uint32_t tick;
    int left;
    int right;
    uint16_t servo1;
    uint16_t servo2;
} SimOutput;

void Sim_Boot(void);
void Sim_BootWithStartHeld(void);
void Sim_SetTick(uint32_t value);
void Sim_SetTrack(uint8_t active);
void Sim_SetKey(uint16_t pin, int down);
void Sim_AdvanceUs(uint32_t duration);
void Sim_Echo(unsigned channel, int width_us);
unsigned Sim_Triggers(unsigned channel);
void Sim_ScheduleStop(uint16_t pin, uint32_t offset_us);
uint32_t Sim_StopLatencyUs(void);
uint32_t Sim_PinPull(GPIO_TypeDef *port, uint16_t pin);
SimOutput Sim_Output(void);
int Sim_InjectFault(void (*handler)(void));

#endif
