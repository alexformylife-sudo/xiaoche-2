#ifndef CONTROL_TEST_HAL_H
#define CONTROL_TEST_HAL_H

#include "../../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal.h"

extern GPIO_TypeDef sim_gpioa, sim_gpiob, sim_gpioc;
extern RCC_TypeDef sim_rcc;
extern AFIO_TypeDef sim_afio;
extern TIM_TypeDef sim_tim1, sim_tim2, sim_tim4;
extern USART_TypeDef sim_usart2, sim_usart3;
extern SCB_Type sim_scb;
extern EXTI_TypeDef sim_exti;

#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef RCC
#undef AFIO
#undef TIM1
#undef TIM2
#undef TIM4
#undef USART2
#undef USART3
#undef SCB
#undef EXTI
#define GPIOA (&sim_gpioa)
#define GPIOB (&sim_gpiob)
#define GPIOC (&sim_gpioc)
#define RCC (&sim_rcc)
#define AFIO (&sim_afio)
#define TIM1 (&sim_tim1)
#define TIM2 (&sim_tim2)
#define TIM4 (&sim_tim4)
#define USART2 (&sim_usart2)
#define USART3 (&sim_usart3)
#define SCB (&sim_scb)
#define EXTI (&sim_exti)

uint32_t Sim_GetPrimask(void);
void Sim_SetPrimask(uint32_t value);
void Sim_Barrier(void);

#undef __get_PRIMASK
#undef __set_PRIMASK
#undef __disable_irq
#undef __enable_irq
#undef __DSB
#undef __DMB
#undef __ISB
#define __get_PRIMASK() Sim_GetPrimask()
#define __set_PRIMASK(value) Sim_SetPrimask(value)
#define __disable_irq() Sim_SetPrimask(1U)
#define __enable_irq() Sim_SetPrimask(0U)
#define __DSB() Sim_Barrier()
#define __DMB() Sim_Barrier()
#define __ISB() Sim_Barrier()

#endif
