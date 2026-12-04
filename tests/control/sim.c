#include "sim.h"

#include "Delay.h"
#include "Oled.h"
#include "Sonic.h"
#include "main.h"
#include "stm32f1xx_it.h"

#include <setjmp.h>
#include <stdlib.h>

GPIO_TypeDef sim_gpioa, sim_gpiob, sim_gpioc;
RCC_TypeDef sim_rcc;
AFIO_TypeDef sim_afio;
TIM_TypeDef sim_tim1, sim_tim2, sim_tim4;
USART_TypeDef sim_usart2, sim_usart3;
SCB_Type sim_scb;
EXTI_TypeDef sim_exti;

static uint64_t elapsed_us;
static uint32_t tick;
static uint32_t primask;
static uint32_t gpio_pull[3][16];
static jmp_buf boot_return, fault_return;
static int booting, fault_in_progress;
static uint64_t press_time, release_time;
static uint16_t scheduled_pin;
static uint32_t stop_latency = UINT32_MAX;
static int press_delivered;

typedef struct {
    int width_us;
    int active_width_us;
    uint64_t trigger_us;
    unsigned triggers;
} Echo;

static Echo echoes[2];

int FirmwareMain(void);
void HAL_MspInit(void);
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *timer);
void HAL_UART_MspInit(UART_HandleTypeDef *uart);

static unsigned PortIndex(GPIO_TypeDef *port)
{
    if (port == GPIOA) return 0;
    if (port == GPIOB) return 1;
    return 2;
}

static unsigned PinIndex(uint16_t pin)
{
    unsigned index = 0;
    while (((uint16_t)1U << index) != pin) index++;
    return index;
}

static void SetInput(GPIO_TypeDef *port, uint16_t pin, int high)
{
    if (high) port->IDR |= pin;
    else port->IDR &= (uint32_t)~pin;
}

void Sim_SetTrack(uint8_t active)
{
    SetInput(GPIOC, GPIO_PIN_13, !(active & TRACK_L3));
    SetInput(GPIOC, GPIO_PIN_14, !(active & TRACK_L2));
    SetInput(GPIOC, GPIO_PIN_15, !(active & TRACK_L1));
    SetInput(GPIOA, GPIO_PIN_4, !(active & TRACK_M));
    SetInput(GPIOA, GPIO_PIN_5, !(active & TRACK_R1));
    SetInput(GPIOA, GPIO_PIN_6, !(active & TRACK_R2));
    SetInput(GPIOA, GPIO_PIN_7, !(active & TRACK_R3));
}

void Sim_SetKey(uint16_t pin, int down)
{
    SetInput(pin == GPIO_PIN_5 ? GPIOB : GPIOA, pin, !down);
}

void Sim_ScheduleStop(uint16_t pin, uint32_t offset_us)
{
    scheduled_pin = pin;
    press_time = elapsed_us + offset_us;
    release_time = press_time + 150000U;
    press_delivered = 0;
    stop_latency = UINT32_MAX;
}

static void ObserveStop(void)
{
    if (press_delivered && stop_latency == UINT32_MAX && !(TIM1->BDTR & TIM_BDTR_MOE))
    {
        stop_latency = (uint32_t)(elapsed_us - press_time);
    }
}

uint32_t Sim_StopLatencyUs(void)
{
    ObserveStop();
    return stop_latency;
}

void Sim_AdvanceUs(uint32_t duration)
{
    uint64_t new_time = elapsed_us + duration;
    while (elapsed_us < new_time)
    {
        uint64_t next_tick = (elapsed_us / 1000 + 1) * 1000;
        uint64_t event = next_tick < new_time ? next_tick : new_time;
        if (scheduled_pin && !press_delivered && press_time < event) event = press_time;
        if (scheduled_pin && press_delivered && release_time < event) event = release_time;
        elapsed_us = event;
        TIM4->CNT = (uint16_t)elapsed_us;
        if (scheduled_pin && !press_delivered && event == press_time)
        {
            Sim_SetKey(scheduled_pin, 1);
            press_delivered = 1;
        }
        if (scheduled_pin && press_delivered && event == release_time)
        {
            Sim_SetKey(scheduled_pin, 0);
            scheduled_pin = 0;
        }
        if (event == next_tick && !primask) SysTick_Handler();
        ObserveStop();
    }
}

uint32_t Sim_PinPull(GPIO_TypeDef *port, uint16_t pin)
{
    return gpio_pull[PortIndex(port)][PinIndex(pin)];
}

void Sim_Echo(unsigned channel, int width_us)
{
    Echo *echo = &echoes[channel - 1];
    echo->width_us = width_us;
    if (echo->active_width_us < 0) echo->active_width_us = 0;
}

unsigned Sim_Triggers(unsigned channel)
{
    return echoes[channel - 1].triggers;
}

static int EchoIndex(GPIO_TypeDef *port, uint16_t pin)
{
    if (port == SONIC1_ECHO_PORT && pin == SONIC1_ECHO_PIN) return 0;
    if (port == SONIC2_ECHO_PORT && pin == SONIC2_ECHO_PIN) return 1;
    return -1;
}

static GPIO_PinState EchoLevel(Echo *echo)
{
    uint64_t age;
    Sim_AdvanceUs(4);
    age = elapsed_us - echo->trigger_us;
    if (!echo->triggers || !echo->active_width_us || age < 100) return GPIO_PIN_RESET;
    if (echo->active_width_us < 0 || age < 100U + (unsigned)echo->active_width_us)
        return GPIO_PIN_SET;
    return GPIO_PIN_RESET;
}

static void RegisterTrigger(Echo *echo, GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (state == GPIO_PIN_RESET && (port->ODR & pin))
    {
        echo->trigger_us = elapsed_us;
        echo->active_width_us = echo->width_us;
        echo->triggers++;
    }
}

static int MotorOutput(uint32_t channel, uint32_t pwm, uint16_t forward)
{
    if (!(TIM1->BDTR & TIM_BDTR_MOE) || !(TIM1->CCER & channel)) return 0;
    return GPIOB->ODR & forward ? (int)pwm : -(int)pwm;
}

SimOutput Sim_Output(void)
{
    SimOutput output = {
        .tick = tick,
        .left = MotorOutput(TIM_CCER_CC1E, TIM1->CCR1, GPIO_PIN_0),
        .right = MotorOutput(TIM_CCER_CC2E, TIM1->CCR2, GPIO_PIN_6),
        .servo1 = (uint16_t)TIM2->CCR1,
        .servo2 = (uint16_t)TIM2->CCR2,
    };
    return output;
}

static void Boot(int start_held)
{
    booting = 1;
    Sim_SetTrack(TRACK_M);
    Sim_SetKey(GPIO_PIN_5, 0);
    Sim_SetKey(GPIO_PIN_10, 0);
    Sim_SetKey(GPIO_PIN_11, start_held);
    if (setjmp(boot_return) == 0)
    {
        FirmwareMain();
        abort();
    }
    booting = 0;
}

void Sim_Boot(void) { Boot(0); }
void Sim_BootWithStartHeld(void) { Boot(1); }
void Sim_SetTick(uint32_t value) { tick = value; }

int Sim_InjectFault(void (*handler)(void))
{
    fault_in_progress = 1;
    if (setjmp(fault_return) == 0)
    {
        handler();
        return 0;
    }
    fault_in_progress = 0;
    return 1;
}

void Sim_Barrier(void)
{
    if (fault_in_progress && !(TIM1->BDTR & TIM_BDTR_MOE) && !TIM1->CCR1 && !TIM1->CCR2)
    {
        longjmp(fault_return, 1);
    }
}

uint32_t Sim_GetPrimask(void) { return primask; }
void Sim_SetPrimask(uint32_t value) { primask = value; }
void HAL_IncTick(void) { tick++; }
uint32_t HAL_GetTick(void) { return tick; }
void Delay_us(uint32_t duration) { Sim_AdvanceUs(duration); }
void Delay_ms(uint32_t duration) { Sim_AdvanceUs(duration * 1000U); }
void Delay_s(uint32_t duration) { Sim_AdvanceUs(duration * 1000000U); }

HAL_StatusTypeDef HAL_Init(void)
{
    HAL_MspInit();
    return HAL_OK;
}

void OLED_Init(void) {}

void OLED_ShowString(uint8_t row, uint8_t column, char *string)
{
    (void)row;
    (void)column;
    (void)string;
    if (booting) longjmp(boot_return, 1);
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio)
{
    unsigned index;
    for (index = 0; index < 16; index++)
    {
        if (gpio->Pin & ((uint16_t)1U << index)) gpio_pull[PortIndex(port)][index] = gpio->Pull;
    }
}

void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pin)
{
    (void)port;
    (void)pin;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    int echo = EchoIndex(port, pin);
    if (echo >= 0) return EchoLevel(&echoes[echo]);
    return (port->IDR & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (port == SONIC1_TRIG_PORT && (pin & SONIC1_TRIG_PIN))
        RegisterTrigger(&echoes[0], port, SONIC1_TRIG_PIN, state);
    if (port == SONIC2_TRIG_PORT && (pin & SONIC2_TRIG_PIN))
        RegisterTrigger(&echoes[1], port, SONIC2_TRIG_PIN, state);
    if (state == GPIO_PIN_SET) port->ODR |= pin;
    else port->ODR &= (uint32_t)~pin;
}

HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *timer)
{
    HAL_TIM_Base_MspInit(timer);
    timer->Instance->PSC = timer->Init.Prescaler;
    timer->Instance->ARR = timer->Init.Period;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *timer)
{
    timer->Instance->CR1 |= TIM_CR1_CEN;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *timer)
{
    timer->Instance->PSC = timer->Init.Prescaler;
    timer->Instance->ARR = timer->Init.Period;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *timer,
                                           const TIM_OC_InitTypeDef *config, uint32_t channel)
{
    __HAL_TIM_SET_COMPARE(timer, channel, config->Pulse);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    timer->Instance->CCER |= TIM_CCER_CC1E << channel;
    if (timer->Instance == TIM1) timer->Instance->BDTR |= TIM_BDTR_MOE;
    return HAL_TIM_Base_Start(timer);
}

HAL_StatusTypeDef HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *timer,
                                            const TIM_ClockConfigTypeDef *config)
{
    (void)timer;
    (void)config;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_IC_Init(TIM_HandleTypeDef *timer)
{
    (void)timer;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_IC_ConfigChannel(TIM_HandleTypeDef *timer,
                                          const TIM_IC_InitTypeDef *config, uint32_t channel)
{
    (void)timer;
    (void)config;
    (void)channel;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *timer,
                                                      const TIM_MasterConfigTypeDef *config)
{
    (void)timer;
    (void)config;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *timer,
                                               const TIM_BreakDeadTimeConfigTypeDef *config)
{
    (void)timer;
    (void)config;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *config)
{
    (void)config;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *config, uint32_t latency)
{
    (void)config;
    (void)latency;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *uart)
{
    HAL_UART_MspInit(uart);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *data,
                                  uint16_t size, uint32_t timeout)
{
    (void)uart;
    (void)data;
    (void)size;
    (void)timeout;
    return HAL_OK;
}

void HAL_TIM_IRQHandler(TIM_HandleTypeDef *timer) { (void)timer; }
void HAL_UART_IRQHandler(UART_HandleTypeDef *uart) { (void)uart; }
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { (void)irq; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { (void)irq; }

void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub)
{
    (void)irq;
    (void)preempt;
    (void)sub;
}
