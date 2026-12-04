#ifndef VISION_TEST_STM32F1XX_HAL_H
#define VISION_TEST_STM32F1XX_HAL_H

#include <stdint.h>

typedef struct {
    uint32_t SR;
    uint32_t DR;
} USART_TypeDef;

typedef struct {
    USART_TypeDef *Instance;
} UART_HandleTypeDef;

typedef enum {
    HAL_OK
} HAL_StatusTypeDef;

#define USART_SR_PE   (1U << 0)
#define USART_SR_FE   (1U << 1)
#define USART_SR_NE   (1U << 2)
#define USART_SR_ORE  (1U << 3)
#define USART_SR_RXNE (1U << 5)

void Vision_TestClearUartFlags(UART_HandleTypeDef *uart);
#define __HAL_UART_CLEAR_PEFLAG(uart) Vision_TestClearUartFlags(uart)

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart,
                                    const uint8_t *data, uint16_t size,
                                    uint32_t timeout);

#endif
