/* Minimal stand-in for the STM32 HAL, used only by the host tests. */
#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>

typedef struct
{
    void *Instance;
} UART_HandleTypeDef;

typedef struct
{
    uint32_t ODR;
} GPIO_TypeDef;

typedef enum
{
    HAL_OK    = 0,
    HAL_ERROR = 1
} HAL_StatusTypeDef;

typedef enum
{
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET   = 1
} GPIO_PinState;

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
uint32_t HAL_GetTick(void);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);

#endif /* MAIN_H */
