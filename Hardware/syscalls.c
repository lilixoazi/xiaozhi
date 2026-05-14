/**
 * @file    syscalls.c
 * @brief   Minimal syscall implementations for Keil/ARMCC support.
 *          Retargets printf output to USART1 (HC-05 Bluetooth).
 */

#include "main.h"
#include <stdio.h>

/* ========================== UART RETARGET ========================== */
extern UART_HandleTypeDef huart1;

/**
 * @brief  Keil fputc implementation for printf support
 */
int fputc(int ch, FILE *f)
{
    (void)f;
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/**
 * @brief  Keil fgetc implementation for scanf support
 */
int fgetc(FILE *f)
{
    (void)f;
    uint8_t ch;
    HAL_UART_Receive(&huart1, &ch, 1, HAL_MAX_DELAY);
    return ch;
}
