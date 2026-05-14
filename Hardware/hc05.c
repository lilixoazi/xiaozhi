/**
 * @file    hc05.c
 * @brief   HC-05 Bluetooth Module Driver (USART1, 9600 8N1)
 *
 * HC-05 default configuration:
 *   Baud rate: 9600
 *   Data bits: 8
 *   Stop bits: 1
 *   Parity:    None
 *
 * Connection:
 *   STM32 PA9 (TX) -> HC-05 RXD
 *   STM32 PA10 (RX) -> HC-05 TXD
 */

#include "hc05.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ========================== INIT ========================== */
void HC05_Init(void)
{
    /* USART1 is initialized by CubeMX-generated MX_USART1_UART_Init() */
    /* Nothing additional needed for basic operation */
}

/* ========================== LOW-LEVEL TX ========================== */

void HC05_SendByte(uint8_t data)
{
    HAL_UART_Transmit(&HC05_UART, &data, 1, 10);
}

void HC05_SendBytes(const uint8_t *data, uint16_t len)
{
    HAL_UART_Transmit(&HC05_UART, (uint8_t *)data, len, 100);
}

void HC05_SendString(const char *str)
{
    HAL_UART_Transmit(&HC05_UART, (uint8_t *)str, (uint16_t)strlen(str), 100);
}

/* ========================== FORMATTED OUTPUT ========================== */

/**
 * @brief  Send a printf-formatted string over Bluetooth.
 *         Buffer limited to 128 bytes to avoid stack overflow.
 */
void HC05_Printf(const char *fmt, ...)
{
    char buf[HC05_TX_BUFSIZE];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    HC05_SendString(buf);
}

/* ========================== DATA PACKET ========================== */

/**
 * @brief  Send structured health data packet in JSON format.
 *
 * Example output:
 *   {"HR":72,"SpO2":98,"Pitch":3.45,"Roll":-1.23,"Temp":36.5,"Ax":0.12,"Ay":0.05,"Az":9.78}\r\n
 */
void HC05_SendDataPacket(int32_t hr, int32_t spo2, float pitch, float roll,
                          float temp, float ax, float ay, float az)
{
    HC05_Printf(
        "{\"HR\":%ld,\"SpO2\":%ld,\"Pitch\":%.2f,\"Roll\":%.2f,"
        "\"Temp\":%.1f,\"Ax\":%.2f,\"Ay\":%.2f,\"Az\":%.2f}\r\n",
        (long)hr, (long)spo2, (double)pitch, (double)roll,
        (double)temp, (double)ax, (double)ay, (double)az
    );
}
