/**
 * @file    hc05.h
 * @brief   HC-05 Bluetooth Module Driver (USART1)
 *          Default baud rate: 9600 8N1
 */

#ifndef __HC05_H
#define __HC05_H

#include "main.h"

/* ========================== CONFIG ========================== */
#define HC05_UART           huart1
#define HC05_BAUDRATE       9600
#define HC05_TX_BUFSIZE     128

/* ========================== API ========================== */
void HC05_Init(void);
void HC05_SendByte(uint8_t data);
void HC05_SendBytes(const uint8_t *data, uint16_t len);
void HC05_SendString(const char *str);
void HC05_Printf(const char *fmt, ...);

/**
 * @brief  Send health data packet in JSON-like format via Bluetooth
 * @note   Format: {"HR":xx,"SpO2":xx,"Pitch":x.xx,"Roll":x.xx,"Temp":xx.x}\r\n
 */
void HC05_SendDataPacket(int32_t hr, int32_t spo2, float pitch, float roll,
                          float temp, float ax, float ay, float az);

#endif /* __HC05_H */
