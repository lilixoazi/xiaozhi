/**
 * @file    oled.h
 * @brief   0.96" OLED SSD1306 I2C Driver (128x64)
 */

#ifndef __OLED_H
#define __OLED_H

#include "main.h"

/* ========================== OLED CONFIG ========================== */
#define OLED_I2C_ADDR   0x78    /* 0x3C << 1 */
#define OLED_WIDTH      128
#define OLED_HEIGHT     64
#define OLED_BUFSIZE    ((OLED_WIDTH * OLED_HEIGHT) / 8)  /* 1024 bytes */

/* ========================== API ========================== */
void OLED_Init(void);
void OLED_Clear(void);
void OLED_Display(void);
void OLED_Refresh(void);
void OLED_RefreshArea(uint8_t x, uint8_t y, uint8_t w, uint8_t h);

void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t color);
void OLED_ShowChar(uint8_t x, uint8_t y, char ch, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size);
void OLED_ShowNum(uint8_t x, uint8_t y, int32_t num, uint8_t len, uint8_t size);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t intLen, uint8_t decLen, uint8_t size);
void OLED_ShowHex(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);

void OLED_DrawLine(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1);
void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h);
void OLED_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h);
void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t w);

void OLED_SetCursor(uint8_t x, uint8_t y);
void OLED_Printf(uint8_t x, uint8_t y, uint8_t size, const char *fmt, ...);

#endif /* __OLED_H */
