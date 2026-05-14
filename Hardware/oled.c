/**
 * @file    oled.c
 * @brief   SSD1306 128x64 OLED Driver (I2C)
 *
 * Uses a 1024-byte framebuffer. All drawing operates on the buffer;
 * call OLED_Refresh() to push the entire buffer to the display,
 * or OLED_RefreshArea() for partial updates.
 *
 * I2C address: 0x78 (0x3C left-shifted by 1)
 */

#include "oled.h"
#include "oledfont.h"
#include <stdarg.h>
#include <stdio.h>

/* ========================== FRAMEBUFFER ========================== */
static uint8_t OLED_Buffer[OLED_BUFSIZE];

/* ========================== LOW-LEVEL I2C ========================== */

/**
 * @brief  Send a command byte to the SSD1306
 */
static void OLED_WriteCmd(uint8_t cmd)
{
    uint8_t buf[2] = { 0x00, cmd };  /* 0x00 = command prefix */
    HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, buf, 2, 10);
}

/**
 * @brief  Send a data byte to the SSD1306
 */
static void OLED_WriteData(uint8_t data)
{
    uint8_t buf[2] = { 0x40, data };  /* 0x40 = data prefix */
    HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, buf, 2, 10);
}

/**
 * @brief  Send multiple data bytes (for bulk buffer transfer)
 */
static void OLED_WriteMultiData(const uint8_t *data, uint16_t len)
{
    /* HAL I2C doesn't natively support the 0x40 prefix for multi-byte,
     * so we send in chunks. The SSD1306 accepts continuous data after
     * the first control byte. */
    uint8_t buf[129];  /* 1 prefix + 128 data max */
    uint16_t pos = 0;

    while (pos < len) {
        uint16_t chunk = (len - pos > 128) ? 128 : (len - pos);
        buf[0] = 0x40;
        memcpy(&buf[1], &data[pos], chunk);
        HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, buf, chunk + 1, 50);
        pos += chunk;
    }
}

/* ========================== INITIALIZATION ========================== */

void OLED_Init(void)
{
    HAL_Delay(100);  /* Power-up delay */

    OLED_WriteCmd(0xAE);  /* Display OFF */

    OLED_WriteCmd(0xD5);  /* Set display clock divide ratio */
    OLED_WriteCmd(0x80);  /* Default ratio */

    OLED_WriteCmd(0xA8);  /* Set multiplex ratio */
    OLED_WriteCmd(0x3F);  /* 64 rows */

    OLED_WriteCmd(0xD3);  /* Set display offset */
    OLED_WriteCmd(0x00);  /* No offset */

    OLED_WriteCmd(0x40);  /* Set display start line */

    OLED_WriteCmd(0x8D);  /* Charge pump */
    OLED_WriteCmd(0x14);  /* Enable charge pump */

    OLED_WriteCmd(0x20);  /* Memory addressing mode */
    OLED_WriteCmd(0x00);  /* Horizontal addressing mode */

    OLED_WriteCmd(0xA1);  /* Segment remap (left-right mirror) */
    OLED_WriteCmd(0xC8);  /* COM scan direction (top-bottom mirror) */

    OLED_WriteCmd(0xDA);  /* COM pins hardware config */
    OLED_WriteCmd(0x12);

    OLED_WriteCmd(0x81);  /* Contrast */
    OLED_WriteCmd(0xCF);

    OLED_WriteCmd(0xD9);  /* Pre-charge period */
    OLED_WriteCmd(0xF1);

    OLED_WriteCmd(0xDB);  /* VCOMH deselect level */
    OLED_WriteCmd(0x40);

    OLED_WriteCmd(0xA4);  /* Display resume (ignore RAM) */
    OLED_WriteCmd(0xA6);  /* Normal display (non-inverted) */

    OLED_WriteCmd(0x2E);  /* Deactivate scroll */

    OLED_WriteCmd(0xAF);  /* Display ON */

    OLED_Clear();
    OLED_Refresh();
}

/* ========================== DISPLAY CONTROL ========================== */

void OLED_Clear(void)
{
    memset(OLED_Buffer, 0x00, OLED_BUFSIZE);
}

/**
 * @brief  Push the entire framebuffer to the display
 */
void OLED_Refresh(void)
{
    /* Set column and page range for full screen */
    OLED_WriteCmd(0x21);  /* Column start/end */
    OLED_WriteCmd(0);     /* Column 0 */
    OLED_WriteCmd(127);   /* Column 127 */

    OLED_WriteCmd(0x22);  /* Page start/end */
    OLED_WriteCmd(0);     /* Page 0 */
    OLED_WriteCmd(7);     /* Page 7 */

    OLED_WriteMultiData(OLED_Buffer, OLED_BUFSIZE);
}

void OLED_Display(void)
{
    OLED_Refresh();
}

/**
 * @brief  Partial update of a rectangular area.
 *         Converts pixel coordinates to page/column addressing.
 *         x must be 0-127, y must be 0-63, w and h clipped.
 */
void OLED_RefreshArea(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    if (x > 127 || y > 63) return;
    if (x + w > 128) w = 128 - x;
    if (y + h > 64)  h = 64 - y;

    uint8_t startPage = y / 8;
    uint8_t endPage   = (y + h - 1) / 8;

    OLED_WriteCmd(0x21);
    OLED_WriteCmd(x);
    OLED_WriteCmd(x + w - 1);

    OLED_WriteCmd(0x22);
    OLED_WriteCmd(startPage);
    OLED_WriteCmd(endPage);

    /* Send only the affected pages for the given columns */
    for (uint8_t page = startPage; page <= endPage; page++) {
        uint16_t offset = page * OLED_WIDTH + x;
        OLED_WriteMultiData(&OLED_Buffer[offset], w);
    }
}

/* ========================== DRAWING PRIMITIVES ========================== */

void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t color)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return;

    if (color) {
        OLED_Buffer[x + (y / 8) * OLED_WIDTH] |=  (1 << (y % 8));
    } else {
        OLED_Buffer[x + (y / 8) * OLED_WIDTH] &= ~(1 << (y % 8));
    }
}

void OLED_ShowChar(uint8_t x, uint8_t y, char ch, uint8_t size)
{
    if (x > OLED_WIDTH - 6 || y > OLED_HEIGHT - 8) return;

    uint8_t idx = (uint8_t)ch - 0x20;  /* font array starts at space */
    if (idx > 94) idx = 0;

    if (size == FONT_6X8) {
        for (uint8_t i = 0; i < 6; i++) {
            uint8_t colData = Font_6x8[idx][i];
            for (uint8_t j = 0; j < 8; j++) {
                OLED_DrawPoint(x + i, y + j, (colData >> j) & 0x01);
            }
        }
    } else {  /* FONT_8X16 */
        for (uint8_t i = 0; i < 8; i++) {
            uint8_t colDataL = Font_8x16[idx][i];
            uint8_t colDataH = Font_8x16[idx][i + 8];
            for (uint8_t j = 0; j < 8; j++) {
                OLED_DrawPoint(x + i, y + j, (colDataL >> j) & 0x01);
                OLED_DrawPoint(x + i, y + j + 8, (colDataH >> j) & 0x01);
            }
        }
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size)
{
    while (*str) {
        OLED_ShowChar(x, y, *str, size);
        x += (size == FONT_6X8) ? 6 : 8;
        if (x > OLED_WIDTH - 6) {
            x = 0;
            y += (size == FONT_6X8) ? 8 : 16;
        }
        if (y > OLED_HEIGHT - 8) break;
        str++;
    }
}

void OLED_ShowNum(uint8_t x, uint8_t y, int32_t num, uint8_t len, uint8_t size)
{
    char buf[12];
    snprintf(buf, sizeof(buf), "%*ld", len, (long)num);
    OLED_ShowString(x, y, buf, size);
}

void OLED_ShowFloat(uint8_t x, uint8_t y, float num,
                     uint8_t intLen, uint8_t decLen, uint8_t size)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "%*.*f", intLen + decLen + 1, decLen, num);
    OLED_ShowString(x, y, buf, size);
}

void OLED_ShowHex(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
    char buf[12];
    snprintf(buf, sizeof(buf), "%0*lX", len, (unsigned int)num);
    OLED_ShowString(x, y, buf, size);
}

void OLED_Printf(uint8_t x, uint8_t y, uint8_t size, const char *fmt, ...)
{
    char buf[32];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    OLED_ShowString(x, y, buf, size);
}

void OLED_DrawLine(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1)
{
    int16_t dx = (int16_t)x1 - x0;
    int16_t dy = (int16_t)y1 - y0;
    int16_t sx = dx > 0 ? 1 : -1;
    int16_t sy = dy > 0 ? 1 : -1;
    dx = dx > 0 ? dx : -dx;
    dy = dy > 0 ? dy : -dy;
    int16_t err = dx - dy;

    while (1) {
        OLED_DrawPoint(x0, y0, 1);
        if (x0 == x1 && y0 == y1) break;
        int16_t e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 <  dx) { err += dx; y0 += sy; }
    }
}

void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t w)
{
    OLED_DrawLine(x, y, x + w - 1, y);
}

void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    OLED_DrawHLine(x, y, w);
    OLED_DrawHLine(x, y + h - 1, w);
    OLED_DrawLine(x, y, x, y + h - 1);
    OLED_DrawLine(x + w - 1, y, x + w - 1, y + h - 1);
}

void OLED_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    for (uint8_t i = x; i < x + w; i++) {
        for (uint8_t j = y; j < y + h; j++) {
            OLED_DrawPoint(i, j, 1);
        }
    }
}

void OLED_SetCursor(uint8_t x, uint8_t y)
{
    (void)x;
    (void)y;
    /* Cursor tracking is handled per-character in ShowChar */
}
