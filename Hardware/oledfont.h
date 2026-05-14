/**
 * @file    oledfont.h
 * @brief   ASCII Font Tables (6x8 and 8x16) for SSD1306 OLED
 */

#ifndef __OLEDFONT_H
#define __OLEDFONT_H

#include <stdint.h>

/* ========================== FONT SIZE MACROS ========================== */
#define FONT_6X8    12
#define FONT_8X16   16

/* ========================== EXTERNAL FONT DATA ========================== */
extern const uint8_t Font_6x8[][6];
extern const uint8_t Font_8x16[][16];

#endif /* __OLEDFONT_H */
