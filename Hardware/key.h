/**
 * @file    key.h
 * @brief   Key Driver with Software Debounce
 *
 * Pin mapping:
 *   KEY1 -> PA4 (Next page)
 *   KEY2 -> PA5 (Previous page)
 *   KEY3 -> PB4 (Bluetooth send)
 *   KEY4 -> PB5 (Reserved)
 *
 * All keys are active-low with internal pull-up resistors.
 * Debounce: 20ms stable reading required.
 * Long press: >1000ms hold.
 */

#ifndef __KEY_H
#define __KEY_H

#include "main.h"

/* ========================== KEY EVENT ENUM ========================== */
typedef enum {
    KEY_EVT_NONE = 0,
    KEY1_SHORT,
    KEY2_SHORT,
    KEY3_SHORT,
    KEY4_SHORT,
    KEY1_LONG,
    KEY2_LONG,
    KEY3_LONG,
    KEY4_LONG
} KeyEvent;

/* ========================== CONFIG ========================== */
#define KEY_DEBOUNCE_MS     20
#define KEY_LONG_PRESS_MS    1000

/* ========================== API ========================== */
void     KEY_Init(void);
KeyEvent KEY_Scan(void);            /* Call every 10-20ms in main loop */
uint8_t  KEY_IsPressed(uint8_t keyIndex);

#endif /* __KEY_H */
