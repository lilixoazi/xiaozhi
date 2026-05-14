/**
 * @file    key.c
 * @brief   Key Driver - 4-button input with software debounce & long-press detection
 *
 * Keys are active-low, externally pulled up.
 * Scan cycle: call KEY_Scan() every 10-20ms in main loop.
 */

#include "key.h"

/* ========================== LOCAL STATE ========================== */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       state;         /* 0=idle, 1=debounce, 2=pressed, 3=long */
    uint32_t      pressStart;    /* timestamp when press was confirmed */
    uint8_t       eventPending;  /* queued event for caller */
} KeyState;

static KeyState keys[4];

/* ========================== INIT ========================== */
void KEY_Init(void)
{
    keys[0].port = KEY1_PORT; keys[0].pin = KEY1_PIN;
    keys[1].port = KEY2_PORT; keys[1].pin = KEY2_PIN;
    keys[2].port = KEY3_PORT; keys[2].pin = KEY3_PIN;
    keys[3].port = KEY4_PORT; keys[3].pin = KEY4_PIN;

    for (int i = 0; i < 4; i++) {
        keys[i].state = 0;
        keys[i].pressStart = 0;
        keys[i].eventPending = KEY_EVT_NONE;
    }
}

/* ========================== SCAN ========================== */

/**
 * @brief  Read raw pin state (0 = pressed for active-low)
 */
static inline uint8_t KEY_ReadPin(int index)
{
    return (HAL_GPIO_ReadPin(keys[index].port, keys[index].pin) == GPIO_PIN_RESET) ? 1 : 0;
}

/**
 * @brief  Scan all keys and return the first pending event.
 *         Call at 50-100Hz (every 10-20ms).
 * @return KeyEvent (KEY_EVT_NONE if nothing happened)
 */
KeyEvent KEY_Scan(void)
{
    uint32_t now = HAL_GetTick();

    for (int i = 0; i < 4; i++) {
        uint8_t raw = KEY_ReadPin(i);

        switch (keys[i].state) {
        case 0: /* Idle -> check for press */
            if (raw) {
                keys[i].state = 1;              /* enter debounce */
                keys[i].pressStart = now;
            }
            break;

        case 1: /* Debounce -> confirm after KEY_DEBOUNCE_MS */
            if (raw) {
                if (now - keys[i].pressStart >= KEY_DEBOUNCE_MS) {
                    keys[i].state = 2;          /* confirmed press */
                    keys[i].pressStart = now;   /* reset timer for long-press */
                    keys[i].eventPending = (KeyEvent)(KEY1_SHORT + i);
                }
            } else {
                keys[i].state = 0;              /* false trigger, go back */
            }
            break;

        case 2: /* Pressed -> check for long press or release */
            if (raw) {
                if (now - keys[i].pressStart >= KEY_LONG_PRESS_MS) {
                    keys[i].state = 3;          /* long press confirmed */
                    keys[i].eventPending = (KeyEvent)(KEY1_LONG + i);
                }
            } else {
                keys[i].state = 0;              /* released */
            }
            break;

        case 3: /* Long press -> wait for release */
            if (!raw) {
                keys[i].state = 0;
            }
            break;
        }
    }

    /* Return first pending event (FIFO order by key index) */
    for (int i = 0; i < 4; i++) {
        if (keys[i].eventPending != KEY_EVT_NONE) {
            KeyEvent evt = keys[i].eventPending;
            keys[i].eventPending = KEY_EVT_NONE;
            return evt;
        }
    }

    return KEY_EVT_NONE;
}

/**
 * @brief  Check if a key is currently held down (after debounce)
 */
uint8_t KEY_IsPressed(uint8_t keyIndex)
{
    if (keyIndex >= 4) return 0;
    return (keys[keyIndex].state >= 2) ? 1 : 0;
}
