/**
 * @file    ui.c
 * @brief   OLED UI Manager - Multi-page display with key navigation
 *
 * Pages:
 *   0: PAGE_HR_SPO2  - Heart rate & SpO2 with signal quality indicator
 *   1: PAGE_MPU6050  - IMU attitude (pitch, roll) and sensor data
 *   2: PAGE_SUMMARY  - All data at a glance
 */

#include "ui.h"
#include "oled.h"
#include "oledfont.h"

/* ========================== LOCAL STATE ========================== */
static UIPage currentPage = PAGE_HR_SPO2;

/* ========================== NAVIGATION ========================== */

void UI_Init(void)
{
    currentPage = PAGE_HR_SPO2;
}

void UI_SetPage(UIPage page)
{
    currentPage = page;
}

UIPage UI_GetPage(void)
{
    return currentPage;
}

void UI_NextPage(void)
{
    currentPage = (UIPage)((currentPage + 1) % PAGE_MAX);
}

void UI_PrevPage(void)
{
    currentPage = (currentPage == 0) ? (UIPage)(PAGE_MAX - 1)
                                     : (UIPage)(currentPage - 1);
}

/* ========================== PAGE RENDERERS ========================== */

/**
 * @brief  Draw the common status bar at the bottom of every page.
 */
static void UI_DrawStatusBar(UIData *data)
{
    /* Separator line */
    OLED_DrawHLine(0, 54, 128);

    /* Page indicator (dots) at bottom-left */
    for (int i = 0; i < PAGE_MAX; i++) {
        if (i == (int)currentPage) {
            OLED_FillRect(4 + i * 10, 56, 6, 4);  /* Filled = active */
        } else {
            OLED_DrawRect(4 + i * 10, 56, 6, 4);   /* Outline */
        }
    }

    /* Bluetooth indicator at bottom-right */
    if (data->btConnected) {
        OLED_ShowString(98, 56, "BT:OK", FONT_6X8);
    } else {
        OLED_ShowString(90, 56, "BT:--", FONT_6X8);
    }
}

/**
 * @brief  Page 0: Heart Rate & SpO2 display
 */
static void UI_RenderPage_HRSpO2(UIData *data)
{
    /* Title */
    OLED_ShowString(0, 0, "=== HEART RATE ===", FONT_6X8);

    /* Heart rate (large, centered) */
    if (data->hrValid) {
        OLED_ShowString(30, 14, "HR:", FONT_8X16);
        OLED_ShowNum(62, 14, data->heartRate, 3, FONT_8X16);
        OLED_ShowString(98, 14, "bpm", FONT_6X8);
    } else {
        OLED_ShowString(16, 18, "Detecting...", FONT_8X16);
    }

    /* SpO2 */
    OLED_ShowString(30, 34, "SpO2:", FONT_8X16);
    if (data->hrValid && data->spo2 > 0) {
        OLED_ShowNum(86, 34, data->spo2, 3, FONT_8X16);
        OLED_ShowString(116, 38, "%", FONT_6X8);
    } else {
        OLED_ShowString(86, 34, "---", FONT_8X16);
    }

    /* Signal quality bar */
    OLED_ShowString(0, 48, "Sig:", FONT_6X8);
    uint8_t barWidth = data->hrValid ? 40 : 10;
    OLED_FillRect(24, 48, barWidth, 4);

    UI_DrawStatusBar(data);
}

/**
 * @brief  Page 1: MPU6050 IMU data
 */
static void UI_RenderPage_MPU6050(UIData *data)
{
    OLED_ShowString(0, 0, "=== IMU MPU6050 ===", FONT_6X8);

    /* Pitch & Roll (large) */
    OLED_ShowString(0, 10, "P:", FONT_6X8);
    OLED_ShowFloat(18, 10, data->pitch, 3, 2, FONT_6X8);

    OLED_ShowString(72, 10, "R:", FONT_6X8);
    OLED_ShowFloat(90, 10, data->roll, 3, 2, FONT_6X8);

    /* Accelerometer */
    OLED_ShowString(0, 22, "Acc(g):", FONT_6X8);
    OLED_ShowFloat(44, 22, data->ax / 9.80665f, 2, 2, FONT_6X8);
    OLED_ShowFloat(82, 22, data->ay / 9.80665f, 2, 2, FONT_6X8);
    OLED_ShowFloat(0, 32, data->az / 9.80665f, 2, 2, FONT_6X8);

    /* Gyroscope */
    OLED_ShowString(0, 40, "Gyr(d/s):", FONT_6X8);
    OLED_ShowFloat(54, 40, data->gx, 3, 1, FONT_6X8);
    OLED_ShowFloat(90, 40, data->gy, 3, 1, FONT_6X8);

    /* Temperature */
    OLED_ShowString(0, 48, "Temp:", FONT_6X8);
    OLED_ShowFloat(32, 48, data->temp, 2, 1, FONT_6X8);
    OLED_ShowString(60, 48, "C", FONT_6X8);

    UI_DrawStatusBar(data);
}

/**
 * @brief  Page 2: Summary (all data at a glance)
 */
static void UI_RenderPage_Summary(UIData *data)
{
    OLED_ShowString(0, 0, "=== SUMMARY ===", FONT_6X8);

    /* Line 1: Heart Rate */
    OLED_ShowString(0, 10, "HR:", FONT_6X8);
    if (data->hrValid) {
        OLED_ShowNum(18, 10, data->heartRate, 3, FONT_6X8);
        OLED_ShowString(42, 10, "bpm", FONT_6X8);
    } else {
        OLED_ShowString(18, 10, "--", FONT_6X8);
    }

    /* Line 1 (right): SpO2 */
    OLED_ShowString(66, 10, "SpO2:", FONT_6X8);
    if (data->hrValid && data->spo2 > 0) {
        OLED_ShowNum(102, 10, data->spo2, 3, FONT_6X8);
    } else {
        OLED_ShowString(102, 10, "--", FONT_6X8);
    }

    /* Separator */
    OLED_DrawHLine(0, 20, 128);

    /* Line 2: Pitch / Roll */
    OLED_ShowString(0, 23, "Pitch:", FONT_6X8);
    OLED_ShowFloat(36, 23, data->pitch, 3, 2, FONT_6X8);

    OLED_ShowString(80, 23, "Roll:", FONT_6X8);
    OLED_ShowFloat(110, 23, data->roll, 3, 2, FONT_6X8);

    /* Line 3: Acceleration */
    OLED_ShowString(0, 33, "A:", FONT_6X8);
    OLED_ShowFloat(12, 33, data->ax, 2, 2, FONT_6X8);
    OLED_ShowFloat(48, 33, data->ay, 2, 2, FONT_6X8);
    OLED_ShowFloat(84, 33, data->az, 2, 2, FONT_6X8);

    /* Line 4: Temperature */
    OLED_ShowString(0, 43, "Temp:", FONT_6X8);
    OLED_ShowFloat(32, 43, data->temp, 2, 1, FONT_6X8);
    OLED_ShowString(60, 43, "C", FONT_6X8);

    /* Last send time */
    uint32_t elapsed = data->currentTime - data->lastBtSendTime;
    OLED_ShowString(0, 48, "TX:", FONT_6X8);
    OLED_ShowNum(18, 48, (int32_t)(elapsed / 1000), 3, FONT_6X8);
    OLED_ShowString(36, 48, "s ago", FONT_6X8);

    UI_DrawStatusBar(data);
}

/* ========================== MAIN UPDATE ========================== */

void UI_Update(UIData *data)
{
    OLED_Clear();

    switch (currentPage) {
    case PAGE_HR_SPO2:
        UI_RenderPage_HRSpO2(data);
        break;
    case PAGE_MPU6050:
        UI_RenderPage_MPU6050(data);
        break;
    case PAGE_SUMMARY:
        UI_RenderPage_Summary(data);
        break;
    default:
        break;
    }

    OLED_Refresh();
}
