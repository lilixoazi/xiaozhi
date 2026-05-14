/**
 * @file    ui.h
 * @brief   OLED UI Manager - Multi-page display with key navigation
 *
 * Pages:
 *   PAGE_HR_SPO2  - Heart Rate & SpO2 (MAX30102)
 *   PAGE_MPU6050  - IMU Attitude (Pitch, Roll, Accel, Gyro)
 *   PAGE_SUMMARY  - All sensor data overview
 *
 * Navigation:
 *   KEY1 (PA4) - Next page
 *   KEY2 (PA5) - Previous page
 *   KEY3 (PB4) - Manual Bluetooth send
 *   KEY4 (PB5) - Reserved
 */

#ifndef __UI_H
#define __UI_H

#include "main.h"

/* ========================== PAGE ENUM ========================== */
typedef enum {
    PAGE_HR_SPO2 = 0,
    PAGE_MPU6050,
    PAGE_SUMMARY,
    PAGE_MAX
} UIPage;

/* ========================== UI DATA STRUCT ========================== */
typedef struct {
    /* MAX30102 */
    int32_t  heartRate;
    int32_t  spo2;
    uint8_t  hrValid;

    /* MPU6050 */
    float    pitch, roll;
    float    ax, ay, az;
    float    gx, gy, gz;
    float    temp;

    /* System */
    uint32_t lastBtSendTime;
    uint32_t currentTime;
    uint8_t  btConnected;
} UIData;

/* ========================== API ========================== */
void    UI_Init(void);
void    UI_SetPage(UIPage page);
UIPage  UI_GetPage(void);
void    UI_NextPage(void);
void    UI_PrevPage(void);
void    UI_Update(UIData *data);

#endif /* __UI_H */
