/**
 * @file    max30102.h
 * @brief   MAX30102 Heart Rate / SpO2 Sensor Driver (I2C)
 */

#ifndef __MAX30102_H
#define __MAX30102_H

#include "main.h"

/* ========================== I2C ADDRESS ========================== */
#define MAX30102_ADDR       0xAE    /* 0x57 << 1 */

/* ========================== REGISTER MAP ========================== */
#define MAX30102_INT_STATUS1    0x00
#define MAX30102_INT_STATUS2    0x01
#define MAX30102_INT_ENABLE1    0x02
#define MAX30102_INT_ENABLE2    0x03
#define MAX30102_FIFO_WR_PTR    0x04
#define MAX30102_OVF_COUNTER    0x05
#define MAX30102_FIFO_RD_PTR    0x06
#define MAX30102_FIFO_DATA      0x07
#define MAX30102_FIFO_CONFIG    0x08
#define MAX30102_MODE_CONFIG    0x09
#define MAX30102_SPO2_CONFIG    0x0A
#define MAX30102_LED1_PA        0x0C
#define MAX30102_LED2_PA        0x0D
#define MAX30102_PILOT_PA       0x10
#define MAX30102_MULTI_LED1     0x11
#define MAX30102_MULTI_LED2     0x12
#define MAX30102_TEMP_INTEGER   0x1F
#define MAX30102_TEMP_FRACTION  0x20
#define MAX30102_TEMP_CONFIG    0x21
#define MAX30102_PROX_INT_THRESH 0x30
#define MAX30102_REV_ID         0xFE
#define MAX30102_PART_ID        0xFF

/* ========================== DATA STRUCTS ========================== */

/** Single FIFO sample (18 bits per channel, stored in 3 bytes each) */
typedef struct {
    uint32_t ir;
    uint32_t red;
} MAX30102_Sample;

/** Batch read result */
typedef struct {
    MAX30102_Sample samples[32];
    uint8_t         count;
} MAX30102_FIFO;

/** Post-processed result */
typedef struct {
    int32_t  heartRate;         /* BPM */
    int32_t  spo2;               /* % */
    uint8_t  valid;              /* 1 = measurement valid */
    float    irDcValue;
    float    redDcValue;
} MAX30102_Result;

/* ========================== API ========================== */
uint8_t MAX30102_Init(void);
uint8_t MAX30102_Reset(void);
uint8_t MAX30102_ReadFIFO(MAX30102_FIFO *fifo);
uint8_t MAX30102_ReadTemp(float *temp);
uint8_t MAX30102_GetPartID(uint8_t *id);
void    MAX30102_SetPulseAmplitude(uint8_t led, uint8_t amplitude);

#endif /* __MAX30102_H */
