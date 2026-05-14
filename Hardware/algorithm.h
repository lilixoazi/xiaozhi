/**
 * @file    algorithm.h
 * @brief   Signal Processing Algorithms
 *          - DC Removal Filter (high-pass)
 *          - Moving Average Filter (low-pass)
 *          - Heart Rate Detection (adaptive peak detection)
 *          - SpO2 Estimation (ratio-of-ratios)
 */

#ifndef __ALGORITHM_H
#define __ALGORITHM_H

#include <stdint.h>

/* ========================== DC REMOVAL FILTER ========================== */
typedef struct {
    float alpha;            /* Filter coefficient (0 < alpha < 1) */
    float lastInput;
    float lastOutput;
} DCFilter;

void  DCFilter_Init(DCFilter *f, float cutoffHz, float sampleRateHz);
float DCFilter_Update(DCFilter *f, float input);

/* ========================== MOVING AVERAGE FILTER ========================== */
typedef struct {
    float *buffer;
    uint16_t size;
    uint16_t index;
    uint16_t count;
    float sum;
} MAFilter;

void  MAFilter_Init(MAFilter *f, float *buf, uint16_t size);
float MAFilter_Update(MAFilter *f, float input);

/* ========================== HEART RATE / SpO2 DETECTOR ========================== */
#define HR_BEAT_HISTORY 4

typedef struct {
    int32_t  heartRate;            /* Beats per minute          */
    int32_t  spo2;                  /* Oxygen saturation (%)     */
    uint8_t  valid;                 /* Measurement confidence    */
    float    irDcEstimate;          /* Running DC estimate (IR)  */
    float    redDcEstimate;         /* Running DC estimate (Red) */
    uint32_t lastBeatTimestamp;     /* ms timestamp of last beat */
    uint32_t beatIntervals[HR_BEAT_HISTORY];
    uint8_t  beatIndex;
    float    irAcMax, irAcMin;
    float    redAcMax, redAcMin;
    float    irDcAccum, redDcAccum;
    uint16_t dcSampleCount;
    uint8_t  isPeakSearching;       /* State machine flag */
} HRSpO2_Detector;

void HRSpO2_Detector_Init(HRSpO2_Detector *d);
void HRSpO2_Detector_Update(HRSpO2_Detector *d, float irRaw, float redRaw,
                             uint32_t timestamp);

/* ========================== UTILITY ========================== */
float LinearMap(float x, float inMin, float inMax, float outMin, float outMax);
float Constrain(float x, float lo, float hi);

#endif /* __ALGORITHM_H */
