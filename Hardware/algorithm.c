/**
 * @file    algorithm.c
 * @brief   Signal Processing Algorithms for MAX30102
 *
 * Pipeline:
 *   1. DC Removal filter (high-pass) to eliminate baseline drift
 *   2. Moving Average filter (low-pass) to smooth the signal
 *   3. Adaptive peak detection to find heartbeats
 *   4. Heart rate calculation from inter-beat intervals
 *   5. SpO2 calculation from Red/IR AC/DC ratio
 */

#include "algorithm.h"
#include <string.h>
#include <math.h>

/* ========================== DC REMOVAL FILTER ========================== */

/**
 * @brief  Initialize DC removal (high-pass) filter.
 *         y[n] = alpha * (y[n-1] + x[n] - x[n-1])
 *         cutoffHz = -ln(alpha) * sampleRateHz
 */
void DCFilter_Init(DCFilter *f, float cutoffHz, float sampleRateHz)
{
    float rc = 1.0f / (2.0f * 3.14159265f * cutoffHz);
    float dt = 1.0f / sampleRateHz;
    f->alpha = rc / (rc + dt);
    f->lastInput  = 0.0f;
    f->lastOutput = 0.0f;
}

float DCFilter_Update(DCFilter *f, float input)
{
    float output = f->alpha * (f->lastOutput + input - f->lastInput);
    f->lastInput  = input;
    f->lastOutput = output;
    return output;
}

/* ========================== MOVING AVERAGE FILTER ========================== */

void MAFilter_Init(MAFilter *f, float *buf, uint16_t size)
{
    f->buffer = buf;
    f->size   = size;
    f->index  = 0;
    f->count  = 0;
    f->sum    = 0.0f;
    memset(buf, 0, size * sizeof(float));
}

float MAFilter_Update(MAFilter *f, float input)
{
    /* Subtract oldest, add newest */
    f->sum -= f->buffer[f->index];
    f->buffer[f->index] = input;
    f->sum += input;

    f->index++;
    if (f->index >= f->size) {
        f->index = 0;
    }
    if (f->count < f->size) {
        f->count++;
    }

    return f->sum / (float)f->count;
}

/* ========================== HEART RATE / SpO2 DETECTOR ========================== */

void HRSpO2_Detector_Init(HRSpO2_Detector *d)
{
    memset(d, 0, sizeof(HRSpO2_Detector));
    d->isPeakSearching = 1;   /* Start by searching for a peak */
    d->valid = 0;
}

/**
 * @brief  Update the heart rate and SpO2 detector with new samples.
 *
 * Uses IR signal for heart rate detection (better SNR than Red).
 * SpO2 is calculated from the ratio-of-ratios method:
 *   R = (AC_red / DC_red) / (AC_ir / DC_ir)
 *   SpO2 = 104 - 17 * R  (approximate linear fit)
 *
 * @param  irRaw:     Raw IR LED sample (18-bit)
 * @param  redRaw:    Raw Red LED sample (18-bit)
 * @param  timestamp: Current system time in ms
 */
void HRSpO2_Detector_Update(HRSpO2_Detector *d, float irRaw, float redRaw,
                             uint32_t timestamp)
{
    /* --- Running DC estimation (exponential moving average) --- */
    float dcAlpha = 0.01f;
    d->irDcEstimate  = dcAlpha * irRaw  + (1.0f - dcAlpha) * d->irDcEstimate;
    d->redDcEstimate = dcAlpha * redRaw + (1.0f - dcAlpha) * d->redDcEstimate;

    /* --- AC component (remove DC) --- */
    float irAC  = irRaw  - d->irDcEstimate;
    float redAC = redRaw - d->redDcEstimate;

    /* --- Peak/Trough detection on IR AC signal --- */
    if (d->isPeakSearching) {
        /* Searching for a positive peak */
        if (irAC > d->irAcMax) {
            d->irAcMax = irAC;
            d->redAcMax = redAC;
        }
        /* Transition: signal starts falling (found peak) */
        if (irAC < d->irAcMax * 0.7f) {
            /* Peak found */

            /* Calculate heart rate from inter-beat interval */
            if (d->lastBeatTimestamp != 0) {
                uint32_t interval = timestamp - d->lastBeatTimestamp;

                /* Reject impossible intervals (<30 BPM or >240 BPM) */
                if (interval > 250 && interval < 2000) {
                    d->beatIntervals[d->beatIndex] = interval;
                    d->beatIndex = (d->beatIndex + 1) % HR_BEAT_HISTORY;

                    /* Average over recent intervals */
                    uint32_t sum = 0;
                    uint8_t count = 0;
                    for (int i = 0; i < HR_BEAT_HISTORY; i++) {
                        if (d->beatIntervals[i] > 0) {
                            sum += d->beatIntervals[i];
                            count++;
                        }
                    }
                    if (count > 0) {
                        d->heartRate = 60000 / (sum / count);
                    }
                }
            }

            d->lastBeatTimestamp = timestamp;

            /* Calculate SpO2 from the AC peak values
             * R = (AC_red / DC_red) / (AC_ir / DC_ir)
             */
            if (d->irDcEstimate > 0 && d->redDcEstimate > 0 &&
                d->irAcMax > 0) {
                float r = (d->redAcMax / d->redDcEstimate) /
                          (d->irAcMax  / d->irDcEstimate);
                d->spo2 = (int32_t)(104.0f - 17.0f * r);
                if (d->spo2 < 80)  d->spo2 = 80;
                if (d->spo2 > 100) d->spo2 = 100;
                d->valid = 1;
            }

            /* Switch to trough searching */
            d->isPeakSearching = 0;
            d->irAcMin  = irAC;
            d->redAcMin = redAC;
        }
    } else {
        /* Searching for a negative trough */
        if (irAC < d->irAcMin) {
            d->irAcMin  = irAC;
            d->redAcMin = redAC;
        }
        /* Transition: signal starts rising (found trough) */
        if (irAC > d->irAcMin * 0.7f) {
            /* Trough found, switch back to peak searching */
            d->isPeakSearching = 1;
            d->irAcMax  = irAC;
            d->redAcMax = redAC;
        }
    }

    /* --- Timeout: if no beat for 3 seconds, invalidate --- */
    if (timestamp - d->lastBeatTimestamp > 3000) {
        d->valid = 0;
    }
}

/* ========================== UTILITY ========================== */

float LinearMap(float x, float inMin, float inMax, float outMin, float outMax)
{
    return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

float Constrain(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}
