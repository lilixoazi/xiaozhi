/**
 * @file    max30102.c
 * @brief   MAX30102 Heart Rate / SpO2 Sensor Driver
 *
 * Configuration:
 *   Mode:       SpO2 + HR (Red + IR LEDs)
 *   Sample rate: 100 Hz
 *   Pulse width: 411 us (18-bit resolution)
 *   ADC range:   2048 nA
 *   LED current: ~12.5 mA (typical for finger)
 *   FIFO:        Rolling average of 4 samples, almost-full = 28
 */

#include "max30102.h"

/* ========================== I2C HELPERS ========================== */

static uint8_t MAX30102_ReadReg(uint8_t reg, uint8_t *data)
{
    return HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, data, 1, 10);
}

static uint8_t MAX30102_WriteReg(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c1, MAX30102_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &data, 1, 10);
}

/* ========================== INIT ========================== */
uint8_t MAX30102_Init(void)
{
    uint8_t partId = 0;

    /* Verify part ID (expected: 0x15) */
    if (MAX30102_ReadReg(MAX30102_PART_ID, &partId) != HAL_OK) {
        return 1;
    }
    if (partId != 0x15) {
        return 2;
    }

    /* Reset device */
    MAX30102_Reset();
    HAL_Delay(10);

    /* --- FIFO Configuration ---
     * SMP_AVG[2:0] = 010 (average 4 samples)
     * FIFO_ROLLOVER = 0 (stop when full)
     * FIFO_A_FULL[3:0] = 28 (interrupt when 28 samples remain)
     */
    MAX30102_WriteReg(MAX30102_FIFO_CONFIG, 0x2F);

    /* --- Mode Configuration ---
     * SHDN  = 0 (active)
     * RESET = 0
     * MODE[2:0] = 011 (SpO2 mode: Red + IR)
     */
    MAX30102_WriteReg(MAX30102_MODE_CONFIG, 0x03);

    /* --- SpO2 Configuration ---
     * SPO2_ADC_RGE[1:0] = 11 (4096 nA range)
     * SPO2_SR[2:0]      = 011 (100 samples/sec)
     * LED_PW[1:0]       = 11 (411 us, 18-bit ADC)
     */
    MAX30102_WriteReg(MAX30102_SPO2_CONFIG, 0x77);

    /* --- LED Pulse Amplitude ---
     * LED1 (Red):  0x3F (~12.5 mA)
     * LED2 (IR):   0x3F (~12.5 mA)
     */
    MAX30102_WriteReg(MAX30102_LED1_PA, 0x3F);
    MAX30102_WriteReg(MAX30102_LED2_PA, 0x3F);

    /* --- Pilot LED: disable --- */
    MAX30102_WriteReg(MAX30102_PILOT_PA, 0x00);

    /* --- Multi-LED mode: slot 1 = RED, slot 2 = IR --- */
    MAX30102_WriteReg(MAX30102_MULTI_LED1, 0x01);
    MAX30102_WriteReg(MAX30102_MULTI_LED2, 0x02);

    /* --- Interrupts: enable FIFO almost full --- */
    MAX30102_WriteReg(MAX30102_INT_ENABLE1, 0x80);
    MAX30102_WriteReg(MAX30102_INT_ENABLE2, 0x00);

    return 0;
}

uint8_t MAX30102_Reset(void)
{
    uint8_t mode = 0x40;  /* RESET bit */
    if (MAX30102_WriteReg(MAX30102_MODE_CONFIG, mode) != HAL_OK) {
        return 1;
    }

    /* Wait for reset to complete (RESET bit self-clears) */
    uint32_t timeout = 100;
    do {
        HAL_Delay(1);
        MAX30102_ReadReg(MAX30102_MODE_CONFIG, &mode);
        if (--timeout == 0) return 2;
    } while (mode & 0x40);

    return 0;
}

/* ========================== FIFO READ ========================== */

/**
 * @brief  Read all available samples from the FIFO.
 *
 * Each sample is 6 bytes: 3 bytes IR + 3 bytes Red (MSB first, 18-bit each).
 */
uint8_t MAX30102_ReadFIFO(MAX30102_FIFO *fifo)
{
    uint8_t wrPtr = 0, rdPtr = 0;
    int16_t numSamples;

    MAX30102_ReadReg(MAX30102_FIFO_WR_PTR, &wrPtr);
    MAX30102_ReadReg(MAX30102_FIFO_RD_PTR, &rdPtr);

    numSamples = (int16_t)wrPtr - (int16_t)rdPtr;
    if (numSamples < 0) {
        numSamples += 32;  /* FIFO wrap-around */
    }

    if (numSamples == 0) {
        fifo->count = 0;
        return 0;
    }

    if (numSamples > 32) numSamples = 32;

    for (int i = 0; i < numSamples; i++) {
        uint8_t buf[6];
        if (HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, MAX30102_FIFO_DATA,
                             I2C_MEMADD_SIZE_8BIT, buf, 6, 20) != HAL_OK) {
            fifo->count = i;
            return 1;
        }

        /* 18-bit values: bits [17:16] stored in bottom bits of MSB */
        fifo->samples[i].ir  = ((uint32_t)(buf[0] & 0x03) << 16) |
                                ((uint32_t)buf[1] << 8) | buf[2];
        fifo->samples[i].red = ((uint32_t)(buf[3] & 0x03) << 16) |
                                ((uint32_t)buf[4] << 8) | buf[5];
    }

    fifo->count = (uint8_t)numSamples;
    return 0;
}

/* ========================== UTILITY ========================== */

uint8_t MAX30102_ReadTemp(float *temp)
{
    uint8_t intPart = 0, fracPart = 0;
    MAX30102_ReadReg(MAX30102_TEMP_INTEGER, &intPart);
    MAX30102_ReadReg(MAX30102_TEMP_FRACTION, &fracPart);
    *temp = (float)intPart + (float)fracPart * 0.0625f;
    return 0;
}

uint8_t MAX30102_GetPartID(uint8_t *id)
{
    return MAX30102_ReadReg(MAX30102_PART_ID, id);
}

void MAX30102_SetPulseAmplitude(uint8_t led, uint8_t amplitude)
{
    if (led == 1) {
        MAX30102_WriteReg(MAX30102_LED1_PA, amplitude);
    } else if (led == 2) {
        MAX30102_WriteReg(MAX30102_LED2_PA, amplitude);
    }
}
