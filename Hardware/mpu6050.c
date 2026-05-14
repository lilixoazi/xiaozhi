/**
 * @file    mpu6050.c
 * @brief   MPU6050 6-Axis IMU Driver with Kalman Filter Angle Estimation
 *
 * Configuration:
 *   Accelerometer: +/- 2g  (sensitivity: 16384 LSB/g)
 *   Gyroscope:     +/- 250 deg/s (sensitivity: 131 LSB/(deg/s))
 *   Sample rate:   1kHz (SMPLRT_DIV = 0)
 */

#include "mpu6050.h"
#include <math.h>

/* ========================== LOCAL KALMAN FILTERS ========================== */
static KalmanFilter kf_pitch;
static KalmanFilter kf_roll;
static uint8_t kf_initialized = 0;

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ========================== I2C HELPERS ========================== */

static uint8_t MPU6050_ReadByte(uint8_t reg, uint8_t *data)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, data, 1, 10);
}

static uint8_t MPU6050_WriteByte(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &data, 1, 10);
}

static uint8_t MPU6050_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, 10);
}

/* ========================== INIT ========================== */
uint8_t MPU6050_Init(void)
{
    uint8_t whoami = 0;
    HAL_Delay(10);

    /* Check WHO_AM_I (expected: 0x68) */
    if (MPU6050_ReadByte(MPU6050_WHO_AM_I, &whoami) != HAL_OK) {
        return 1;
    }
    if (whoami != 0x68) {
        return 2;
    }

    /* Wake up device (clear sleep bit) */
    MPU6050_WriteByte(MPU6050_PWR_MGMT1, 0x00);
    HAL_Delay(100);

    /* Sample rate divider: 0 => 1kHz sample rate */
    MPU6050_WriteByte(MPU6050_SMPLRT_DIV, 0x00);

    /* Digital low-pass filter: DLPF_CFG = 3 (44Hz bandwidth for accel, 42Hz for gyro) */
    MPU6050_WriteByte(MPU6050_CONFIG, 0x03);

    /* Gyroscope range: +/- 250 deg/s */
    MPU6050_WriteByte(MPU6050_GYRO_CONFIG, 0x00);

    /* Accelerometer range: +/- 2g */
    MPU6050_WriteByte(MPU6050_ACCEL_CONFIG, 0x00);

    /* Initialize Kalman filters for pitch and roll */
    Kalman_Init(&kf_pitch, 0.001f, 0.003f, 0.03f);
    Kalman_Init(&kf_roll,  0.001f, 0.003f, 0.03f);
    kf_initialized = 0;  /* Will be set after first accel reading */

    return 0;
}

/* ========================== RAW DATA ========================== */
void MPU6050_ReadRaw(MPU6050_Raw *raw)
{
    uint8_t buf[14];
    if (MPU6050_ReadMulti(MPU6050_ACCEL_XOUT_H, buf, 14) != HAL_OK) {
        return;
    }

    raw->ax   = (int16_t)((buf[0]  << 8) | buf[1]);
    raw->ay   = (int16_t)((buf[2]  << 8) | buf[3]);
    raw->az   = (int16_t)((buf[4]  << 8) | buf[5]);
    raw->temp = (int16_t)((buf[6]  << 8) | buf[7]);
    raw->gx   = (int16_t)((buf[8]  << 8) | buf[9]);
    raw->gy   = (int16_t)((buf[10] << 8) | buf[11]);
    raw->gz   = (int16_t)((buf[12] << 8) | buf[13]);
}

/* ========================== UNIT CONVERSION ========================== */
void MPU6050_RawToData(MPU6050_Raw *raw, MPU6050_Data *data)
{
    /* Accelerometer: +/-2g, 16384 LSB/g -> convert to m/s^2 */
    data->ax = raw->ax / 16384.0f * 9.80665f;
    data->ay = raw->ay / 16384.0f * 9.80665f;
    data->az = raw->az / 16384.0f * 9.80665f;

    /* Gyroscope: +/-250 deg/s, 131 LSB/(deg/s) */
    data->gx = raw->gx / 131.0f;
    data->gy = raw->gy / 131.0f;
    data->gz = raw->gz / 131.0f;

    /* Temperature: TEMP_degC = TEMP_OUT / 340.0 + 36.53 */
    data->temp = raw->temp / 340.0f + 36.53f;
}

/* ========================== ACCELEROMETER ANGLES ========================== */

/**
 * @brief  Compute pitch and roll from accelerometer only.
 *         Pitch: rotation around Y-axis
 *         Roll:  rotation around X-axis
 */
void MPU6050_GetAccelAngles(MPU6050_Data *data, float *pitch, float *roll)
{
    float ax = data->ax;
    float ay = data->ay;
    float az = data->az;

    /* Atan2 gives angle in radians; convert to degrees.
     * Pitch uses the X-Z plane projection.
     * Roll uses the Y-Z plane projection.
     */
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    *roll  = atan2f( ay, sqrtf(ax * ax + az * az)) * 57.29578f;
}

/* ========================== KALMAN-FILTERED ANGLES ========================== */

/**
 * @brief  Fuse accelerometer and gyroscope data using Kalman filter.
 * @param  data:   Physical-unit sensor readings
 * @param  result: Output with filtered angles and raw data
 * @param  dt:     Time step in seconds since last call
 */
void MPU6050_GetAngles(MPU6050_Data *data, MPU6050_Result *result, float dt)
{
    float accelPitch, accelRoll;

    /* Get reference angles from accelerometer */
    MPU6050_GetAccelAngles(data, &accelPitch, &accelRoll);

    /* On first call, initialize Kalman state with accel angle */
    if (!kf_initialized) {
        kf_pitch.angle = accelPitch;
        kf_roll.angle  = accelRoll;
        kf_initialized = 1;
    }

    /* Kalman update: gyro rate as prediction, accel angle as measurement */
    result->pitch = Kalman_Update(&kf_pitch, accelPitch, data->gy, dt);
    result->roll  = Kalman_Update(&kf_roll,  accelRoll,  data->gx, dt);

    /* Copy raw data to result */
    result->gx   = data->gx;
    result->gy   = data->gy;
    result->gz   = data->gz;
    result->ax   = data->ax;
    result->ay   = data->ay;
    result->az   = data->az;
    result->temp = data->temp;
}
