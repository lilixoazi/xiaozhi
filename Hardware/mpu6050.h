/**
 * @file    mpu6050.h
 * @brief   MPU6050 6-Axis IMU Driver (I2C)
 *          With Kalman filter for pitch/roll angle estimation.
 */

#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"
#include "kalman.h"

/* ========================== I2C ADDRESS ========================== */
#define MPU6050_ADDR        0xD0    /* 0x68 << 1 */

/* ========================== REGISTER MAP ========================== */
#define MPU6050_SMPLRT_DIV   0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_PWR_MGMT1    0x6B
#define MPU6050_WHO_AM_I     0x75

#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_TEMP_OUT_H   0x41
#define MPU6050_GYRO_XOUT_H  0x43

/* ========================== DATA STRUCTS ========================== */

/** Raw sensor readings (16-bit ADC values) */
typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t temp;
} MPU6050_Raw;

/** Physical unit readings */
typedef struct {
    float ax, ay, az;       /* m/s^2  */
    float gx, gy, gz;       /* deg/s  */
    float temp;              /* Celsius */
} MPU6050_Data;

/** Final result with Kalman-filtered angles */
typedef struct {
    float pitch;            /* Kalman-filtered pitch (deg) */
    float roll;             /* Kalman-filtered roll  (deg) */
    float gx, gy, gz;       /* Raw gyro rates (deg/s)      */
    float ax, ay, az;       /* Raw accel (m/s^2)          */
    float temp;             /* Temperature (C)             */
} MPU6050_Result;

/* ========================== API ========================== */
uint8_t MPU6050_Init(void);
void    MPU6050_ReadRaw(MPU6050_Raw *raw);
void    MPU6050_RawToData(MPU6050_Raw *raw, MPU6050_Data *data);
void    MPU6050_GetAngles(MPU6050_Data *data, MPU6050_Result *result, float dt);
void    MPU6050_GetAccelAngles(MPU6050_Data *data, float *pitch, float *roll);

#endif /* __MPU6050_H */
