/**
 * AHRS Module for ICM-20948
 * Madgwick 9DOF sensor fusion running on Teensy 4.1
 * Ported from Arduino Nano 33 BLE implementation
 */

#ifndef AHRS_ICM20948_H
#define AHRS_ICM20948_H

#include <Arduino.h>
#include <Wire.h>

// Configuration
#define ICM20948_ADDRESS    0x69
#define AHRS_SAMPLE_RATE    100.0f     // Hz
#define AHRS_BETA           0.3f        // Madgwick filter gain
#define MAG_REJECTION_THRESHOLD 1.5f    // rad/s
#define MAG_UPDATE_RATE_MS  50          // 20Hz max

// ICM-20948 Registers
// Bank Selection Register (accessible from all banks)
#define ICM_REG_BANK_SEL    0x7F

// Bank 0 Registers
#define ICM_WHO_AM_I        0x00
#define ICM_USER_CTRL       0x03
#define ICM_PWR_MGMT_1      0x06
#define ICM_PWR_MGMT_2      0x07
#define ICM_INT_PIN_CFG     0x0F
#define ICM_GYRO_CONFIG_1   0x01
#define ICM_ACCEL_CONFIG    0x14
#define ICM_ACCEL_SMPLRT_DIV_1  0x10
#define ICM_ACCEL_SMPLRT_DIV_2  0x11
#define ICM_ACCEL_XOUT_H    0x2D
#define ICM_GYRO_XOUT_H     0x33
#define ICM_TEMP_OUT_H      0x39

// Bank 0 - External Sensor Data (mag data stored here)
#define ICM_EXT_SLV_SENS_DATA_00  0x3B
#define ICM_EXT_SLV_SENS_DATA_01  0x3C
#define ICM_EXT_SLV_SENS_DATA_02  0x3D
#define ICM_EXT_SLV_SENS_DATA_03  0x3E
#define ICM_EXT_SLV_SENS_DATA_04  0x3F
#define ICM_EXT_SLV_SENS_DATA_05  0x40
#define ICM_EXT_SLV_SENS_DATA_06  0x41
#define ICM_EXT_SLV_SENS_DATA_07  0x42

// Bank 3 Registers - I2C Master Configuration
#define ICM_I2C_MST_CTRL    0x01
#define ICM_I2C_SLV0_ADDR   0x03
#define ICM_I2C_SLV0_REG    0x04
#define ICM_I2C_SLV0_CTRL   0x05
#define ICM_I2C_SLV0_DO     0x06

// AK09916 Magnetometer Registers (accessed via I2C Master)
#define AK09916_ADDRESS     0x0C
#define AK_WIA2             0x01    // WHO_AM_I (should be 0x09)
#define AK_ST1              0x10    // Status 1
#define AK_HXL              0x11    // X-axis data low
#define AK_HXH              0x12    // X-axis data high
#define AK_HYL              0x13    // Y-axis data low
#define AK_HYH              0x14    // Y-axis data high
#define AK_HZL              0x15    // Z-axis data low
#define AK_HZH              0x16    // Z-axis data high
#define AK_ST2              0x18    // Status 2
#define AK_CNTL2            0x31    // Control 2
#define AK_CNTL3            0x32    // Control 3

// Sensor data
extern float ahrs_roll, ahrs_pitch, ahrs_yaw;
extern bool ahrs_updated;
extern bool ahrs_mag_valid;

// Magnetometer raw data (cached from last read)
extern float cached_mx, cached_my, cached_mz;

// Quaternion
extern float q0, q1, q2, q3;

// Function prototypes
bool setupAHRS();
void updateAHRS();
void calibrateGyro();
float invSqrt(float x);
void madgwickUpdate(float gx, float gy, float gz, float ax, float ay, float az, 
                    float mx, float my, float mz, float dt);
void quaternionToEuler(float q0, float q1, float q2, float q3, 
                       float &roll, float &pitch, float &yaw);
                       
// I2C helpers
uint8_t readICMRegister(uint8_t reg);
void writeICMRegister(uint8_t reg, uint8_t value);
bool readICMData(int16_t &ax, int16_t &ay, int16_t &az, 
                 int16_t &gx, int16_t &gy, int16_t &gz);
                 
// Magnetometer functions
bool setupMagnetometer();
bool readMagData(int16_t &mx, int16_t &my, int16_t &mz);

// Bank selection
void selectBank(uint8_t bank);

#endif // AHRS_ICM20948_H
