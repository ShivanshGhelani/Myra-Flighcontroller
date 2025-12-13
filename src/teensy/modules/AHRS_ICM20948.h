/**
 * AHRS Module for ICM-20948 with DMP
 * Hardware-accelerated 9DOF sensor fusion @ 200Hz
 * Using SparkFun ICM-20948 library with Digital Motion Processor
 */

#ifndef AHRS_ICM20948_H
#define AHRS_ICM20948_H

#include <Arduino.h>
#include <Wire.h>
#include "ICM_20948.h"  // SparkFun DMP library

// Configuration
#define AHRS_SAMPLE_RATE    200.0f     // Hz (DMP hardware rate)

// DMP sensor instance
extern ICM_20948_I2C myICM;

// Sensor data
extern float ahrs_roll, ahrs_pitch, ahrs_yaw;
extern bool ahrs_updated;

// Quaternion from DMP
extern float q0, q1, q2, q3;

// Raw accelerometer (for altitude fusion)
extern float accel_x, accel_y, accel_z;  // in g

// Function prototypes
bool setupAHRS();
void updateAHRS();
void quaternionToEuler(float q0, float q1, float q2, float q3, 
                       float &roll, float &pitch, float &yaw);

#endif // AHRS_ICM20948_H
