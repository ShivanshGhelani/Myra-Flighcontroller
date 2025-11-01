/**
 * I2C Communication Module
 * Receives AHRS data from Arduino Nano via I2C
 */

#ifndef I2C_COMM_H
#define I2C_COMM_H

#include <Arduino.h>
#include <Wire.h>
#include "Config.h"

// AHRS Data from Nano
extern volatile float ahrs_roll;
extern volatile float ahrs_pitch;
extern volatile float ahrs_yaw;
extern volatile bool ahrs_updated;
extern volatile uint32_t ahrs_count;

// Initialize I2C communication
void setupI2C();

// I2C receive interrupt handler
void onI2CReceive(int numBytes);

#endif // I2C_COMM_H
