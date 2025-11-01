/**
 * I2C Communication Module - Header
 * ESP32-S3 Master <-> Teensy 4.1 Slave
 */

#ifndef I2C_COMM_H
#define I2C_COMM_H

#include <Arduino.h>
#include <Wire.h>
#include "Config.h"

// Initialize I2C as master
void setupI2CMaster();

// Request current PID values from Teensy
bool requestPIDValues(PIDParams& params);

// Send new PID values to Teensy
bool sendPIDValues(const PIDParams& params);

// Command Teensy to save PID to SD card
bool savePIDToTeensy();

// Request armed/disarmed status from Teensy
bool requestArmedStatus(bool& isArmed);

// Request system health status (AHRS, RC, Armed)
bool requestSystemHealth(SystemHealth& health);

#endif // I2C_COMM_H
