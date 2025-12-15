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
I2CResult requestPIDValues(PIDParams& params);

// Send new PID values to Teensy
bool sendPIDValues(const PIDParams& params);

// Command Teensy to save PID to SD card
bool savePIDToTeensy();

// Request armed/disarmed status from Teensy (DEPRECATED - use requestTelemetryStatus)
bool requestArmedStatus(bool& isArmed);

// Request system health status (AHRS, RC, Armed)
I2CResult requestSystemHealth(SystemHealth& health);

// Request sensor data (GPS, altitude, temperature)
I2CResult requestSensorData(SensorData& sensors);

// Request atomic telemetry status (armed, AHRS, RC, GPS) - SINGLE SOURCE OF TRUTH
I2CResult requestTelemetryStatus(TelemetryStatus& status);

#endif // I2C_COMM_H
