/**
 * I2C2 Slave Communication Module - Header
 * Teensy 4.1 as I2C2 Slave for ESP32-S3 Master
 * Handles PID tuning commands
 */

#ifndef I2C2_SLAVE_H
#define I2C2_SLAVE_H

#include <Arduino.h>
#include <Wire.h>
#include "Config.h"
#include "SDStorage.h"
#include "PIDController.h"

// Current PID configuration
extern PIDConfig currentPIDConfig;

// Initialize I2C2 as slave
void setupI2C2Slave();

// I2C2 request handler (ESP32 requests data)
void onI2C2Request();

// I2C2 receive handler (ESP32 sends commands/data)
void onI2C2Receive(int numBytes);

// Apply PID config to active controllers
void applyPIDConfig();

#endif // I2C2_SLAVE_H
