/**
 * Flight Controller Module
 * Main control loop and stabilization logic
 */

#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <Arduino.h>
#include "Config.h"
#include "AHRS_ICM20948.h"
#include "MS5611.h"
#include "GPS.h"
#include "RCInput.h"
#include "PIDController.h"
#include "MotorControl.h"

// Initialize flight controller
void setupFlightController();

// Main control loop (runs at 100Hz)
void controlLoop();

// Check RC timeouts
void checkRCTimeouts();

// Print one-line status
void printStatus();

// Get current fused altitude (AGL - Above Ground Level)
float getFusedAltitude();

#endif // FLIGHT_CONTROLLER_H
