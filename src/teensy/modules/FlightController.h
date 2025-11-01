/**
 * Flight Controller Module
 * Main control loop and stabilization logic
 */

#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <Arduino.h>
#include "Config.h"
#include "I2CComm.h"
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

#endif // FLIGHT_CONTROLLER_H
