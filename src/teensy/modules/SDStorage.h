/**
 * SD Card Storage Module - Header
 * Stores and retrieves PID configuration
 */

#ifndef SD_STORAGE_H
#define SD_STORAGE_H

#include <Arduino.h>
#include <SD.h>
#include "Config.h"

// PID Parameters structure - Cascaded Control
// Outer loop: Angle → Rate (P or PI only)
// Inner loop: Rate → Motor torque (full PID)
struct PIDConfig {
    // Angle loop (outer) - Roll/Pitch only
    float angle_kp;          // Angle P gain (deg/s per deg)
    float angle_ki;          // Angle I gain (optional, usually 0)
    
    // Rate loop (inner) - Roll/Pitch/Yaw
    float rate_kp_roll_pitch;   // Rate P gain
    float rate_ki_roll_pitch;   // Rate I gain
    float rate_kd_roll_pitch;   // Rate D gain
    float yaw_rate_kp;          // Yaw rate P gain
    float yaw_rate_ki;          // Yaw rate I gain
    float yaw_rate_kd;          // Yaw rate D gain
    
    float dt;                   // Control loop period
};

// Initialize SD card
bool setupSDCard();

// Load PID configuration from SD card
bool loadPIDConfig(PIDConfig& config);

// Save PID configuration to SD card
bool savePIDConfig(const PIDConfig& config);

// Diagnostic: Read and display what's actually stored on SD card
void readAndDisplaySDCard();

#endif // SD_STORAGE_H
