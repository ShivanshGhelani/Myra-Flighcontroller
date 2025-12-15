/**
 * PID Controller Module
 * Implements PID control for Roll, Pitch, and Yaw
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>
#include "Config.h"

// PID Controller Structure
struct PIDController {
    float kp, ki, kd;           // PID gains
    float integral;             // Integral accumulator
    float prev_error;           // Previous error for derivative
    float output;               // PID output
    float lastOutput;           // Last output (for diagnostics)
    float max_output;           // Output saturation limit
    float max_integral;         // Integral windup limit
};

// PID Controllers (external references)
extern PIDController pid_roll;
extern PIDController pid_pitch;
extern PIDController pid_yaw;

// Initialize PID controllers
void setupPID();

// Compute PID output
// gyro_rate: Angular velocity for D-on-measurement (deg/s)
//            Real FCs use D-on-gyro, NOT D-on-error
float pidCompute(PIDController* pid, float setpoint, float measured, 
                 float dt, bool flying, float gyro_rate);

// Reset PID controller
void pidReset(PIDController* pid);

// Reset all PID controllers
void pidResetAll();

#endif // PID_CONTROLLER_H
