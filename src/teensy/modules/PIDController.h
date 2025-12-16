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
    float d_filtered;           // Filtered derivative (for noisy gyros with large props)
    float output;               // PID output
    float lastOutput;           // Last output (for diagnostics)
    float max_output;           // Output saturation limit
    float max_integral;         // Integral windup limit
};

// Angle loop globals (outer loop - simple P/PI)
extern float angle_loop_kp;
extern float angle_loop_ki;

// PID Controllers (external references) - RATE LOOP (inner loop)
extern PIDController pid_roll_rate;
extern PIDController pid_pitch_rate;
extern PIDController pid_yaw_rate;

// Initialize PID controllers
void setupPID();

// Compute PID output for RATE LOOP
// setpoint: Desired rate (deg/s)
// gyro_rate: Measured rate from gyro (deg/s) - used for error AND D-term
// dt: Time step (seconds)
// flying: Enable integral only when flying
float pidCompute(PIDController* pid, float setpoint, float gyro_rate, 
                 float dt, bool flying);

// Reset PID controller
void pidReset(PIDController* pid);

// Reset all PID controllers
void pidResetAll();

#endif // PID_CONTROLLER_H
