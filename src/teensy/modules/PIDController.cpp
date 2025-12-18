/**
 * PID Controller Module - Implementation
 */

#include "PIDController.h"

// Angle loop globals (outer loop)
float angle_loop_kp = ANGLE_KP;
float angle_loop_ki = ANGLE_KI;

// PID Controller Instances - RATE LOOP (inner loop)
PIDController pid_roll_rate = {RATE_KP_ROLL_PITCH, RATE_KI_ROLL_PITCH, RATE_KD_ROLL_PITCH, 0, 0, 0, 0, 0, PID_RATE_MAX, PID_INTEGRAL_MAX};
PIDController pid_pitch_rate = {RATE_KP_ROLL_PITCH, RATE_KI_ROLL_PITCH, RATE_KD_ROLL_PITCH, 0, 0, 0, 0, 0, PID_RATE_MAX, PID_INTEGRAL_MAX};
PIDController pid_yaw_rate = {YAW_RATE_KP, YAW_RATE_KI, YAW_RATE_KD, 0, 0, 0, 0, 0, PID_YAW_MAX, PID_INTEGRAL_MAX};

void setupPID() {}
float pidCompute(PIDController* pid, float setpoint, float gyro_rate, 
                 float dt, bool flying) {
    // Calculate error (setpoint and gyro_rate both in deg/s)
    float error = setpoint - gyro_rate;
    
    // Proportional term
    float p_term = pid->kp * error;
    
    // Derivative term: D-on-measurement (gyro rate), NOT D-on-error
    // CRITICAL FIX: Gyro is already filtered in FlightController.cpp (alpha=0.3)
    // Double filtering causes excessive phase lag → oscillation → flip
    // Use raw gyro rate directly (already filtered upstream)
    pid->d_filtered = gyro_rate;  // No additional filtering
    float d_term = -pid->kd * pid->d_filtered;  // Negative: increasing rate opposes error
    
    // Combine P and D first
    pid->output = p_term + d_term;
    
    // Check if output is saturated BEFORE adding integral
    bool saturated = (fabs(pid->output) >= pid->max_output);
    
    // Integral term with anti-windup coupling
    // Only accumulate when flying AND not saturated (prevents hidden windup)
    if (flying && !saturated) {
        pid->integral += error * dt;
        // Clamp integral to prevent excessive accumulation
        pid->integral = constrain(pid->integral, -pid->max_integral, pid->max_integral);
    } else if (!flying) {
        // CRITICAL FIX: Zero immediately on disarm (was slow decay)
        // Prevents stale integral from previous flight causing pitch/roll on liftoff
        pid->integral = 0.0f;
    }
    // If saturated, integral is frozen (no growth, no bleed)
    
    float i_term = pid->ki * pid->integral;
    
    // Add integral term
    pid->output += i_term;
    
    // Final output saturation
    pid->output = constrain(pid->output, -pid->max_output, pid->max_output);
    
    // Track error for diagnostics
    pid->prev_error = error;
    pid->lastOutput = pid->output;
    
    return pid->output;
}

void pidReset(PIDController* pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->d_filtered = 0.0f;
    pid->output = 0.0f;
    pid->lastOutput = 0.0f;
}

void pidResetAll() {
    pidReset(&pid_roll_rate);
    pidReset(&pid_pitch_rate);
    pidReset(&pid_yaw_rate);
}
