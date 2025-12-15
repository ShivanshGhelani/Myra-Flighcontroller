/**
 * PID Controller Module - Implementation
 */

#include "PIDController.h"

// PID Controller Instances
PIDController pid_roll = {ROLL_KP, ROLL_KI, ROLL_KD, 0, 0, 0, 0, PID_ROLL_MAX, PID_INTEGRAL_MAX};
PIDController pid_pitch = {PITCH_KP, PITCH_KI, PITCH_KD, 0, 0, 0, 0, PID_PITCH_MAX, PID_INTEGRAL_MAX};
PIDController pid_yaw = {YAW_KP, YAW_KI, YAW_KD, 0, 0, 0, 0, PID_YAW_MAX, PID_INTEGRAL_MAX};

void setupPID() {
    DEBUG_SERIAL.println("[PID] Initializing controllers...");
    DEBUG_SERIAL.print("  Roll:  Kp=");
    DEBUG_SERIAL.print(ROLL_KP, 2);
    DEBUG_SERIAL.print(" Ki=");
    DEBUG_SERIAL.print(ROLL_KI, 3);
    DEBUG_SERIAL.print(" Kd=");
    DEBUG_SERIAL.println(ROLL_KD, 2);
    
    DEBUG_SERIAL.print("  Pitch: Kp=");
    DEBUG_SERIAL.print(PITCH_KP, 2);
    DEBUG_SERIAL.print(" Ki=");
    DEBUG_SERIAL.print(PITCH_KI, 3);
    DEBUG_SERIAL.print(" Kd=");
    DEBUG_SERIAL.println(PITCH_KD, 2);
    
    DEBUG_SERIAL.print("  Yaw:   Kp=");
    DEBUG_SERIAL.print(YAW_KP, 2);
    DEBUG_SERIAL.print(" Ki=");
    DEBUG_SERIAL.print(YAW_KI, 2);
    DEBUG_SERIAL.print(" Kd=");
    DEBUG_SERIAL.println(YAW_KD, 2);
    
    DEBUG_SERIAL.println("  Status: OK");
}

float pidCompute(PIDController* pid, float setpoint, float measured, 
                 float dt, bool flying, float gyro_rate) {
    // Calculate error
    float error = setpoint - measured;
    
    // Proportional term
    float p_term = pid->kp * error;
    
    // Integral term with anti-windup and bleed when not flying
    if (flying) {
        pid->integral += error * dt;
        if (pid->integral > pid->max_integral) pid->integral = pid->max_integral;
        if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;
    } else {
        // Bleed off integral when not flying (prevents windup at idle)
        // 0.98^100 ≈ 0.13 after 1 second @ 100Hz (gentler than 0.9)
        pid->integral *= 0.98f;
    }
    float i_term = pid->ki * pid->integral;
    
    // Derivative term: D-on-measurement (gyro rate), NOT D-on-error
    // This eliminates derivative kick from setpoint changes
    // Negative sign: increasing rate opposes increasing error
    float d_term = -pid->kd * gyro_rate;
    
    // Track error for diagnostics (not used in computation anymore)
    pid->prev_error = error;
    
    // Combine PID terms
    pid->output = p_term + i_term + d_term;
    
    // Saturate output
    if (pid->output > pid->max_output) pid->output = pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;
    
    // Store for diagnostics
    pid->lastOutput = pid->output;
    
    return pid->output;
}

void pidReset(PIDController* pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
    pid->lastOutput = 0.0f;
}

void pidResetAll() {
    pidReset(&pid_roll);
    pidReset(&pid_pitch);
    pidReset(&pid_yaw);
}
