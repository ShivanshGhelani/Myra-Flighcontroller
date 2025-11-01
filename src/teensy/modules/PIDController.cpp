/**
 * PID Controller Module - Implementation
 */

#include "PIDController.h"

// PID Controller Instances
PIDController pid_roll = {ROLL_KP, ROLL_KI, ROLL_KD, 0, 0, 0, PID_ROLL_MAX, PID_INTEGRAL_MAX};
PIDController pid_pitch = {PITCH_KP, PITCH_KI, PITCH_KD, 0, 0, 0, PID_PITCH_MAX, PID_INTEGRAL_MAX};
PIDController pid_yaw = {YAW_KP, YAW_KI, YAW_KD, 0, 0, 0, PID_YAW_MAX, PID_INTEGRAL_MAX};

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

float pidCompute(PIDController* pid, float setpoint, float measured, float dt) {
    // Calculate error
    float error = setpoint - measured;
    
    // Proportional term
    float p_term = pid->kp * error;
    
    // Integral term with anti-windup
    pid->integral += error * dt;
    if (pid->integral > pid->max_integral) pid->integral = pid->max_integral;
    if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;
    float i_term = pid->ki * pid->integral;
    
    // Derivative term
    float d_term = pid->kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;
    
    // Combine PID terms
    pid->output = p_term + i_term + d_term;
    
    // Saturate output
    if (pid->output > pid->max_output) pid->output = pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;
    
    return pid->output;
}

void pidReset(PIDController* pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}

void pidResetAll() {
    pidReset(&pid_roll);
    pidReset(&pid_pitch);
    pidReset(&pid_yaw);
}
