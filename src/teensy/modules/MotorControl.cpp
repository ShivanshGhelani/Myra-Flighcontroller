/**
 * Motor Control Module - Implementation
 */

#include "MotorControl.h"

// Motor outputs (PWM values in microseconds)
uint16_t motor_fl = MOTOR_MIN;  // Front Left
uint16_t motor_fr = MOTOR_MIN;  // Front Right
uint16_t motor_rr = MOTOR_MIN;  // Rear Right
uint16_t motor_rl = MOTOR_MIN;  // Rear Left

void setupMotors() {
    DEBUG_SERIAL.println("[MOTORS] Initializing ESC outputs...");
    
    // Configure motor pins as outputs with PWM (ESC requires 50-490Hz)
    analogWriteFrequency(MOTOR_FL_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_FR_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_RR_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_RL_PIN, MOTOR_FREQ);
    
    analogWriteResolution(16);  // 16-bit resolution for smooth control
    
    pinMode(MOTOR_FL_PIN, OUTPUT);
    pinMode(MOTOR_FR_PIN, OUTPUT);
    pinMode(MOTOR_RR_PIN, OUTPUT);
    pinMode(MOTOR_RL_PIN, OUTPUT);
    
    // Set all motors to minimum (safety)
    stopAllMotors();
    
    DEBUG_SERIAL.print("  Frequency: ");
    DEBUG_SERIAL.print(MOTOR_FREQ);
    DEBUG_SERIAL.println(" Hz");
    DEBUG_SERIAL.println("  Status: OK (ALL STOPPED)");
}

void setMotorPWM(uint8_t pin, uint16_t pulse_us) {
    // Convert microseconds (1000-2000) to 16-bit PWM value
    // PWM period = 1/MOTOR_FREQ seconds = 1000000/MOTOR_FREQ microseconds
    uint32_t period_us = 1000000 / MOTOR_FREQ;
    uint32_t duty = ((uint32_t)pulse_us * 65536) / period_us;
    analogWrite(pin, duty);
}

void stopAllMotors() {
    motor_fl = MOTOR_MIN;
    motor_fr = MOTOR_MIN;
    motor_rr = MOTOR_MIN;
    motor_rl = MOTOR_MIN;
    
    setMotorPWM(MOTOR_FL_PIN, MOTOR_MIN);
    setMotorPWM(MOTOR_FR_PIN, MOTOR_MIN);
    setMotorPWM(MOTOR_RR_PIN, MOTOR_MIN);
    setMotorPWM(MOTOR_RL_PIN, MOTOR_MIN);
}

void motorMixer(float throttle, float roll_correction, float pitch_correction, float yaw_correction) {
    // Convert throttle (0.0-1.0) to PWM range (1000-2000μs)
    float base_throttle = MOTOR_MIN + (throttle * (MOTOR_MAX - MOTOR_MIN));
    
    // X-configuration motor mixing:
    // Front Left  (FL): +Roll, +Pitch, -Yaw
    // Front Right (FR): -Roll, +Pitch, +Yaw
    // Rear Right  (RR): -Roll, -Pitch, -Yaw
    // Rear Left   (RL): +Roll, -Pitch, +Yaw
    
    float fl = base_throttle + roll_correction + pitch_correction - yaw_correction;
    float fr = base_throttle - roll_correction + pitch_correction + yaw_correction;
    float rr = base_throttle - roll_correction - pitch_correction - yaw_correction;
    float rl = base_throttle + roll_correction - pitch_correction + yaw_correction;
    
    // Constrain motor values to valid ESC range
    motor_fl = constrain((uint16_t)fl, MOTOR_MIN, MOTOR_MAX);
    motor_fr = constrain((uint16_t)fr, MOTOR_MIN, MOTOR_MAX);
    motor_rr = constrain((uint16_t)rr, MOTOR_MIN, MOTOR_MAX);
    motor_rl = constrain((uint16_t)rl, MOTOR_MIN, MOTOR_MAX);
    
    // Send PWM signals to ESCs
    setMotorPWM(MOTOR_FL_PIN, motor_fl);
    setMotorPWM(MOTOR_FR_PIN, motor_fr);
    setMotorPWM(MOTOR_RR_PIN, motor_rr);
    setMotorPWM(MOTOR_RL_PIN, motor_rl);
}
