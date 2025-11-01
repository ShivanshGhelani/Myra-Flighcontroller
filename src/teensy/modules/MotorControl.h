/**
 * Motor Control Module
 * Controls ESC PWM outputs and motor mixing
 */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>
#include "Config.h"

// Motor outputs (PWM values in microseconds)
extern uint16_t motor_fl;  // Front Left
extern uint16_t motor_fr;  // Front Right
extern uint16_t motor_rr;  // Rear Right
extern uint16_t motor_rl;  // Rear Left

// Initialize motor outputs
void setupMotors();

// Set motor PWM value
void setMotorPWM(uint8_t pin, uint16_t pulse_us);

// Stop all motors
void stopAllMotors();

// Motor mixer for X-configuration quadcopter
void motorMixer(float throttle, float roll_correction, float pitch_correction, float yaw_correction);

#endif // MOTOR_CONTROL_H
