/**
 * Motor Control Module - PWM Implementation
 * Classic ESC control using PWM signals (1000-2000µs)
 */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>
#include "Config.h"

// Motor outputs (PWM microseconds 1000-2000µs)
extern uint16_t motor_fl;  // Front Left
extern uint16_t motor_fr;  // Front Right
extern uint16_t motor_rr;  // Rear Right
extern uint16_t motor_rl;  // Rear Left

// Initialize PWM motor outputs
void setupMotors();

// Stop all motors (1000µs = motors off)
void stopAllMotors();

// Motor mixer for X-configuration quadcopter
// throttle: 0.0-1.0 (normalized)
// corrections: motor units (typically ±50 to ±150µs)
void motorMixer(float throttle, float roll_correction, float pitch_correction, float yaw_correction);

#endif // MOTOR_CONTROL_H
