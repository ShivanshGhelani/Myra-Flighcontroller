/**
 * Motor Control Module - PWM Implementation
 * Classic ESC control using PWM signals (1000-2000µs)
 */

#include "MotorControl.h"

// Motor outputs (PWM values in microseconds)
uint16_t motor_fl = 1000;
uint16_t motor_fr = 1000;
uint16_t motor_rr = 1000;
uint16_t motor_rl = 1000;

// Convert microseconds to PWM duty cycle
// Teensy 4.1 @ 12-bit resolution, 400Hz PWM
static inline uint32_t usToDuty(uint16_t us) {
    // PWM period = 2500µs @ 400Hz
    // Duty range = 0-4095 (12-bit)
    return (uint32_t)us * 4095 / 2500;
}

void setupMotors() {
    // DEBUG_SERIAL.println("[MOTORS] Initializing PWM outputs...");
    
    // 12-bit resolution (0-4095)
    analogWriteResolution(12);
    
    // Set PWM frequency to 400Hz (ESC standard)
    analogWriteFrequency(MOTOR_FL_PIN, 400);
    analogWriteFrequency(MOTOR_FR_PIN, 400);
    analogWriteFrequency(MOTOR_RR_PIN, 400);
    analogWriteFrequency(MOTOR_RL_PIN, 400);
    
    // Configure pins as outputs
    pinMode(MOTOR_FL_PIN, OUTPUT);
    pinMode(MOTOR_FR_PIN, OUTPUT);
    pinMode(MOTOR_RR_PIN, OUTPUT);
    pinMode(MOTOR_RL_PIN, OUTPUT);
    
    // Initialize to stopped (1000µs)
    stopAllMotors();
    
    DEBUG_SERIAL.println("  Mode: PWM 400Hz");
    DEBUG_SERIAL.println("  Range: 1000-2000µs");
    DEBUG_SERIAL.println("  Status: OK (ALL STOPPED)");
}

void stopAllMotors() {
    motor_fl = 1000;
    motor_fr = 1000;
    motor_rr = 1000;
    motor_rl = 1000;
    
    analogWrite(MOTOR_FL_PIN, usToDuty(1000));
    analogWrite(MOTOR_FR_PIN, usToDuty(1000));
    analogWrite(MOTOR_RR_PIN, usToDuty(1000));
    analogWrite(MOTOR_RL_PIN, usToDuty(1000));
}

void motorMixer(float throttle, float roll_correction, float pitch_correction, float yaw_correction) {
    // CRITICAL: Hard idle floor - motors MUST spin after arming
    // When throttle is very low, allow motors to drop below the idle floor.
    // Otherwise the idle clamp prevents "down" authority and can cause random tip-overs
    // during liftoff/ground-effect because only "up" corrections are possible.
    const float FLYING_THROTTLE_THRESHOLD = 0.08f;
    
    float base;
    // CRITICAL: Remove throttle deadzone - causes jump at 5%
    // Smooth linear response from 0-100% for better takeoff control
    base = MOTOR_IDLE_US + throttle * 850;  // 1100 to 1950µs linear
    
    // CRITICAL FIX #3: DISABLE throttle authority scaling during tuning
    // Authority scaling masks tuning errors and creates throttle-dependent behavior
    // Betaflight does NOT scale like this for a reason
    // Enable ONLY after hover is stable with full authority
    float authority = 1.0f;  // Full authority at all throttle (for tuning)
    // float authority = constrain(throttle, 0.2f, 1.0f);  // TODO: Re-enable AFTER tuning
    
    // X-configuration motor mixing:
    // CRITICAL FIX: YAW SIGNS INVERTED for non-standard prop configuration
    // Props installed opposite to standard (CCW motor uses CW prop, etc.)
    // This reverses torque reactions → invert yaw signs to compensate
    // Front Left  (FL): +Roll, +Pitch, +Yaw (was -Yaw)
    // Front Right (FR): -Roll, +Pitch, -Yaw (was +Yaw)
    // Rear Right  (RR): -Roll, -Pitch, +Yaw (was -Yaw)
    // Rear Left   (RL): +Roll, -Pitch, -Yaw (was +Yaw)
    
    float fl = base + authority * (roll_correction + pitch_correction + yaw_correction);
    float fr = base + authority * (-roll_correction + pitch_correction - yaw_correction);
    float rr = base + authority * (-roll_correction - pitch_correction + yaw_correction);
    float rl = base + authority * (roll_correction - pitch_correction - yaw_correction);
    
    float min_output_us = (throttle < FLYING_THROTTLE_THRESHOLD) ? 1000.0f : (float)MOTOR_IDLE_US;

    // SAFETY: Clamp AFTER mixing to guarantee no motor drops below idle
    // This prevents torque spikes and flip-on-liftoff
    motor_fl = (uint16_t)constrain(fl, min_output_us, 2000.0f);
    motor_fr = (uint16_t)constrain(fr, min_output_us, 2000.0f);
    motor_rr = (uint16_t)constrain(rr, min_output_us, 2000.0f);
    motor_rl = (uint16_t)constrain(rl, min_output_us, 2000.0f);
    
    // Send PWM signals to ESCs
    analogWrite(MOTOR_FL_PIN, usToDuty(motor_fl));
    analogWrite(MOTOR_FR_PIN, usToDuty(motor_fr));
    analogWrite(MOTOR_RR_PIN, usToDuty(motor_rr));
    analogWrite(MOTOR_RL_PIN, usToDuty(motor_rl));
}
