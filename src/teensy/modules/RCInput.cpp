/**
 * RC Input Module - Implementation
 */

#include "RCInput.h"

// RC Input Data (PWM pulse widths in microseconds)
volatile uint16_t rc_channels[10] = {RC_MID_PULSE, RC_MID_PULSE, RC_MIN_PULSE, 
                                      RC_MID_PULSE, RC_MIN_PULSE, RC_MIN_PULSE,
                                      RC_MIN_PULSE, RC_MIN_PULSE, RC_MID_PULSE, RC_MID_PULSE};
volatile uint32_t rc_last_update[10] = {0};
volatile bool rc_valid[10] = {false};

// RC interrupt state tracking
volatile uint32_t rc_start_time[10] = {0};

// RC input mapped values
float rc_roll_input = 0.0f;
float rc_pitch_input = 0.0f;
float rc_yaw_input = 0.0f;
float rc_throttle_input = 0.0f;

void setupRC() {
    DEBUG_SERIAL.println("[RC] Initializing FlySky FSi6X...");
    
    // Configure all RC input pins
    const uint8_t rc_pins[10] = {RC_CH1_PIN, RC_CH2_PIN, RC_CH3_PIN, RC_CH4_PIN, RC_CH5_PIN,
                                  RC_CH6_PIN, RC_CH7_PIN, RC_CH8_PIN, RC_CH9_PIN, RC_CH10_PIN};
    
    void (*isr_functions[10])() = {rcCh1ISR, rcCh2ISR, rcCh3ISR, rcCh4ISR, rcCh5ISR,
                                    rcCh6ISR, rcCh7ISR, rcCh8ISR, rcCh9ISR, rcCh10ISR};
    
    for (int i = 0; i < 10; i++) {
        pinMode(rc_pins[i], INPUT);
        attachInterrupt(digitalPinToInterrupt(rc_pins[i]), isr_functions[i], CHANGE);
    }
    
    DEBUG_SERIAL.println("  Status: OK (10 channels)");
}

void rcInterruptHandler(uint8_t channel) {
    // Map channel to pin
    const uint8_t rc_pins[10] = {RC_CH1_PIN, RC_CH2_PIN, RC_CH3_PIN, RC_CH4_PIN, RC_CH5_PIN,
                                  RC_CH6_PIN, RC_CH7_PIN, RC_CH8_PIN, RC_CH9_PIN, RC_CH10_PIN};
    
    uint8_t pin = rc_pins[channel];
    uint32_t now = micros();
    
    if (digitalRead(pin) == HIGH) {
        // Rising edge - start timing
        rc_start_time[channel] = now;
    } else {
        // Falling edge - calculate pulse width
        if (rc_start_time[channel] > 0) {
            uint32_t pulse_width = now - rc_start_time[channel];
            
            // Validate pulse width (typical RC range: 800-2200μs, we accept 500-2500μs)
            if (pulse_width >= 500 && pulse_width <= 2500) {
                rc_channels[channel] = pulse_width;
                rc_last_update[channel] = now;
                rc_valid[channel] = true;
            }
            
            rc_start_time[channel] = 0;
        }
    }
}

void updateRCInputs() {
    // Map RC channels to flight inputs
    // Roll: CH1 (1000-2000μs) -> (-1.0 to +1.0)
    rc_roll_input = (rc_channels[0] - RC_MID_PULSE) / 500.0f;
    
    // Pitch: CH2 (1000-2000μs) -> (-1.0 to +1.0)
    rc_pitch_input = (rc_channels[1] - RC_MID_PULSE) / 500.0f;
    
    // Yaw: CH4 (1000-2000μs) -> (-1.0 to +1.0)
    rc_yaw_input = (rc_channels[3] - RC_MID_PULSE) / 500.0f;
    
    // Throttle: CH3 (1000-2000μs) -> (0.0 to 1.0)
    rc_throttle_input = (rc_channels[2] - RC_MIN_PULSE) / 1000.0f;
    
    // Apply deadband to sticks
    if (abs(rc_roll_input) < 0.02f) rc_roll_input = 0.0f;
    if (abs(rc_pitch_input) < 0.02f) rc_pitch_input = 0.0f;
    if (abs(rc_yaw_input) < 0.02f) rc_yaw_input = 0.0f;
    
    // Clamp values
    if (rc_roll_input > 1.0f) rc_roll_input = 1.0f;
    if (rc_roll_input < -1.0f) rc_roll_input = -1.0f;
    if (rc_pitch_input > 1.0f) rc_pitch_input = 1.0f;
    if (rc_pitch_input < -1.0f) rc_pitch_input = -1.0f;
    if (rc_yaw_input > 1.0f) rc_yaw_input = 1.0f;
    if (rc_yaw_input < -1.0f) rc_yaw_input = -1.0f;
    if (rc_throttle_input > 1.0f) rc_throttle_input = 1.0f;
    if (rc_throttle_input < 0.0f) rc_throttle_input = 0.0f;
}

int getFlightMode() {
    // Channel 7 (Switch C) determines flight mode
    uint16_t ch7 = rc_channels[6];
    
    if (ch7 < 1300) {
        return FLIGHT_MODE_MANUAL;
    } else if (ch7 < 1700) {
        return FLIGHT_MODE_ALTITUDE;
    } else {
        return FLIGHT_MODE_AUTO;
    }
}

bool isArmed() {
    // Channel 5 (Switch A) - Armed when HIGH (> 1500μs)
    return rc_channels[4] > 1500;
}

bool isRTH() {
    // Channel 8 (Switch D) - Return To Home when HIGH (> 1500μs)
    return rc_channels[7] > 1500;
}

bool isRCValid() {
    // Simple check: if critical RC channels received signal recently (within 500ms)
    uint32_t now = micros();
    const uint32_t RC_TIMEOUT_US = 500000;  // 500ms timeout
    
    // Check channels 1-5 (Roll, Pitch, Throttle, Yaw, Arm)
    int valid_count = 0;
    
    for (int i = 0; i < 5; i++) {
        if ((now - rc_last_update[i]) <= RC_TIMEOUT_US) {
            valid_count++;
        } else {
            rc_valid[i] = false;
        }
    }
    
    // Require at least 4 out of 5 critical channels valid
    return (valid_count >= 4);
}

// RC Interrupt Service Routines (one per channel)
void rcCh1ISR() { rcInterruptHandler(0); }
void rcCh2ISR() { rcInterruptHandler(1); }
void rcCh3ISR() { rcInterruptHandler(2); }
void rcCh4ISR() { rcInterruptHandler(3); }
void rcCh5ISR() { rcInterruptHandler(4); }
void rcCh6ISR() { rcInterruptHandler(5); }
void rcCh7ISR() { rcInterruptHandler(6); }
void rcCh8ISR() { rcInterruptHandler(7); }
void rcCh9ISR() { rcInterruptHandler(8); }
void rcCh10ISR() { rcInterruptHandler(9); }
