/**
 * RC Input Module
 * Reads PWM signals from FlySky FSi6X receiver
 */

#ifndef RC_INPUT_H
#define RC_INPUT_H

#include <Arduino.h>
#include "Config.h"

// RC Input Data (PWM pulse widths in microseconds)
extern volatile uint16_t rc_channels[10];
extern volatile uint32_t rc_last_update[10];
extern volatile bool rc_valid[10];

// RC input mapped values (-1.0 to +1.0 for sticks, 0.0 to 1.0 for throttle)
extern float rc_roll_input;
extern float rc_pitch_input;
extern float rc_yaw_input;
extern float rc_throttle_input;

// Initialize RC input system
void setupRC();

// RC interrupt handler (called by ISRs)
void rcInterruptHandler(uint8_t channel);

// Update RC input mappings
void updateRCInputs();

// RC status queries
int getFlightMode();
bool isArmed();
bool isRTH();
bool isRCValid();

// RC Interrupt Service Routines
void rcCh1ISR();
void rcCh2ISR();
void rcCh3ISR();
void rcCh4ISR();
void rcCh5ISR();
void rcCh6ISR();
void rcCh7ISR();
void rcCh8ISR();
void rcCh9ISR();
void rcCh10ISR();

#endif // RC_INPUT_H
