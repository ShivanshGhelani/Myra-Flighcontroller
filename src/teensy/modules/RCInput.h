/**
 * RC Input Module
 * Reads iBUS protocol from FlySky FS-iA10B receiver
 * 
 * Protocol: iBUS (115200 baud, 8N1)
 * Connection: Receiver iBUS pin → Teensy Pin 0 (Serial1 RX)
 * Channels: 14 (10 used for FlySky i6X)
 * Update Rate: ~55Hz (2x faster than SBUS)
 */

#ifndef RC_INPUT_H
#define RC_INPUT_H

#include <Arduino.h>
#include "Config.h"

// RC Input Data (iBUS channel values 1000-2000)
extern uint16_t rc_channels[IBUS_CHANNELS];
extern unsigned long rc_last_update_time;
extern bool rc_signal_detected;

// RC input mapped values (-1.0 to +1.0 for sticks, 0.0 to 1.0 for throttle)
extern float rc_roll_input;
extern float rc_pitch_input;
extern float rc_yaw_input;
extern float rc_throttle_input;

// Initialize RC input system
void setupRC();

// Read and decode iBUS packets
void readIbus();

// Update RC input mappings
void updateRCInputs();

// RC status queries
int getFlightMode();
bool isArmed();
bool isRTH();
bool isRCValid();

#endif // RC_INPUT_H
