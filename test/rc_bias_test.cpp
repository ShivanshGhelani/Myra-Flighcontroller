/**
 * RC Channel Bias Test - Check if FlySky i6X outputs exact 1500μs at center
 * 
 * This test reads all RC channels and reports if any are off-center
 * Even small biases (1490-1510μs) can cause one motor to run faster
 * 
 * SETUP:
 * 1. Turn on transmitter
 * 2. Center ALL sticks and switches
 * 3. Upload this to Teensy and open Serial Monitor
 * 4. Check if Roll/Pitch/Yaw are EXACTLY 1500μs ± 2μs
 */

#include <Arduino.h>

// RC pins from Config.h
#define RC_CH1_PIN  2   // Roll
#define RC_CH2_PIN  3   // Pitch
#define RC_CH3_PIN  4   // Throttle
#define RC_CH4_PIN  5   // Yaw
#define RC_CH5_PIN  6   // Arm/Disarm
#define RC_CH6_PIN  7   // Aux B
#define RC_CH7_PIN  8   // Flight Mode
#define RC_CH8_PIN  9   // RTH
#define RC_CH9_PIN  22  // VRA
#define RC_CH10_PIN 23  // VRB

#define RC_DEADBAND 10  // Acceptable error from 1500μs

// Pulse measurement
volatile unsigned long pulse_start[10];
volatile unsigned long pulse_width[10];

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  
  Serial.println("\n========================================");
  Serial.println("RC Channel Bias Diagnostic Test");
  Serial.println("========================================");
  Serial.println("Checking if transmitter outputs exact 1500μs at center");
  Serial.println("\n>>> TRANSMITTER SETUP <<<");
  Serial.println("1. Turn on FlySky i6X");
  Serial.println("2. CENTER all sticks (Roll/Pitch/Yaw to middle)");
  Serial.println("3. Throttle to MINIMUM (stick down)");
  Serial.println("4. All switches to default position");
  Serial.println("\nPress ENTER when ready...");
  
  while (Serial.available() == 0);
  while (Serial.available() > 0) Serial.read();
  
  // Setup interrupt pins
  pinMode(RC_CH1_PIN, INPUT);
  pinMode(RC_CH2_PIN, INPUT);
  pinMode(RC_CH3_PIN, INPUT);
  pinMode(RC_CH4_PIN, INPUT);
  pinMode(RC_CH5_PIN, INPUT);
  pinMode(RC_CH6_PIN, INPUT);
  pinMode(RC_CH7_PIN, INPUT);
  pinMode(RC_CH8_PIN, INPUT);
  pinMode(RC_CH9_PIN, INPUT);
  pinMode(RC_CH10_PIN, INPUT);
  
  attachInterrupt(digitalPinToInterrupt(RC_CH1_PIN), []() { handlePulse(0, RC_CH1_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH2_PIN), []() { handlePulse(1, RC_CH2_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH3_PIN), []() { handlePulse(2, RC_CH3_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH4_PIN), []() { handlePulse(3, RC_CH4_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH5_PIN), []() { handlePulse(4, RC_CH5_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH6_PIN), []() { handlePulse(5, RC_CH6_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH7_PIN), []() { handlePulse(6, RC_CH7_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH8_PIN), []() { handlePulse(7, RC_CH8_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH9_PIN), []() { handlePulse(8, RC_CH9_PIN); }, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH10_PIN), []() { handlePulse(9, RC_CH10_PIN); }, CHANGE);
  
  Serial.println("\nReading RC channels...\n");
  delay(500);
}

void loop() {
  // Read all channels
  noInterrupts();
  uint16_t ch1 = pulse_width[0];   // Roll
  uint16_t ch2 = pulse_width[1];   // Pitch
  uint16_t ch3 = pulse_width[2];   // Throttle
  uint16_t ch4 = pulse_width[3];   // Yaw
  uint16_t ch5 = pulse_width[4];
  uint16_t ch6 = pulse_width[5];
  uint16_t ch7 = pulse_width[6];
  uint16_t ch8 = pulse_width[7];
  uint16_t ch9 = pulse_width[8];
  uint16_t ch10 = pulse_width[9];
  interrupts();
  
  // Print header
  Serial.println("========================================");
  Serial.println("     CHANNEL READINGS (μs)");
  Serial.println("========================================");
  
  // Critical channels for motor mixing
  Serial.println("\n>>> FLIGHT CONTROL CHANNELS <<<");
  printChannel("CH1 (Roll)    ", ch1, 1500, true);
  printChannel("CH2 (Pitch)   ", ch2, 1500, true);
  printChannel("CH3 (Throttle)", ch3, 1000, false);  // Throttle should be ~1000 at min
  printChannel("CH4 (Yaw)     ", ch4, 1500, true);
  
  // Auxiliary channels
  Serial.println("\n>>> AUXILIARY CHANNELS <<<");
  printChannel("CH5 (Arm)     ", ch5, 0, false);
  printChannel("CH6 (Aux B)   ", ch6, 0, false);
  printChannel("CH7 (Mode)    ", ch7, 0, false);
  printChannel("CH8 (RTH)     ", ch8, 0, false);
  printChannel("CH9 (VRA)     ", ch9, 0, false);
  printChannel("CH10 (VRB)    ", ch10, 0, false);
  
  // Analysis
  Serial.println("\n========================================");
  Serial.println("     BIAS ANALYSIS");
  Serial.println("========================================");
  
  bool bias_found = false;
  
  if (abs(ch1 - 1500) > RC_DEADBAND) {
    Serial.printf("⚠️  ROLL BIAS: %+dμs (expected 1500μs)\n", ch1 - 1500);
    bias_found = true;
  }
  if (abs(ch2 - 1500) > RC_DEADBAND) {
    Serial.printf("⚠️  PITCH BIAS: %+dμs (expected 1500μs)\n", ch2 - 1500);
    bias_found = true;
  }
  if (abs(ch4 - 1500) > RC_DEADBAND) {
    Serial.printf("⚠️  YAW BIAS: %+dμs (expected 1500μs)\n", ch4 - 1500);
    bias_found = true;
  }
  
  if (!bias_found) {
    Serial.println("✅ No significant bias detected!");
    Serial.println("   All channels within ±10μs deadband");
  } else {
    Serial.println("\n>>> FIX ON TRANSMITTER <<<");
    Serial.println("Go to: Setup → Servos → Sub-trim");
    Serial.println("Adjust biased channels to 1500μs center");
  }
  
  Serial.println("\n========================================\n");
  delay(2000);
}

void handlePulse(int channel, int pin) {
  if (digitalRead(pin) == HIGH) {
    pulse_start[channel] = micros();
  } else {
    unsigned long duration = micros() - pulse_start[channel];
    if (duration > 800 && duration < 2200) {  // Valid RC pulse range
      pulse_width[channel] = duration;
    }
  }
}

void printChannel(const char* name, uint16_t value, uint16_t expected, bool check_center) {
  Serial.print(name);
  Serial.print(": ");
  
  if (value == 0) {
    Serial.println("NO SIGNAL");
    return;
  }
  
  Serial.printf("%4dμs", value);
  
  if (check_center) {
    int error = value - expected;
    if (abs(error) <= 2) {
      Serial.print("  ✅ PERFECT");
    } else if (abs(error) <= RC_DEADBAND) {
      Serial.printf("  ✓ OK (%+dμs)", error);
    } else {
      Serial.printf("  ⚠️  BIAS (%+dμs)", error);
    }
  }
  
  Serial.println();
}
