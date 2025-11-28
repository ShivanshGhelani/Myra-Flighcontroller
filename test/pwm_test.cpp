/**
 * PWM Motor Pin Test - Diagnose if Teensy pins output identical PWM signals
 * 
 * This test sweeps from 1000-2000μs on all 4 motor pins simultaneously
 * Watch if one motor starts early, spins faster, or stops late
 * 
 * If behavior is SAME as flight → Hardware PWM difference (timer/pin issue)
 * If behavior is DIFFERENT → Software mixing/PID issue
 * 
 * Upload this to Teensy and watch the motors (PROPS OFF!)
 */

#include <Arduino.h>

// Motor pins from Config.h
#define MOTOR_FL_PIN 28  // Front Left (Pin 28 & 23 both have timer defects!)
#define MOTOR_RL_PIN 29  // Rear Left
#define MOTOR_RR_PIN 36  // Rear Right
#define MOTOR_FR_PIN 37  // Front Right

#define MOTOR_FREQ 250   // ESC frequency (Hz)

// Function declarations
void setAllMotors(int pwm_us);

void setup() {
  Serial.begin(115200);
  
  // Configure all motor pins with same PWM frequency
  analogWriteFrequency(MOTOR_FL_PIN, MOTOR_FREQ);
  analogWriteFrequency(MOTOR_FR_PIN, MOTOR_FREQ);
  analogWriteFrequency(MOTOR_RL_PIN, MOTOR_FREQ);
  analogWriteFrequency(MOTOR_RR_PIN, MOTOR_FREQ);
  
  // 16-bit resolution for precise timing
  analogWriteResolution(16);
  
  pinMode(MOTOR_FL_PIN, OUTPUT);
  pinMode(MOTOR_FR_PIN, OUTPUT);
  pinMode(MOTOR_RL_PIN, OUTPUT);
  pinMode(MOTOR_RR_PIN, OUTPUT);
  
  // Wait longer for serial monitor to connect (10 seconds)
  delay(2000);  // Give time for monitor to open
  while (!Serial && millis() < 10000);  // Wait up to 10 seconds
  
  Serial.println("\n");
  Serial.println("========================================");
  Serial.println("PWM Motor Pin Diagnostic Test");
  Serial.println("========================================");
  Serial.println("AFTER ESC CALIBRATION - Testing if issue fixed");
  Serial.println("Testing if all pins output IDENTICAL PWM");
  Serial.println("Watch motors - should start/stop TOGETHER");
  Serial.println("");
  Serial.println("PROPS OFF! Battery connected?");
  Serial.println("Press ENTER to start test...");
  
  while (Serial.available() == 0);  // Wait for user
  while (Serial.available() > 0) Serial.read();  // Clear buffer
  
  Serial.println("\nStarting test in 3 seconds...");
  delay(3000);
}

void loop() {
  Serial.println("\n=== Test Cycle Starting ===");
  
  // Arm ESCs at 1000μs for 2 seconds
  Serial.println("ARMING ESCs... (1000μs for 2 sec)");
  setAllMotors(1000);
  delay(2000);
  
  // Slow sweep up: 1000 → 1200μs (should start spinning)
  Serial.println("\nSWEEP UP: 1000→1200μs (watch which starts first!)");
  for (int pwm = 1000; pwm <= 1200; pwm += 2) {
    setAllMotors(pwm);
    if (pwm % 50 == 0) {
      Serial.printf("PWM: %dμs\n", pwm);
    }
    delay(100);  // Slow sweep to observe startup
  }
  
  // Hold at 1200μs for 3 seconds
  Serial.println("\nHOLD at 1200μs for 3 seconds (observe speed)");
  setAllMotors(1200);
  delay(3000);
  
  // Fast sweep down: 1200 → 1000μs (watch which stops last!)
  Serial.println("\nSWEEP DOWN: 1200→1000μs (watch which stops last!)");
  for (int pwm = 1200; pwm >= 1000; pwm -= 2) {
    setAllMotors(pwm);
    if (pwm % 50 == 0) {
      Serial.printf("PWM: %dμs\n", pwm);
    }
    delay(100);  // Slow sweep to observe stop timing
  }
  
  // Motors off
  Serial.println("\nMotors OFF (1000μs)");
  setAllMotors(1000);
  delay(5000);
  
  Serial.println("\n=== RESULTS ===");
  Serial.println("Did one motor:");
  Serial.println("  - Start spinning EARLIER?");
  Serial.println("  - Spin FASTER at same PWM?");
  Serial.println("  - Stop LATER?");
  Serial.println("\nIf YES → Hardware PWM pin issue (Pin 28/29/36/37 timers)");
  Serial.println("If NO  → Software mixing/PID issue in flight code");
  Serial.println("\nPress ENTER to repeat test...");
  
  while (Serial.available() == 0);  // Wait for user
  while (Serial.available() > 0) Serial.read();  // Clear buffer
}

void setAllMotors(int pwm_us) {
  // Convert microseconds to 16-bit PWM value
  // Teensy: 250Hz = 4000μs period, 16-bit = 65536 steps
  // Resolution: 65536 / 4000 = 16.384 counts per μs
  uint16_t pwm_value = (uint16_t)((pwm_us * 65536.0) / 4000.0);
  
  // Write identical value to all pins
  analogWrite(MOTOR_FL_PIN, pwm_value);
  analogWrite(MOTOR_FR_PIN, pwm_value);
  analogWrite(MOTOR_RL_PIN, pwm_value);
  analogWrite(MOTOR_RR_PIN, pwm_value);
}
