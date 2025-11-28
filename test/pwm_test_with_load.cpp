/**
 * PWM Motor Test WITH LOAD (Props On, Frame Tied Down)
 * 
 * This test runs at LOWER throttle (1000-1100μs) with props installed
 * Frame MUST be securely tied down!
 * 
 * Tests if motor imbalance appears under realistic aerodynamic load
 */

#include <Arduino.h>

// Motor pins from Config.h
#define MOTOR_FL_PIN 22  // Front Left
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
  
  while (!Serial && millis() < 3000);
  
  Serial.println("\n========================================");
  Serial.println("PWM Motor Test WITH LOAD (Props On)");
  Serial.println("========================================");
  Serial.println("⚠️  WARNING: This test runs with PROPS ON!");
  Serial.println("⚠️  Frame MUST be securely TIED DOWN!");
  Serial.println("⚠️  Keep hands/objects away from props!");
  Serial.println("\n>>> SAFETY CHECKLIST <<<");
  Serial.println("1. Props installed?");
  Serial.println("2. Frame tied down securely?");
  Serial.println("3. Battery connected?");
  Serial.println("4. Clear area around props?");
  Serial.println("\nPress ENTER when ready...");
  
  while (Serial.available() == 0);
  while (Serial.available() > 0) Serial.read();
  
  Serial.println("\n⚠️  FINAL WARNING: Motors will spin with props!");
  Serial.println("Starting test in 5 seconds... Press Ctrl+C to abort!");
  delay(5000);
}

void loop() {
  Serial.println("\n=== Test Cycle Starting ===");
  
  // Arm ESCs at 1000μs for 2 seconds
  Serial.println("ARMING ESCs... (1000μs for 2 sec)");
  setAllMotors(1000);
  delay(2000);
  
  // SLOW sweep up: 1000 → 1100μs (LOW throttle for safety)
  Serial.println("\n⚠️  PROPS SPINNING! STAY CLEAR!");
  Serial.println("SWEEP UP: 1000→1100μs (watch thrust differences!)");
  for (int pwm = 1000; pwm <= 1100; pwm += 2) {
    setAllMotors(pwm);
    if (pwm % 20 == 0) {
      Serial.printf("PWM: %dμs\n", pwm);
    }
    delay(150);  // Slower sweep for observation
  }
  
  // Hold at 1100μs for 5 seconds - OBSERVE CAREFULLY
  Serial.println("\nHOLD at 1100μs for 5 seconds");
  Serial.println(">>> LOOK FOR: <<<");
  Serial.println("- Which motor produces MORE thrust?");
  Serial.println("- Does frame tilt to one side?");
  Serial.println("- Is one prop louder/faster?");
  setAllMotors(1100);
  delay(5000);
  
  // Sweep down
  Serial.println("\nSWEEP DOWN: 1100→1000μs");
  for (int pwm = 1100; pwm >= 1000; pwm -= 2) {
    setAllMotors(pwm);
    if (pwm % 20 == 0) {
      Serial.printf("PWM: %dμs\n", pwm);
    }
    delay(150);
  }
  
  // Motors off
  Serial.println("\nMotors OFF (1000μs)");
  setAllMotors(1000);
  delay(5000);
  
  Serial.println("\n=== RESULTS ===");
  Serial.println("With props on and realistic load:");
  Serial.println("  - Did one corner produce MORE thrust?");
  Serial.println("  - Did frame try to tilt?");
  Serial.println("  - Did motors sound different?");
  Serial.println("\nIf YES → That motor/prop has mechanical advantage");
  Serial.println("If NO  → Problem only appears without load (not real issue)");
  Serial.println("\nPress ENTER to repeat test...");
  
  while (Serial.available() == 0);
  while (Serial.available() > 0) Serial.read();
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
