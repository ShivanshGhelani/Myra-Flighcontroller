/**
 * ESC Compensation Verification Test
 * 
 * Tests that all 4 motors now start at the SAME time with compensation applied
 * Expected: All motors should start spinning together at ~1049μs
 */

#include <Arduino.h>

// Motor pins
#define MOTOR_FL_PIN 28  // Front Left (back to original pin!)
#define MOTOR_RL_PIN 29  // Rear Left
#define MOTOR_RR_PIN 36  // Rear Right
#define MOTOR_FR_PIN 37  // Front Right

#define MOTOR_FREQ 250   // ESC frequency (Hz)
#define MOTOR_MIN 1000   // ESC minimum

// ESC COMPENSATION SCALING (from measured response curves)
// FL ESC is more aggressive across entire range
// Scale factor = FL_range / Others_range = 951/967 = 0.9835
#define ESC_COMPENSATION_FL_SCALE  0.9835f   // Reduce FL by ~1.65%
#define ESC_COMPENSATION_FR_SCALE  1.0000f    
#define ESC_COMPENSATION_RL_SCALE  1.0000f    
#define ESC_COMPENSATION_RR_SCALE  1.0000f    

void setMotorPWM(uint8_t pin, uint16_t pulse_us) {
  uint32_t period_us = 1000000 / MOTOR_FREQ;
  uint32_t duty = ((uint32_t)pulse_us * 65536) / period_us;
  analogWrite(pin, duty);
}

void setAllMotorsWithCompensation(int base_pwm) {
  // Apply SCALING compensation to each motor (above MOTOR_MIN)
  int fl = MOTOR_MIN + (base_pwm - MOTOR_MIN) * ESC_COMPENSATION_FL_SCALE;
  int fr = MOTOR_MIN + (base_pwm - MOTOR_MIN) * ESC_COMPENSATION_FR_SCALE;
  int rl = MOTOR_MIN + (base_pwm - MOTOR_MIN) * ESC_COMPENSATION_RL_SCALE;
  int rr = MOTOR_MIN + (base_pwm - MOTOR_MIN) * ESC_COMPENSATION_RR_SCALE;
  
  setMotorPWM(MOTOR_FL_PIN, fl);
  setMotorPWM(MOTOR_FR_PIN, fr);
  setMotorPWM(MOTOR_RL_PIN, rl);
  setMotorPWM(MOTOR_RR_PIN, rr);
}

void setup() {
  Serial.begin(115200);
  
  // Configure motor pins
  analogWriteFrequency(MOTOR_FL_PIN, MOTOR_FREQ);
  analogWriteFrequency(MOTOR_FR_PIN, MOTOR_FREQ);
  analogWriteFrequency(MOTOR_RL_PIN, MOTOR_FREQ);
  analogWriteFrequency(MOTOR_RR_PIN, MOTOR_FREQ);
  analogWriteResolution(16);
  
  pinMode(MOTOR_FL_PIN, OUTPUT);
  pinMode(MOTOR_FR_PIN, OUTPUT);
  pinMode(MOTOR_RL_PIN, OUTPUT);
  pinMode(MOTOR_RR_PIN, OUTPUT);
  
  // Initialize all motors to minimum
  setAllMotorsWithCompensation(1000);
  
  // Wait for serial
  delay(2000);
  while (!Serial && millis() < 10000);
  
  Serial.println("\n");
  Serial.println("╔════════════════════════════════════════════════════════╗");
  Serial.println("║      ESC COMPENSATION VERIFICATION TEST                ║");
  Serial.println("╚════════════════════════════════════════════════════════╝");
  Serial.println("");
  Serial.println("Measured start thresholds:");
  Serial.println("  FL: 1033μs → Scaled by 0.9835");
  Serial.println("  FR: 1049μs → No scaling (1.0)");
  Serial.println("  RL: 1049μs → No scaling (1.0)");
  Serial.println("  RR: 1049μs → No scaling (1.0)");
  Serial.println("");
  Serial.println("Scaling reduces FL across ENTIRE range (not just offset)");
  Serial.println("Expected: All motors START, SPIN, and STOP together");
  Serial.println("");
  Serial.println("PROPS OFF! Battery connected?");
  Serial.println("Press ENTER to start test...");
  
  while (!Serial.available());
  while (Serial.available()) Serial.read();
}

void loop() {
  Serial.println("\nStarting test in 3 seconds...");
  delay(3000);
  
  Serial.println("\n=== COMPENSATED TEST ===");
  Serial.println("ARM: Setting base PWM 1000μs (all motors off)");
  setAllMotorsWithCompensation(1000);
  delay(2000);
  
  Serial.println("\nSLOW SWEEP: 1000 → 1060μs (watch for simultaneous start!)");
  for (int pwm = 1000; pwm <= 1060; pwm += 1) {
    setAllMotorsWithCompensation(pwm);
    
    if (pwm % 5 == 0) {
      int fl_actual = MOTOR_MIN + (pwm - MOTOR_MIN) * ESC_COMPENSATION_FL_SCALE;
      Serial.print("Base PWM: ");
      Serial.print(pwm);
      Serial.print("μs  (FL actual: ");
      Serial.print(fl_actual);
      Serial.print("μs, Others: ");
      Serial.print(pwm);
      Serial.println("μs)");
    }
    delay(200);  // Very slow
  }
  
  Serial.println("\nHOLD at 1060μs for 3 seconds (all should be spinning)");
  setAllMotorsWithCompensation(1060);
  delay(3000);
  
  Serial.println("\nSWEEP DOWN: 1060 → 1000μs (watch for simultaneous stop!)");
  for (int pwm = 1060; pwm >= 1000; pwm -= 1) {
    setAllMotorsWithCompensation(pwm);
    
    if (pwm % 5 == 0) {
      int fl_actual = MOTOR_MIN + (pwm - MOTOR_MIN) * ESC_COMPENSATION_FL_SCALE;
      Serial.print("Base PWM: ");
      Serial.print(pwm);
      Serial.print("μs  (FL actual: ");
      Serial.print(fl_actual);
      Serial.print("μs, Others: ");
      Serial.print(pwm);
      Serial.println("μs)");
    }
    delay(200);
  }
  
  Serial.println("\nMotors stopped.");
  Serial.println("");
  Serial.println("========================================");
  Serial.println("RESULTS:");
  Serial.println("Did all 4 motors START at the same time?");
  Serial.println("Did all 4 motors STOP at the same time?");
  Serial.println("========================================");
  Serial.println("");
  Serial.println("Press ENTER to repeat test...");
  
  while (!Serial.available());
  while (Serial.available()) Serial.read();
}
