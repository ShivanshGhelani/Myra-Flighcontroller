/**
 * Manual PWM Control Tool - Test individual motor start thresholds
 * 
 * Commands:
 *   1000-2000  : Set PWM value (e.g., "1050" sets all motors to 1050μs)
 *   +5         : Increase by 5μs
 *   -5         : Decrease by 5μs
 *   +1         : Increase by 1μs
 *   -1         : Decrease by 1μs
 *   fl 1050    : Set only FL motor to 1050μs
 *   fr 1050    : Set only FR motor to 1050μs
 *   rl 1050    : Set only RL motor to 1050μs
 *   rr 1050    : Set only RR motor to 1050μs
 *   all 1050   : Set all motors to 1050μs
 *   stop       : Stop all motors (1000μs)
 *   test       : Auto test - sweep to find start threshold
 */

#include <Arduino.h>

// Motor pins
#define MOTOR_FL_PIN 28  // Front Left (back to original pin!)
#define MOTOR_RL_PIN 29  // Rear Left
#define MOTOR_RR_PIN 36  // Rear Right
#define MOTOR_FR_PIN 37  // Front Right

#define MOTOR_FREQ 250   // ESC frequency (Hz)

uint16_t pwm_fl = 1000;
uint16_t pwm_fr = 1000;
uint16_t pwm_rl = 1000;
uint16_t pwm_rr = 1000;

// Forward declarations
void processCommand(String cmd);
void setMotorPWM(uint8_t pin, uint16_t pulse_us);
void updateMotors();
void printStatus();
void autoTest();

void setMotorPWM(uint8_t pin, uint16_t pulse_us) {
  uint32_t period_us = 1000000 / MOTOR_FREQ;
  uint32_t duty = ((uint32_t)pulse_us * 65536) / period_us;
  analogWrite(pin, duty);
}

void updateMotors() {
  setMotorPWM(MOTOR_FL_PIN, pwm_fl);
  setMotorPWM(MOTOR_FR_PIN, pwm_fr);
  setMotorPWM(MOTOR_RL_PIN, pwm_rl);
  setMotorPWM(MOTOR_RR_PIN, pwm_rr);
}

void printStatus() {
  Serial.println("\n========================================");
  Serial.print("FL: ");
  Serial.print(pwm_fl);
  Serial.print("μs  |  FR: ");
  Serial.print(pwm_fr);
  Serial.println("μs");
  Serial.print("RL: ");
  Serial.print(pwm_rl);
  Serial.print("μs  |  RR: ");
  Serial.print(pwm_rr);
  Serial.println("μs");
  Serial.println("========================================");
}

void autoTest() {
  Serial.println("\n=== AUTO TEST MODE ===");
  Serial.println("Finding start threshold for each motor...");
  Serial.println("Watch carefully which motor starts first!");
  Serial.println("");
  
  // Reset all to minimum
  pwm_fl = pwm_fr = pwm_rl = pwm_rr = 1000;
  updateMotors();
  delay(2000);
  
  // Slow sweep from 1000 to 1150μs
  for (uint16_t pwm = 1000; pwm <= 1150; pwm += 1) {
    pwm_fl = pwm_fr = pwm_rl = pwm_rr = pwm;
    updateMotors();
    
    if (pwm % 10 == 0) {
      Serial.print("PWM: ");
      Serial.print(pwm);
      Serial.println("μs");
    }
    delay(200);  // Very slow sweep
  }
  
  Serial.println("\nAll should be spinning now.");
  Serial.println("Which motor started FIRST?");
  Serial.println("Holding at 1150μs for 5 seconds...");
  delay(5000);
  
  // Stop all
  pwm_fl = pwm_fr = pwm_rl = pwm_rr = 1000;
  updateMotors();
  Serial.println("\nMotors stopped.");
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
  updateMotors();
  
  // Wait for serial
  delay(2000);
  while (!Serial && millis() < 10000);
  
  Serial.println("\n");
  Serial.println("╔════════════════════════════════════════╗");
  Serial.println("║   MANUAL PWM CONTROL TOOL              ║");
  Serial.println("╚════════════════════════════════════════╝");
  Serial.println("");
  Serial.println("COMMANDS:");
  Serial.println("─────────────────────────────────────────");
  Serial.println("  1000-2000     Set all motors to value");
  Serial.println("  +5 / -5       Increase/decrease by 5μs");
  Serial.println("  +1 / -1       Increase/decrease by 1μs");
  Serial.println("  fl 1050       Set FL motor only");
  Serial.println("  fr 1050       Set FR motor only");
  Serial.println("  rl 1050       Set RL motor only");
  Serial.println("  rr 1050       Set RR motor only");
  Serial.println("  all 1050      Set all motors");
  Serial.println("  stop          Stop all (1000μs)");
  Serial.println("  test          Auto find start threshold");
  Serial.println("─────────────────────────────────────────");
  Serial.println("");
  printStatus();
  Serial.println("\nReady! Enter command:");
}

String inputBuffer = "";

void loop() {
  // Read serial input
  while (Serial.available()) {
    char c = Serial.read();
    
    if (c == '\n' || c == '\r') {
      if (inputBuffer.length() > 0) {
        processCommand(inputBuffer);
        inputBuffer = "";
        Serial.println("\nEnter command:");
      }
    } else {
      inputBuffer += c;
    }
  }
}

void processCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  
  // Check for simple number (set all motors)
  if (cmd.toInt() >= 1000 && cmd.toInt() <= 2000) {
    uint16_t val = cmd.toInt();
    pwm_fl = pwm_fr = pwm_rl = pwm_rr = val;
    updateMotors();
    Serial.print("\n✓ Set all motors to ");
    Serial.print(val);
    Serial.println("μs");
    printStatus();
    return;
  }
  
  // Increment/decrement commands
  if (cmd == "+5") {
    pwm_fl = constrain(pwm_fl + 5, 1000, 2000);
    pwm_fr = constrain(pwm_fr + 5, 1000, 2000);
    pwm_rl = constrain(pwm_rl + 5, 1000, 2000);
    pwm_rr = constrain(pwm_rr + 5, 1000, 2000);
    updateMotors();
    Serial.println("\n✓ +5μs");
    printStatus();
    return;
  }
  
  if (cmd == "-5") {
    pwm_fl = constrain(pwm_fl - 5, 1000, 2000);
    pwm_fr = constrain(pwm_fr - 5, 1000, 2000);
    pwm_rl = constrain(pwm_rl - 5, 1000, 2000);
    pwm_rr = constrain(pwm_rr - 5, 1000, 2000);
    updateMotors();
    Serial.println("\n✓ -5μs");
    printStatus();
    return;
  }
  
  if (cmd == "+1") {
    pwm_fl = constrain(pwm_fl + 1, 1000, 2000);
    pwm_fr = constrain(pwm_fr + 1, 1000, 2000);
    pwm_rl = constrain(pwm_rl + 1, 1000, 2000);
    pwm_rr = constrain(pwm_rr + 1, 1000, 2000);
    updateMotors();
    Serial.println("\n✓ +1μs");
    printStatus();
    return;
  }
  
  if (cmd == "-1") {
    pwm_fl = constrain(pwm_fl - 1, 1000, 2000);
    pwm_fr = constrain(pwm_fr - 1, 1000, 2000);
    pwm_rl = constrain(pwm_rl - 1, 1000, 2000);
    pwm_rr = constrain(pwm_rr - 1, 1000, 2000);
    updateMotors();
    Serial.println("\n✓ -1μs");
    printStatus();
    return;
  }
  
  // Stop command
  if (cmd == "stop") {
    pwm_fl = pwm_fr = pwm_rl = pwm_rr = 1000;
    updateMotors();
    Serial.println("\n✓ All motors stopped");
    printStatus();
    return;
  }
  
  // Test command
  if (cmd == "test") {
    autoTest();
    printStatus();
    return;
  }
  
  // Individual motor commands
  int spaceIndex = cmd.indexOf(' ');
  if (spaceIndex > 0) {
    String motor = cmd.substring(0, spaceIndex);
    String valueStr = cmd.substring(spaceIndex + 1);
    uint16_t value = valueStr.toInt();
    
    if (value >= 1000 && value <= 2000) {
      if (motor == "fl") {
        pwm_fl = value;
        updateMotors();
        Serial.print("\n✓ FL set to ");
        Serial.print(value);
        Serial.println("μs");
        printStatus();
        return;
      }
      else if (motor == "fr") {
        pwm_fr = value;
        updateMotors();
        Serial.print("\n✓ FR set to ");
        Serial.print(value);
        Serial.println("μs");
        printStatus();
        return;
      }
      else if (motor == "rl") {
        pwm_rl = value;
        updateMotors();
        Serial.print("\n✓ RL set to ");
        Serial.print(value);
        Serial.println("μs");
        printStatus();
        return;
      }
      else if (motor == "rr") {
        pwm_rr = value;
        updateMotors();
        Serial.print("\n✓ RR set to ");
        Serial.print(value);
        Serial.println("μs");
        printStatus();
        return;
      }
      else if (motor == "all") {
        pwm_fl = pwm_fr = pwm_rl = pwm_rr = value;
        updateMotors();
        Serial.print("\n✓ All motors set to ");
        Serial.print(value);
        Serial.println("μs");
        printStatus();
        return;
      }
    }
  }
  
  // Unknown command
  Serial.print("\n❌ Unknown command: ");
  Serial.println(cmd);
  Serial.println("Type 'help' or see commands above");
}
