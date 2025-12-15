/**
 * ESC Calibration Utility
 * 
 * SimpliFly 30A ESC (OneShot125/DShot) Calibration Tool
 * 
 * PROCEDURE:
 * 1. Upload this sketch
 * 2. Open serial monitor at 115200 baud
 * 3. Follow on-screen instructions
 * 
 * ESC Specs:
 * - Standard PWM: 1000-2000µs @ 50-490Hz
 * - OneShot125: 125-250µs @ any rate (8x faster)
 * - DShot: Digital protocol (requires library)
 * 
 * This calibration uses STANDARD PWM mode (compatible with BLHeli_32)
 */

#include <Arduino.h>

// Motor pin definitions (X-configuration)
#define MOTOR_FL_PIN 28  // Front Left
#define MOTOR_FR_PIN 37  // Front Right
#define MOTOR_RR_PIN 36  // Rear Right
#define MOTOR_RL_PIN 29  // Rear Left

#define MOTOR_FREQ 250   // 250Hz PWM (standard for ESCs)

// ESC calibration limits
#define ESC_MIN 1000  // Minimum throttle (µs)
#define ESC_MAX 2000  // Maximum throttle (µs)

void setMotorPWM(uint8_t pin, uint16_t pulse_us) {
    // Convert microseconds to 16-bit PWM duty cycle
    uint32_t period_us = 1000000 / MOTOR_FREQ;  // 4000µs @ 250Hz
    uint32_t duty = ((uint32_t)pulse_us * 65536) / period_us;
    analogWrite(pin, duty);
}

void setAllMotors(uint16_t value) {
    setMotorPWM(MOTOR_FL_PIN, value);
    setMotorPWM(MOTOR_FR_PIN, value);
    setMotorPWM(MOTOR_RR_PIN, value);
    setMotorPWM(MOTOR_RL_PIN, value);
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000);  // Wait 3s for serial
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════╗");
    Serial.println("║       SimpliFly ESC Calibration Utility v1.0             ║");
    Serial.println("║       Teensy 4.1 Flight Controller                       ║");
    Serial.println("╚═══════════════════════════════════════════════════════════╝");
    
    // Setup motor pins
    analogWriteFrequency(MOTOR_FL_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_FR_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_RR_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_RL_PIN, MOTOR_FREQ);
    analogWriteResolution(16);
    
    pinMode(MOTOR_FL_PIN, OUTPUT);
    pinMode(MOTOR_FR_PIN, OUTPUT);
    pinMode(MOTOR_RR_PIN, OUTPUT);
    pinMode(MOTOR_RL_PIN, OUTPUT);
    
    Serial.println("\n[MOTOR PINS CONFIGURED]");
    Serial.print("  FL: GPIO "); Serial.println(MOTOR_FL_PIN);
    Serial.print("  FR: GPIO "); Serial.println(MOTOR_FR_PIN);
    Serial.print("  RR: GPIO "); Serial.println(MOTOR_RR_PIN);
    Serial.print("  RL: GPIO "); Serial.println(MOTOR_RL_PIN);
    Serial.print("  PWM Frequency: "); Serial.print(MOTOR_FREQ); Serial.println(" Hz");
    
    delay(2000);
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════╗");
    Serial.println("║              ESC CALIBRATION PROCEDURE                    ║");
    Serial.println("╠═══════════════════════════════════════════════════════════╣");
    Serial.println("║ SAFETY WARNING:                                           ║");
    Serial.println("║ • REMOVE ALL PROPELLERS                                   ║");
    Serial.println("║ • Secure drone on bench/stand                             ║");
    Serial.println("║ • Keep hands clear of motors                              ║");
    Serial.println("╚═══════════════════════════════════════════════════════════╝");
    
    Serial.println("\n[AUTO-CALIBRATION MODE]");
    Serial.println("This will automatically calibrate all 4 ESCs simultaneously.");
    Serial.println("\n⚠️  DISCONNECT BATTERY NOW if not ready!");
    Serial.println("Waiting 5 seconds...");
    for (int i = 5; i > 0; i--) {
        Serial.print(i); Serial.println("...");
        delay(1000);
    }
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════╗");
    Serial.println("║ STEP 1: SEND HIGH SIGNAL (2000µs)                        ║");
    Serial.println("╚═══════════════════════════════════════════════════════════╝");
    setAllMotors(ESC_MAX);
    Serial.println("✓ Sending 2000µs to all ESCs");
    Serial.println("\n⚡ CONNECT BATTERY NOW (within 10 seconds)");
    Serial.println("   You should hear: BEEP-BEEP (high signal detected)");
    
    // Wait for battery connection
    delay(10000);
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════╗");
    Serial.println("║ STEP 2: SEND LOW SIGNAL (1000µs)                         ║");
    Serial.println("╚═══════════════════════════════════════════════════════════╝");
    setAllMotors(ESC_MIN);
    Serial.println("✓ Sending 1000µs to all ESCs");
    Serial.println("   You should hear: BEEP (calibration complete)");
    
    delay(3000);
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════╗");
    Serial.println("║ CALIBRATION COMPLETE!                                     ║");
    Serial.println("╚═══════════════════════════════════════════════════════════╝");
    Serial.println("\nEntering test mode...");
    Serial.println("\nCommands:");
    Serial.println("  0 = Stop all motors (1000µs)");
    Serial.println("  1 = Low throttle (1100µs)");
    Serial.println("  2 = Medium throttle (1500µs)");
    Serial.println("  3 = High throttle (1800µs)");
    Serial.println("  t = Individual motor test");
    Serial.println("  q = Quit");
}

void testIndividualMotors() {
    Serial.println("\n[INDIVIDUAL MOTOR TEST]");
    
    const char* motor_names[] = {"Front Left", "Front Right", "Rear Right", "Rear Left"};
    const uint8_t motor_pins[] = {MOTOR_FL_PIN, MOTOR_FR_PIN, MOTOR_RR_PIN, MOTOR_RL_PIN};
    
    for (int i = 0; i < 4; i++) {
        Serial.print("\nTesting "); Serial.print(motor_names[i]); Serial.println("...");
        Serial.println("  1100µs for 2 seconds");
        setAllMotors(ESC_MIN);
        delay(500);
        setMotorPWM(motor_pins[i], 1100);
        delay(2000);
        setMotorPWM(motor_pins[i], ESC_MIN);
        Serial.println("  Stopped.");
        delay(1000);
    }
    
    Serial.println("\n✓ Individual test complete.");
}

void loop() {
    if (Serial.available()) {
        char cmd = Serial.read();
        
        switch(cmd) {
            case '0':
                Serial.println("\n[STOP] All motors → 1000µs");
                setAllMotors(1000);
                break;
                
            case '1':
                Serial.println("\n[LOW] All motors → 1100µs");
                setAllMotors(1100);
                break;
                
            case '2':
                Serial.println("\n[MEDIUM] All motors → 1500µs");
                setAllMotors(1500);
                break;
                
            case '3':
                Serial.println("\n[HIGH] All motors → 1800µs");
                setAllMotors(1800);
                break;
                
            case 't':
            case 'T':
                setAllMotors(1000);
                delay(500);
                testIndividualMotors();
                break;
                
            case 'q':
            case 'Q':
                Serial.println("\n[QUIT] Stopping all motors...");
                setAllMotors(1000);
                Serial.println("✓ Safe to disconnect battery.");
                while(1) delay(1000);
                break;
                
            default:
                // Ignore other characters
                break;
        }
    }
    
    // Blink LED to show alive
    static unsigned long last_blink = 0;
    if (millis() - last_blink > 1000) {
        last_blink = millis();
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
}
