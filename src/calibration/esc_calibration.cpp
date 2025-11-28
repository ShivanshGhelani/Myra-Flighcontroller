/**
 * ESC Calibration Tool for Teensy 4.1
 * 
 * This program helps calibrate all 4 ESCs simultaneously to ensure
 * they respond identically to throttle commands.
 * 
 * USAGE:
 * 1. Upload this firmware to Teensy
 * 2. DO NOT connect battery yet!
 * 3. Open Serial Monitor (115200 baud)
 * 4. Move RC throttle stick to MAXIMUM
 * 5. Connect battery when prompted
 * 6. Wait for beeps from ESCs
 * 7. Move RC throttle stick to MINIMUM when prompted
 * 8. ESCs will beep again - calibration complete!
 * 9. Re-upload main flight controller firmware
 */

#include <Arduino.h>

// Motor pins (same as main config)
#define MOTOR_FL_PIN 22  // Front Left (updated from 28)
#define MOTOR_FR_PIN 37  // Front Right
#define MOTOR_RL_PIN 29  // Rear Left
#define MOTOR_RR_PIN 36  // Rear Right

// RC input pins
#define RC_THROTTLE_PIN 4  // CH3

// ESC PWM values
#define MOTOR_MIN    1000  // Minimum signal
#define MOTOR_MAX    2000  // Maximum signal
#define MOTOR_FREQ   250   // ESC frequency (Hz)

volatile uint16_t rc_throttle = 1000;
volatile uint32_t rc_throttle_start = 0;

// ISR for RC throttle input
void rcThrottleISR() {
    if (digitalReadFast(RC_THROTTLE_PIN) == HIGH) {
        rc_throttle_start = micros();
    } else {
        uint32_t pulse = micros() - rc_throttle_start;
        if (pulse >= 800 && pulse <= 2200) {
            rc_throttle = pulse;
        }
    }
}

void setMotorPWM(uint8_t pin, uint16_t pulse_us) {
    uint32_t period_us = 1000000 / MOTOR_FREQ;
    uint32_t duty = ((uint32_t)pulse_us * 65536) / period_us;
    analogWrite(pin, duty);
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
    Serial.println("║            ESC CALIBRATION TOOL - Teensy 4.1                   ║");
    Serial.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Setup motor pins
    analogWriteFrequency(MOTOR_FL_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_FR_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_RL_PIN, MOTOR_FREQ);
    analogWriteFrequency(MOTOR_RR_PIN, MOTOR_FREQ);
    analogWriteResolution(16);
    
    pinMode(MOTOR_FL_PIN, OUTPUT);
    pinMode(MOTOR_FR_PIN, OUTPUT);
    pinMode(MOTOR_RL_PIN, OUTPUT);
    pinMode(MOTOR_RR_PIN, OUTPUT);
    
    // Setup RC input
    pinMode(RC_THROTTLE_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(RC_THROTTLE_PIN), rcThrottleISR, CHANGE);
    
    Serial.println("ESC CALIBRATION PROCEDURE:");
    Serial.println("─────────────────────────────────────────────────────────────────");
    Serial.println("MODE 1: AUTOMATIC (using RC throttle stick)");
    Serial.println("  1. Move throttle stick to MAXIMUM position");
    Serial.println("  2. Connect battery when prompted");
    Serial.println("  3. ESCs will beep (detecting max throttle)");
    Serial.println("  4. Move throttle to MINIMUM when prompted");
    Serial.println("  5. ESCs will beep again (calibration complete!)");
    Serial.println("");
    Serial.println("MODE 2: MANUAL (fixed PWM values)");
    Serial.println("  Send '1' for MIN (1000us) or '2' for MAX (2000us)");
    Serial.println("─────────────────────────────────────────────────────────────────\n");
    
    // Start with minimum signal
    setMotorPWM(MOTOR_FL_PIN, MOTOR_MIN);
    setMotorPWM(MOTOR_FR_PIN, MOTOR_MIN);
    setMotorPWM(MOTOR_RL_PIN, MOTOR_MIN);
    setMotorPWM(MOTOR_RR_PIN, MOTOR_MIN);
    
    Serial.println("✓ Motors initialized to MINIMUM (1000us)");
    Serial.println("\n🔴 READY FOR CALIBRATION!");
    Serial.println("Choose mode:");
    Serial.println("  - AUTOMATIC: Move throttle to MAX and connect battery");
    Serial.println("  - MANUAL: Send '2' for MAX, connect battery, then send '1' for MIN");
}

enum CalibState {
    WAITING_FOR_MAX,
    WAITING_FOR_BATTERY,
    WAITING_FOR_MIN,
    CALIBRATION_DONE
};

CalibState state = WAITING_FOR_MAX;
uint32_t lastPrint = 0;
bool autoMode = true;

void loop() {
    uint32_t now = millis();
    
    // Print RC throttle value every 200ms in auto mode
    if (autoMode && (now - lastPrint >= 200)) {
        lastPrint = now;
        Serial.print("RC Throttle: ");
        Serial.print(rc_throttle);
        Serial.print(" us");
        
        if (rc_throttle > 1900) {
            Serial.println(" ✓ MAX detected!");
        } else if (rc_throttle < 1100) {
            Serial.println(" ✓ MIN detected!");
        } else {
            Serial.println("");
        }
    }
    
    // Automatic mode state machine
    if (autoMode) {
        switch (state) {
            case WAITING_FOR_MAX:
                if (rc_throttle > 1900) {
                    // Throttle at MAX - send MAX signal to ESCs
                    setMotorPWM(MOTOR_FL_PIN, MOTOR_MAX);
                    setMotorPWM(MOTOR_FR_PIN, MOTOR_MAX);
                    setMotorPWM(MOTOR_RL_PIN, MOTOR_MAX);
                    setMotorPWM(MOTOR_RR_PIN, MOTOR_MAX);
                    
                    Serial.println("\n✓ Throttle at MAX position!");
                    Serial.println("✓ Sending MAX signal (2000us) to all ESCs");
                    Serial.println("\n🔋 CONNECT BATTERY NOW!");
                    Serial.println("   Wait for ESCs to beep...");
                    state = WAITING_FOR_BATTERY;
                    delay(2000);
                }
                break;
                
            case WAITING_FOR_BATTERY:
                if (rc_throttle < 1100) {
                    // Throttle moved to MIN
                    setMotorPWM(MOTOR_FL_PIN, MOTOR_MIN);
                    setMotorPWM(MOTOR_FR_PIN, MOTOR_MIN);
                    setMotorPWM(MOTOR_RL_PIN, MOTOR_MIN);
                    setMotorPWM(MOTOR_RR_PIN, MOTOR_MIN);
                    
                    Serial.println("\n✓ Throttle at MIN position!");
                    Serial.println("✓ Sending MIN signal (1000us) to all ESCs");
                    Serial.println("   ESCs should beep again...");
                    state = CALIBRATION_DONE;
                    delay(2000);
                    
                    Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
                    Serial.println("║          ✓ ESC CALIBRATION COMPLETE!                          ║");
                    Serial.println("╚════════════════════════════════════════════════════════════════╝");
                    Serial.println("\nAll 4 ESCs are now calibrated and synchronized!");
                    Serial.println("You can now:");
                    Serial.println("  1. Disconnect battery");
                    Serial.println("  2. Upload main flight controller firmware");
                    Serial.println("  3. Test motors - they should all spin at same speed\n");
                }
                break;
                
            case CALIBRATION_DONE:
                // Done - just keep sending MIN signal
                break;
        }
    }
    
    // Manual mode - check serial commands
    if (Serial.available()) {
        char cmd = Serial.read();
        
        if (cmd == '1') {
            // Send MIN signal
            setMotorPWM(MOTOR_FL_PIN, MOTOR_MIN);
            setMotorPWM(MOTOR_FR_PIN, MOTOR_MIN);
            setMotorPWM(MOTOR_RL_PIN, MOTOR_MIN);
            setMotorPWM(MOTOR_RR_PIN, MOTOR_MIN);
            Serial.println("\n✓ Sending MIN (1000us) to all motors");
            autoMode = false;
            
        } else if (cmd == '2') {
            // Send MAX signal
            setMotorPWM(MOTOR_FL_PIN, MOTOR_MAX);
            setMotorPWM(MOTOR_FR_PIN, MOTOR_MAX);
            setMotorPWM(MOTOR_RL_PIN, MOTOR_MAX);
            setMotorPWM(MOTOR_RR_PIN, MOTOR_MAX);
            Serial.println("\n✓ Sending MAX (2000us) to all motors");
            Serial.println("🔋 Connect battery now and wait for beeps...");
            Serial.println("   Then send '1' to set MIN");
            autoMode = false;
            
        } else if (cmd == 't' || cmd == 'T') {
            // Test mode - read RC throttle and apply to motors
            Serial.println("\n✓ TEST MODE - RC throttle controls all motors");
            Serial.println("   Press any key to exit test mode");
            autoMode = false;
            
            while (!Serial.available()) {
                setMotorPWM(MOTOR_FL_PIN, rc_throttle);
                setMotorPWM(MOTOR_FR_PIN, rc_throttle);
                setMotorPWM(MOTOR_RL_PIN, rc_throttle);
                setMotorPWM(MOTOR_RR_PIN, rc_throttle);
                
                Serial.print("Throttle: ");
                Serial.print(rc_throttle);
                Serial.println(" us");
                delay(100);
            }
            
            // Stop motors
            setMotorPWM(MOTOR_FL_PIN, MOTOR_MIN);
            setMotorPWM(MOTOR_FR_PIN, MOTOR_MIN);
            setMotorPWM(MOTOR_RL_PIN, MOTOR_MIN);
            setMotorPWM(MOTOR_RR_PIN, MOTOR_MIN);
            Serial.read(); // Clear serial
            Serial.println("✓ Test mode ended - motors stopped");
        }
    }
}
