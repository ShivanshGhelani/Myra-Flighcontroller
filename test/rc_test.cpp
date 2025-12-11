#include <Arduino.h>

// RC Input pins (from Config.h)
#define RC_ROLL_PIN       14
#define RC_PITCH_PIN      15
#define RC_THROTTLE_PIN   16
#define RC_YAW_PIN        17
#define RC_AUX1_PIN       18  // Mode switch
#define RC_AUX2_PIN       19  // ARM switch

// RC channel variables
volatile uint32_t rc_roll_start = 0;
volatile uint32_t rc_pitch_start = 0;
volatile uint32_t rc_throttle_start = 0;
volatile uint32_t rc_yaw_start = 0;
volatile uint32_t rc_aux1_start = 0;
volatile uint32_t rc_aux2_start = 0;

volatile uint16_t rc_roll = 1500;
volatile uint16_t rc_pitch = 1500;
volatile uint16_t rc_throttle = 1000;
volatile uint16_t rc_yaw = 1500;
volatile uint16_t rc_aux1 = 1500;
volatile uint16_t rc_aux2 = 1000;

volatile uint32_t rc_last_update = 0;

// ISR handlers
void rollISR() {
    if (digitalReadFast(RC_ROLL_PIN)) {
        rc_roll_start = micros();
    } else {
        uint32_t width = micros() - rc_roll_start;
        if (width > 800 && width < 2200) {
            rc_roll = width;
            rc_last_update = millis();
        }
    }
}

void pitchISR() {
    if (digitalReadFast(RC_PITCH_PIN)) {
        rc_pitch_start = micros();
    } else {
        uint32_t width = micros() - rc_pitch_start;
        if (width > 800 && width < 2200) {
            rc_pitch = width;
            rc_last_update = millis();
        }
    }
}

void throttleISR() {
    if (digitalReadFast(RC_THROTTLE_PIN)) {
        rc_throttle_start = micros();
    } else {
        uint32_t width = micros() - rc_throttle_start;
        if (width > 800 && width < 2200) {
            rc_throttle = width;
            rc_last_update = millis();
        }
    }
}

void yawISR() {
    if (digitalReadFast(RC_YAW_PIN)) {
        rc_yaw_start = micros();
    } else {
        uint32_t width = micros() - rc_yaw_start;
        if (width > 800 && width < 2200) {
            rc_yaw = width;
            rc_last_update = millis();
        }
    }
}

void aux1ISR() {
    if (digitalReadFast(RC_AUX1_PIN)) {
        rc_aux1_start = micros();
    } else {
        uint32_t width = micros() - rc_aux1_start;
        if (width > 800 && width < 2200) {
            rc_aux1 = width;
            rc_last_update = millis();
        }
    }
}

void aux2ISR() {
    if (digitalReadFast(RC_AUX2_PIN)) {
        rc_aux2_start = micros();
    } else {
        uint32_t width = micros() - rc_aux2_start;
        if (width > 800 && width < 2200) {
            rc_aux2 = width;
            rc_last_update = millis();
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
    Serial.println("║            RC INPUT CHANNEL TEST - TEENSY 4.1              ║");
    Serial.println("╚════════════════════════════════════════════════════════════════╝");
    Serial.println();
    Serial.println("RC Channel Mapping:");
    Serial.println("  ROLL     (Ch1) → Pin 14 → Right Stick LEFT/RIGHT");
    Serial.println("  PITCH    (Ch2) → Pin 15 → Right Stick UP/DOWN");
    Serial.println("  THROTTLE (Ch3) → Pin 16 → Left Stick UP/DOWN");
    Serial.println("  YAW      (Ch4) → Pin 17 → Left Stick LEFT/RIGHT");
    Serial.println("  AUX1     (Ch5) → Pin 18 → Mode Switch (3-pos)");
    Serial.println("  AUX2     (Ch6) → Pin 19 → ARM Switch (2-pos)");
    Serial.println();
    Serial.println("PWM Range: 1000-2000 μs (Center: 1500 μs)");
    Serial.println();
    
    // Setup RC input pins
    pinMode(RC_ROLL_PIN, INPUT);
    pinMode(RC_PITCH_PIN, INPUT);
    pinMode(RC_THROTTLE_PIN, INPUT);
    pinMode(RC_YAW_PIN, INPUT);
    pinMode(RC_AUX1_PIN, INPUT);
    pinMode(RC_AUX2_PIN, INPUT);
    
    // Attach interrupts
    attachInterrupt(digitalPinToInterrupt(RC_ROLL_PIN), rollISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RC_PITCH_PIN), pitchISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RC_THROTTLE_PIN), throttleISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RC_YAW_PIN), yawISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RC_AUX1_PIN), aux1ISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RC_AUX2_PIN), aux2ISR, CHANGE);
    
    Serial.println("✓ RC interrupts attached");
    Serial.println("✓ Waiting for RC signal...");
    Serial.println();
    
    delay(1000);
}

// Convert PWM to percentage (-100% to +100%, center = 0%)
int pwmToPercent(uint16_t pwm) {
    return map(pwm, 1000, 2000, -100, 100);
}

// Get position string
const char* getPositionString(uint16_t pwm) {
    if (pwm < 1400) return "LOW ";
    if (pwm > 1600) return "HIGH";
    return "MID ";
}

// Get 3-position switch state
const char* get3PosSwitch(uint16_t pwm) {
    if (pwm < 1300) return "POS-1 (Manual)    ";
    if (pwm > 1700) return "POS-3 (GPS Hold)  ";
    return "POS-2 (Alt Hold)  ";
}

// Get 2-position switch state
const char* get2PosSwitch(uint16_t pwm) {
    if (pwm < 1500) return "DISARMED";
    return "ARMED   ";
}

// Check arming condition
bool checkArmingCondition() {
    // Throttle LOW (< 1100) and Yaw RIGHT (> 1700)
    return (rc_throttle < 1100 && rc_yaw > 1700);
}

void loop() {
    static uint32_t last_print = 0;
    
    // Print at 5Hz
    if (millis() - last_print >= 200) {
        last_print = millis();
        
        // Check RC signal timeout
        bool rc_connected = (millis() - rc_last_update) < 500;
        
        // Clear screen and print header
        Serial.println("\n\n");
        Serial.println("╔════════════════════════════════════════════════════════════════════════════╗");
        if (rc_connected) {
            Serial.println("║  RC STATUS: ✓ CONNECTED                                                    ║");
        } else {
            Serial.println("║  RC STATUS: ✗ NO SIGNAL - Check receiver power and binding!               ║");
        }
        Serial.println("╠════════════════════════════════════════════════════════════════════════════╣");
        
        // Print channel values
        Serial.print("║  ROLL     (Ch1)  │ ");
        Serial.print(rc_roll);
        Serial.print(" μs │ ");
        Serial.print(getPositionString(rc_roll));
        Serial.print(" │ ");
        if (pwmToPercent(rc_roll) >= 0) Serial.print(" ");
        Serial.print(pwmToPercent(rc_roll));
        Serial.println("%                              ║");
        
        Serial.print("║  PITCH    (Ch2)  │ ");
        Serial.print(rc_pitch);
        Serial.print(" μs │ ");
        Serial.print(getPositionString(rc_pitch));
        Serial.print(" │ ");
        if (pwmToPercent(rc_pitch) >= 0) Serial.print(" ");
        Serial.print(pwmToPercent(rc_pitch));
        Serial.println("%                              ║");
        
        Serial.print("║  THROTTLE (Ch3)  │ ");
        Serial.print(rc_throttle);
        Serial.print(" μs │ ");
        Serial.print(getPositionString(rc_throttle));
        Serial.print(" │ ");
        if (pwmToPercent(rc_throttle) >= 0) Serial.print(" ");
        Serial.print(pwmToPercent(rc_throttle));
        Serial.println("%                              ║");
        
        Serial.print("║  YAW      (Ch4)  │ ");
        Serial.print(rc_yaw);
        Serial.print(" μs │ ");
        Serial.print(getPositionString(rc_yaw));
        Serial.print(" │ ");
        if (pwmToPercent(rc_yaw) >= 0) Serial.print(" ");
        Serial.print(pwmToPercent(rc_yaw));
        Serial.println("%                              ║");
        
        Serial.println("╠════════════════════════════════════════════════════════════════════════════╣");
        
        Serial.print("║  AUX1 - MODE     │ ");
        Serial.print(rc_aux1);
        Serial.print(" μs │ ");
        Serial.print(get3PosSwitch(rc_aux1));
        Serial.println("                      ║");
        
        Serial.print("║  AUX2 - ARM      │ ");
        Serial.print(rc_aux2);
        Serial.print(" μs │ ");
        Serial.print(get2PosSwitch(rc_aux2));
        Serial.println("                                    ║");
        
        Serial.println("╠════════════════════════════════════════════════════════════════════════════╣");
        
        // Arming condition check
        if (checkArmingCondition()) {
            Serial.println("║  ⚠️  ARMING CONDITION MET: Throttle LOW + Yaw RIGHT                        ║");
        } else {
            Serial.println("║  ℹ️  Arming: Set Throttle LOW (<1100) + Yaw RIGHT (>1700)                 ║");
        }
        
        Serial.println("╚════════════════════════════════════════════════════════════════════════════╝");
        
        // Instructions
        Serial.println("\nTEST INSTRUCTIONS:");
        Serial.println("1. ROLL stick    → Move right stick LEFT/RIGHT (should see 1000-2000)");
        Serial.println("2. PITCH stick   → Move right stick UP/DOWN (should see 1000-2000)");
        Serial.println("3. THROTTLE stick→ Move left stick UP/DOWN (should see 1000-2000)");
        Serial.println("4. YAW stick     → Move left stick LEFT/RIGHT (should see 1000-2000)");
        Serial.println("5. MODE switch   → Toggle 3-pos switch (Manual/AltHold/GPSHold)");
        Serial.println("6. ARM switch    → Toggle 2-pos switch (Disarmed/Armed)");
        Serial.println("7. ARMING test   → Throttle LOW + Yaw RIGHT = Arming condition");
    }
}
