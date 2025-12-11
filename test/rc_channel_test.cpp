#include <Arduino.h>

// iBUS protocol decoder for all 14 channels
#define IBUS_CHANNELS 14
uint16_t rc_channels[IBUS_CHANNELS] = {1500};
unsigned long rc_last_update_time = 0;

static uint8_t ibusPacket[32];
static uint8_t ibusIndex = 0;
static unsigned long lastByteTime = 0;

uint16_t calculateChecksum(uint8_t* data, uint8_t length) {
    uint16_t checksum = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) {
        checksum -= data[i];
    }
    return checksum;
}

void decodeIbusPacket() {
    if (ibusPacket[0] == 0x20 && ibusPacket[1] == 0x40) {
        uint16_t receivedChecksum = ibusPacket[30] | (ibusPacket[31] << 8);
        uint16_t calculatedChecksum = calculateChecksum(ibusPacket, 30);
        
        if (receivedChecksum == calculatedChecksum) {
            for (uint8_t i = 0; i < IBUS_CHANNELS; i++) {
                rc_channels[i] = ibusPacket[2 + (i * 2)] | (ibusPacket[3 + (i * 2)] << 8);
            }
            rc_last_update_time = millis();
        }
    }
}

void readIbus() {
    while (Serial1.available()) {
        uint8_t inByte = Serial1.read();
        unsigned long currentTime = millis();
        
        if (currentTime - lastByteTime > 3) {
            ibusIndex = 0;
        }
        lastByteTime = currentTime;
        
        if (ibusIndex == 0 && inByte != 0x20) continue;
        if (ibusIndex == 1 && inByte != 0x40) {
            ibusIndex = 0;
            continue;
        }
        
        ibusPacket[ibusIndex++] = inByte;
        
        if (ibusIndex == 32) {
            ibusIndex = 0;
            decodeIbusPacket();
        }
    }
}

const char* getChannelName(int ch) {
    switch (ch) {
        case 0: return "CH1-ROLL    ";
        case 1: return "CH2-PITCH   ";
        case 2: return "CH3-THROTTLE";
        case 3: return "CH4-YAW     ";
        case 4: return "CH5-SWA     ";
        case 5: return "CH6-SWB     ";
        case 6: return "CH7-SWC     ";
        case 7: return "CH8-SWD     ";
        case 8: return "CH9-VRA     ";
        case 9: return "CH10-VRB    ";
        case 10: return "CH11        ";
        case 11: return "CH12        ";
        case 12: return "CH13        ";
        case 13: return "CH14        ";
        default: return "UNKNOWN     ";
    }
}

const char* getPosition(uint16_t pwm) {
    if (pwm < 1100) return "LOW    ";
    if (pwm < 1400) return "LOW-MID";
    if (pwm < 1600) return "CENTER ";
    if (pwm < 1900) return "MID-HI ";
    return "HIGH   ";
}

int getPercent(uint16_t pwm) {
    return map(pwm, 1000, 2000, -100, 100);
}

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1);  // iBUS on Serial1 RX (Pin 0)
    
    delay(2000);
    
    Serial.println("\n╔════════════════════════════════════════════════════════════════════════════╗");
    Serial.println("║         iBUS RC RECEIVER - ALL 14 CHANNELS TEST                        ║");
    Serial.println("╚════════════════════════════════════════════════════════════════════════════╝");
    Serial.println();
    Serial.println("FlySky FS-iA10B Receiver → Teensy 4.1 Serial1 RX (Pin 0)");
    Serial.println("Protocol: iBUS (115200 baud, 8N1)");
    Serial.println("Channels: 14 (CH1-CH10 used, CH11-CH14 available)");
    Serial.println();
    Serial.println("TRANSMITTER MAPPING (FlySky i6X/i6S):");
    Serial.println("  CH1  = Right Stick LEFT/RIGHT (ROLL)");
    Serial.println("  CH2  = Right Stick UP/DOWN (PITCH)");
    Serial.println("  CH3  = Left Stick UP/DOWN (THROTTLE)");
    Serial.println("  CH4  = Left Stick LEFT/RIGHT (YAW)");
    Serial.println("  CH5  = Switch A (2-pos) - ARM");
    Serial.println("  CH6  = Switch B (3-pos)");
    Serial.println("  CH7  = Switch C (3-pos) - FLIGHT MODE");
    Serial.println("  CH8  = Switch D (2-pos)");
    Serial.println("  CH9  = Knob VRA (Variable)");
    Serial.println("  CH10 = Knob VRB (Variable)");
    Serial.println("  CH11-14 = Auxiliary (if configured)");
    Serial.println();
    Serial.println("✓ iBUS decoder initialized");
    Serial.println("✓ Waiting for receiver signal...");
    Serial.println();
    
    // Initialize channels
    for (int i = 0; i < IBUS_CHANNELS; i++) {
        rc_channels[i] = (i == 2) ? 1000 : 1500;  // CH3 throttle low, others center
    }
}

void loop() {
    static uint32_t last_print = 0;
    
    // Read iBUS packets
    readIbus();
    
    // Print at 5Hz
    if (millis() - last_print >= 200) {
        last_print = millis();
        
        bool signal_ok = (millis() - rc_last_update_time) < 500;
        
        Serial.println("\n╔════════════════════════════════════════════════════════════════════════════╗");
        if (signal_ok) {
            Serial.println("║  RC STATUS: ✓ CONNECTED                                                    ║");
        } else {
            Serial.println("║  RC STATUS: ✗ NO SIGNAL - Check receiver power and binding!               ║");
        }
        Serial.println("╠════════════════════════════════════════════════════════════════════════════╣");
        
        // Print all 14 channels in organized layout
        for (int i = 0; i < 14; i++) {
            Serial.print("║ ");
            Serial.print(getChannelName(i));
            Serial.print(" │ ");
            
            if (rc_channels[i] < 1000) Serial.print(" ");
            Serial.print(rc_channels[i]);
            Serial.print(" μs │ ");
            
            Serial.print(getPosition(rc_channels[i]));
            Serial.print(" │ ");
            
            int percent = getPercent(rc_channels[i]);
            if (percent >= 0) Serial.print(" ");
            if (abs(percent) < 100) Serial.print(" ");
            Serial.print(percent);
            Serial.println("%        ║");
            
            // Add separator after main channels
            if (i == 3 || i == 7 || i == 9) {
                Serial.println("╠════════════════════════════════════════════════════════════════════════════╣");
            }
        }
        
        Serial.println("╚════════════════════════════════════════════════════════════════════════════╝");
        
        // Analysis
        Serial.println("\nCHANNEL ACTIVITY ANALYSIS:");
        
        // Check which channels are moving (not at default)
        bool ch_active[14];
        int active_count = 0;
        
        for (int i = 0; i < 14; i++) {
            uint16_t expected = (i == 2) ? 1000 : 1500;  // CH3 throttle, others center
            ch_active[i] = (abs(rc_channels[i] - expected) > 50);
            if (ch_active[i]) active_count++;
        }
        
        if (active_count == 0) {
            Serial.println("  ℹ️  All channels at default position - Try moving sticks/switches!");
        } else {
            Serial.print("  ✓ Active channels: ");
            for (int i = 0; i < 14; i++) {
                if (ch_active[i]) {
                    Serial.print("CH");
                    Serial.print(i + 1);
                    Serial.print(" ");
                }
            }
            Serial.println();
        }
        
        // Arming check (CH5 > 1500)
        if (rc_channels[4] > 1500) {
            Serial.println("  ⚠️  ARM SWITCH ON (CH5 > 1500) - MOTORS CAN SPIN!");
        } else {
            Serial.println("  ✓ ARM SWITCH OFF (CH5 < 1500) - Safe");
        }
        
        // Flight mode check (CH7)
        uint16_t ch7 = rc_channels[6];
        if (ch7 < 1300) {
            Serial.println("  MODE: MANUAL (CH7 < 1300)");
        } else if (ch7 < 1700) {
            Serial.println("  MODE: ALTITUDE HOLD (CH7 1300-1700)");
        } else {
            Serial.println("  MODE: AUTO/GPS (CH7 > 1700)");
        }
        
        // Update rate
        Serial.print("\nLast update: ");
        Serial.print(millis() - rc_last_update_time);
        Serial.println(" ms ago");
    }
}
