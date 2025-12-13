/**
 * RC PORT SCANNER - Tests ALL Serial Ports
 * 
 * This scans Serial1, Serial2, Serial3, Serial4, Serial5
 * to find WHERE the iBUS data is actually coming from!
 */

#include <Arduino.h>

unsigned long lastReport = 0;
unsigned long bytesSerial1 = 0;
unsigned long bytesSerial2 = 0;
unsigned long bytesSerial3 = 0;
unsigned long bytesSerial4 = 0;
unsigned long bytesSerial5 = 0;

void setup() {
    Serial.begin(115200);
    
    // Initialize ALL hardware serial ports at 115200 baud
    Serial1.begin(115200, SERIAL_8N1);  // Pin 0 (RX1) + Pin 1 (TX1)
    Serial2.begin(115200, SERIAL_8N1);  // Pin 7 (RX2) + Pin 8 (TX2)
    Serial3.begin(115200, SERIAL_8N1);  // Pin 15 (RX3) + Pin 14 (TX3)
    Serial4.begin(115200, SERIAL_8N1);  // Pin 16 (RX4) + Pin 17 (TX4)
    Serial5.begin(115200, SERIAL_8N1);  // Pin 21 (RX5) + Pin 20 (TX5)
    
    delay(2000);
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════════════════╗");
    Serial.println("║              RC PORT SCANNER - Find iBUS Signal                    ║");
    Serial.println("╠═══════════════════════════════════════════════════════════════════════╣");
    Serial.println("║  Testing ALL Teensy serial ports to find receiver signal          ║");
    Serial.println("║                                                                    ║");
    Serial.println("║  Serial1: Pin 0 (RX1) ← EXPECTED iBUS connection                  ║");
    Serial.println("║  Serial2: Pin 7 (RX2)                                             ║");
    Serial.println("║  Serial3: Pin 15 (RX3)                                            ║");
    Serial.println("║  Serial4: Pin 16 (RX4)                                            ║");
    Serial.println("║  Serial5: Pin 21 (RX5)                                            ║");
    Serial.println("╚═══════════════════════════════════════════════════════════════════════╝");
    Serial.println();
    Serial.println("⏳ Scanning for data... (transmitter should be ON)");
    Serial.println();
    
    lastReport = millis();
}

void loop() {
    // Count bytes on each serial port
    while (Serial1.available()) {
        Serial1.read();
        bytesSerial1++;
    }
    
    while (Serial2.available()) {
        Serial2.read();
        bytesSerial2++;
    }
    
    while (Serial3.available()) {
        Serial3.read();
        bytesSerial3++;
    }
    
    while (Serial4.available()) {
        Serial4.read();
        bytesSerial4++;
    }
    
    while (Serial5.available()) {
        Serial5.read();
        bytesSerial5++;
    }
    
    // Report every 2 seconds
    if (millis() - lastReport > 2000) {
        lastReport = millis();
        
        Serial.println("═══════════════════════════════════════════════════════════════════");
        Serial.println("SCAN RESULTS (Last 2 seconds):");
        Serial.println("═══════════════════════════════════════════════════════════════════");
        
        // Serial1 (Pin 0 - EXPECTED)
        Serial.print("  Serial1 (Pin 0 RX):  ");
        Serial.print(bytesSerial1);
        Serial.print(" bytes");
        if (bytesSerial1 > 0) {
            Serial.print("  ✅ DATA FOUND!");
            if (bytesSerial1 > 200 && bytesSerial1 < 4000) {
                Serial.print("  [~");
                Serial.print(bytesSerial1 / 64);  // 32 bytes per packet * 2 seconds * 55Hz
                Serial.print(" packets - iBUS rate detected!]");
            }
        }
        Serial.println();
        
        // Serial2 (Pin 7)
        Serial.print("  Serial2 (Pin 7 RX):  ");
        Serial.print(bytesSerial2);
        Serial.print(" bytes");
        if (bytesSerial2 > 0) {
            Serial.print("  ⚠️  UNEXPECTED DATA on Pin 7!");
        }
        Serial.println();
        
        // Serial3 (Pin 15)
        Serial.print("  Serial3 (Pin 15 RX): ");
        Serial.print(bytesSerial3);
        Serial.print(" bytes");
        if (bytesSerial3 > 0) {
            Serial.print("  ⚠️  UNEXPECTED DATA on Pin 15!");
        }
        Serial.println();
        
        // Serial4 (Pin 16)
        Serial.print("  Serial4 (Pin 16 RX): ");
        Serial.print(bytesSerial4);
        Serial.print(" bytes");
        if (bytesSerial4 > 0) {
            Serial.print("  ⚠️  UNEXPECTED DATA on Pin 16!");
        }
        Serial.println();
        
        // Serial5 (Pin 21)
        Serial.print("  Serial5 (Pin 21 RX): ");
        Serial.print(bytesSerial5);
        Serial.print(" bytes");
        if (bytesSerial5 > 0) {
            Serial.print("  ⚠️  UNEXPECTED DATA on Pin 21!");
        }
        Serial.println();
        
        Serial.println("═══════════════════════════════════════════════════════════════════");
        
        // Diagnosis
        Serial.println();
        unsigned long totalBytes = bytesSerial1 + bytesSerial2 + bytesSerial3 + bytesSerial4 + bytesSerial5;
        
        if (totalBytes == 0) {
            Serial.println("❌ NO DATA on ANY serial port!");
            Serial.println("   → Receiver IS transmitting (solid RED LED)");
            Serial.println("   → Wiring IS correct (you confirmed)");
            Serial.println("   → But Teensy receives NOTHING");
            Serial.println();
            Serial.println("   POSSIBLE CAUSES:");
            Serial.println("   1. Receiver wire connected to WRONG PIN on receiver");
            Serial.println("      • Must use 'iBUS' or 'SERVO' pin (NOT individual PWM channels)");
            Serial.println("      • FS-iA10B usually has one iBUS output pin");
            Serial.println("   2. Wire broken/damaged (test continuity with multimeter)");
            Serial.println("   3. Receiver in wrong mode (PPM instead of iBUS)");
            Serial.println("   4. Receiver firmware issue (power cycle receiver)");
            Serial.println();
            Serial.println("   🔧 TRY THIS:");
            Serial.println("   → Check receiver pinout diagram - find iBUS output pin");
            Serial.println("   → Measure voltage on wire (should see ~3.3V with data)");
            Serial.println("   → Try powering receiver from different source");
        } else if (bytesSerial1 > 100) {
            Serial.println("✅ iBUS DATA FOUND on Serial1 (Pin 0) - CORRECT!");
            Serial.println("   → Previous test must have had a timing issue");
            Serial.println("   → Try uploading main FC code again");
        } else {
            Serial.println("⚠️  Data found on WRONG serial port!");
            Serial.println("   → Check which port has data above");
            Serial.println("   → Wire might be connected to wrong Teensy pin");
        }
        
        Serial.println();
        Serial.println("-------------------------------------------------------------------");
        Serial.println();
        
        // Reset counters
        bytesSerial1 = 0;
        bytesSerial2 = 0;
        bytesSerial3 = 0;
        bytesSerial4 = 0;
        bytesSerial5 = 0;
    }
}
