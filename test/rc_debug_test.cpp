/**
 * RC DEBUG TEST - Raw iBUS Signal Analyzer
 * 
 * This test shows EXACTLY what's happening:
 * - Is Serial1 receiving ANY bytes?
 * - Are we seeing 0x20 0x40 headers?
 * - What bytes are being received?
 * - Packet timing analysis
 * 
 * Use this to diagnose: wiring issues, receiver problems, or baud rate mismatches
 */

#include <Arduino.h>

// Statistics
unsigned long totalBytesReceived = 0;
unsigned long headersFound = 0;
unsigned long validPackets = 0;
unsigned long lastByteTime = 0;
unsigned long lastStatsTime = 0;

// Raw packet buffer for inspection
uint8_t rawBuffer[50];
uint8_t bufferIndex = 0;

// iBUS packet
uint8_t ibusPacket[32];
uint8_t ibusIndex = 0;

uint16_t calculateChecksum(uint8_t* data, uint8_t length) {
    uint16_t checksum = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) {
        checksum -= data[i];
    }
    return checksum;
}

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1);  // iBUS on Serial1 RX (Pin 0)
    
    delay(2000);
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════════════════╗");
    Serial.println("║           RC DEBUG TEST - iBUS SIGNAL ANALYZER                    ║");
    Serial.println("╠═══════════════════════════════════════════════════════════════════════╣");
    Serial.println("║  This test shows RAW serial data from FlySky receiver             ║");
    Serial.println("║  • Serial1 RX Pin 0 @ 115200 baud                                 ║");
    Serial.println("║  • Looking for iBUS packets: 0x20 0x40 + 28 bytes + checksum      ║");
    Serial.println("╚═══════════════════════════════════════════════════════════════════════╝");
    Serial.println();
    Serial.println("DIAGNOSTICS:");
    Serial.println("  → Checking if receiver is transmitting...");
    Serial.println("  → Monitoring for iBUS headers (0x20 0x40)...");
    Serial.println("  → Validating packet checksums...");
    Serial.println();
    
    lastStatsTime = millis();
}

void loop() {
    unsigned long now = millis();
    
    // Read all available bytes
    while (Serial1.available()) {
        uint8_t inByte = Serial1.read();
        totalBytesReceived++;
        lastByteTime = now;
        
        // Store in raw buffer for inspection
        rawBuffer[bufferIndex++] = inByte;
        if (bufferIndex >= 50) bufferIndex = 0;
        
        // Reset on timeout (3ms gap = new packet)
        if (now - lastByteTime > 3) {
            ibusIndex = 0;
        }
        
        // Look for header bytes
        if (ibusIndex == 0 && inByte != 0x20) {
            continue;  // Not a header start
        }
        
        if (ibusIndex == 1 && inByte != 0x40) {
            ibusIndex = 0;  // Invalid second header byte
            continue;
        }
        
        // Found header!
        if (ibusIndex == 0 && inByte == 0x20) {
            headersFound++;
        }
        
        // Store byte
        ibusPacket[ibusIndex++] = inByte;
        
        // Complete packet?
        if (ibusIndex == 32) {
            ibusIndex = 0;
            
            // Validate checksum
            uint16_t receivedChecksum = ibusPacket[30] | (ibusPacket[31] << 8);
            uint16_t calculatedChecksum = calculateChecksum(ibusPacket, 30);
            
            if (receivedChecksum == calculatedChecksum) {
                validPackets++;
                
                // Extract channel 1 as a test
                uint16_t ch1 = ibusPacket[2] | (ibusPacket[3] << 8);
                
                Serial.print("✓ VALID PACKET! CH1=");
                Serial.print(ch1);
                Serial.print(" μs  (Valid: ");
                Serial.print(validPackets);
                Serial.println(")");
            } else {
                Serial.print("✗ BAD CHECKSUM (Calc:");
                Serial.print(calculatedChecksum, HEX);
                Serial.print(" Recv:");
                Serial.print(receivedChecksum, HEX);
                Serial.println(")");
            }
        }
    }
    
    // Print statistics every 2 seconds
    if (now - lastStatsTime > 2000) {
        lastStatsTime = now;
        
        Serial.println("\n═══════════════════════════════════════════════════════════════════");
        Serial.println("STATISTICS (Last 2 seconds):");
        Serial.println("═══════════════════════════════════════════════════════════════════");
        
        Serial.print("  Bytes received:      ");
        Serial.println(totalBytesReceived);
        
        Serial.print("  Headers found:       ");
        Serial.print(headersFound);
        Serial.print(" (0x20 0x40)");
        Serial.println();
        
        Serial.print("  Valid packets:       ");
        Serial.println(validPackets);
        
        Serial.print("  Expected rate:       ~110 packets/2s (55Hz)");
        Serial.println();
        
        // Diagnosis
        Serial.println();
        if (totalBytesReceived == 0) {
            Serial.println("⚠️  PROBLEM: NO BYTES RECEIVED!");
            Serial.println("    → Check wiring: Receiver iBUS → Teensy Pin 0 (RX1)");
            Serial.println("    → Check receiver power (solid RED LED = no signal)");
            Serial.println("    → Check receiver binding (flashing RED = not bound)");
            Serial.println("    → Is transmitter turned ON?");
        } else if (headersFound == 0) {
            Serial.println("⚠️  PROBLEM: Receiving bytes but NO iBUS headers!");
            Serial.print("    → Received ");
            Serial.print(totalBytesReceived);
            Serial.println(" bytes (wrong protocol?)");
            Serial.println("    → Expected iBUS format (0x20 0x40 start bytes)");
            Serial.println("    → Check receiver is in iBUS mode (not SBUS/PPM)");
            Serial.println();
            Serial.println("    First 20 bytes received (HEX):");
            Serial.print("    ");
            for (int i = 0; i < 20 && i < bufferIndex; i++) {
                if (rawBuffer[i] < 0x10) Serial.print("0");
                Serial.print(rawBuffer[i], HEX);
                Serial.print(" ");
            }
            Serial.println();
        } else if (validPackets == 0) {
            Serial.println("⚠️  PROBLEM: Headers found but NO valid packets!");
            Serial.println("    → Checksum failures (noisy connection?)");
            Serial.println("    → Check wire quality/length");
            Serial.println("    → Check ground connection");
        } else if (validPackets < 50) {
            Serial.println("⚠️  WARNING: Low packet rate (should be ~110/2s)");
            Serial.println("    → Signal intermittent or weak");
            Serial.println("    → Check receiver antenna orientation");
            Serial.println("    → Check transmitter battery");
        } else {
            Serial.println("✅ SIGNAL GOOD! iBUS receiving properly!");
            Serial.print("    ");
            Serial.print(validPackets);
            Serial.println(" valid packets in 2 seconds (~55Hz)");
        }
        
        Serial.println("═══════════════════════════════════════════════════════════════════");
        Serial.println();
        
        // Reset counters
        totalBytesReceived = 0;
        headersFound = 0;
        validPackets = 0;
    }
    
    // Warning if no data for 5 seconds
    if (totalBytesReceived == 0 && now - lastStatsTime > 1000) {
        static unsigned long lastWarning = 0;
        if (now - lastWarning > 5000) {
            lastWarning = now;
            Serial.println("⚠️  Still waiting for data on Serial1...");
            Serial.println("    Check: Receiver powered? Transmitter ON? Wiring correct?");
        }
    }
}
