/**
 * LoRa E32 Module - Implementation
 * EBYTE E32-433T30D LoRa Communication
 */

#include "LoRa_E32.h"

// UART for LoRa communication - using Serial1 for LoRa, Serial for debug
HardwareSerial LoRaSerial(1); // UART1 (will map to GPIO43/44)

bool setupLoRa() {
    DEBUG_SERIAL.println("[LoRa] Initializing E32-433T30D...");
    
    // Configure mode pins
    pinMode(LORA_M0_PIN, OUTPUT);
    pinMode(LORA_M1_PIN, OUTPUT);
    pinMode(LORA_AUX_PIN, INPUT);
    
    // Start in sleep mode for configuration
    setLoRaMode(MODE_SLEEP);
    delay(100);
    
    // Initialize UART1 on GPIO 43/44 (default 9600 baud for E32 modules)
    LoRaSerial.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
    delay(100);
    
    DEBUG_SERIAL.print("  TX (TXD0): GPIO ");
    DEBUG_SERIAL.println(LORA_TX_PIN);
    DEBUG_SERIAL.print("  RX (RXD0): GPIO ");
    DEBUG_SERIAL.println(LORA_RX_PIN);
    DEBUG_SERIAL.print("  M0: GPIO ");
    DEBUG_SERIAL.println(LORA_M0_PIN);
    DEBUG_SERIAL.print("  M1: GPIO ");
    DEBUG_SERIAL.println(LORA_M1_PIN);
    DEBUG_SERIAL.print("  AUX: GPIO ");
    DEBUG_SERIAL.print(LORA_AUX_PIN);
    DEBUG_SERIAL.print(" (");
    DEBUG_SERIAL.print(isLoRaReady() ? "HIGH" : "LOW");
    DEBUG_SERIAL.println(")");
    
    // Switch to normal mode
    setLoRaMode(MODE_NORMAL);
    delay(200);
    
    // Wait for module ready (AUX goes high)
    unsigned long timeout = millis();
    while (!isLoRaReady() && (millis() - timeout < 2000)) {
        delay(10);
    }
    
    if (isLoRaReady()) {
        DEBUG_SERIAL.println("  Status: OK (AUX=HIGH, Ready)");
        
        // Send test message
        DEBUG_SERIAL.println("  Testing transmission...");
        LoRaSerial.println("LoRa TEST from ESP32");
        delay(100);
        
        // Check for any response/echo
        if (LoRaSerial.available()) {
            DEBUG_SERIAL.print("  Received: ");
            while (LoRaSerial.available()) {
                DEBUG_SERIAL.write(LoRaSerial.read());
            }
            DEBUG_SERIAL.println();
        } else {
            DEBUG_SERIAL.println("  No echo (normal for LoRa - transmit only)");
        }
        
        return true;
    } else {
        DEBUG_SERIAL.println("  ERROR: AUX pin LOW (module not ready)");
        DEBUG_SERIAL.println("  Check: VCC=5V, GND, M0/M1 wiring");
        return false;
    }
}

void setLoRaMode(E32Mode mode) {
    switch (mode) {
        case MODE_NORMAL:
            digitalWrite(LORA_M0_PIN, LOW);
            digitalWrite(LORA_M1_PIN, LOW);
            break;
        case MODE_WAKEUP:
            digitalWrite(LORA_M0_PIN, HIGH);
            digitalWrite(LORA_M1_PIN, LOW);
            break;
        case MODE_POWERSAVE:
            digitalWrite(LORA_M0_PIN, LOW);
            digitalWrite(LORA_M1_PIN, HIGH);
            break;
        case MODE_SLEEP:
            digitalWrite(LORA_M0_PIN, HIGH);
            digitalWrite(LORA_M1_PIN, HIGH);
            break;
    }
    delay(50); // Mode switch delay
}

bool isLoRaReady() {
    return digitalRead(LORA_AUX_PIN) == HIGH;
}

uint8_t calculateChecksum(const TelemetryPacket& packet) {
    uint8_t checksum = 0;
    const uint8_t* ptr = (const uint8_t*)&packet;
    // XOR all bytes except the checksum field itself
    for (size_t i = 0; i < sizeof(TelemetryPacket) - 1; i++) {
        checksum ^= ptr[i];
    }
    return checksum;
}

bool sendTelemetry(const TelemetryPacket& packet) {
    // Check if module is ready
    if (!isLoRaReady()) {
        static unsigned long lastWarning = 0;
        if (millis() - lastWarning >= 5000) {
            lastWarning = millis();
            DEBUG_SERIAL.println("[LoRa] WARNING: AUX=LOW, module not ready");
        }
        return false;
    }
    
    // Send binary packet
    size_t written = LoRaSerial.write((const uint8_t*)&packet, sizeof(packet));
    
    // Check for any received data (shouldn't happen in normal mode, but useful for debug)
    if (LoRaSerial.available()) {
        DEBUG_SERIAL.print("[LoRa] RX: ");
        while (LoRaSerial.available()) {
            DEBUG_SERIAL.write(LoRaSerial.read());
        }
        DEBUG_SERIAL.println();
    }
    
    return (written == sizeof(packet));
}

void sendLoRaText(const String& text) {
    if (isLoRaReady()) {
        LoRaSerial.println(text);
    } else {
        DEBUG_SERIAL.println("[LoRa] Cannot send: AUX=LOW");
    }
}

int8_t getLoRaRSSI() {
    // E32 modules don't provide RSSI over UART by default
    // Would need to read configuration or use external signal strength measurement
    // Return dummy value for now
    return -80; // dBm (placeholder)
}
