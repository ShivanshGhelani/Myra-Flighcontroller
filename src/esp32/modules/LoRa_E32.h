/**
 * LoRa E32 Module - Header
 * EBYTE E32-433T30D LoRa Communication
 */

#ifndef LORA_E32_H
#define LORA_E32_H

#include <Arduino.h>
#include "Config.h"

// E32 Module Operating Modes (M1, M0)
enum E32Mode {
    MODE_NORMAL = 0,      // M1=0, M0=0: Normal transmission/reception
    MODE_WAKEUP = 1,      // M1=0, M0=1: Wake-up mode
    MODE_POWERSAVE = 2,   // M1=1, M0=0: Power saving mode
    MODE_SLEEP = 3        // M1=1, M0=1: Sleep mode (configuration)
};

// Telemetry packet structure
struct TelemetryPacket {
    uint32_t timestamp;      // Milliseconds since boot
    float roll_kp;
    float roll_ki;
    float roll_kd;
    float pitch_kp;
    float pitch_ki;
    float pitch_kd;
    float yaw_kp;
    float yaw_ki;
    float yaw_kd;
    float roll_angle;        // Current attitude
    float pitch_angle;
    float yaw_angle;
    float altitude;          // Meters
    int8_t rssi;            // Signal strength
    uint8_t armed;          // 0=disarmed, 1=armed
    uint8_t checksum;       // Simple XOR checksum
} __attribute__((packed));

// Initialize LoRa module
bool setupLoRa();

// Set operating mode
void setLoRaMode(E32Mode mode);

// Send telemetry packet
bool sendTelemetry(const TelemetryPacket& packet);

// Send raw text (for debugging)
void sendLoRaText(const String& text);

// Check if module is ready (AUX pin high)
bool isLoRaReady();

// Calculate checksum
uint8_t calculateChecksum(const TelemetryPacket& packet);

// Get LoRa RSSI (if supported)
int8_t getLoRaRSSI();

#endif // LORA_E32_H
