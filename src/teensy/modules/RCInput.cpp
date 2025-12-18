/**
 * RC Input Module - iBUS Implementation
 * Protocol: iBUS (115200 baud, 8N1)
 * FlySky FS-iA10B receiver → Teensy Serial2 (Pin 7 = RX)
 */

#include "RCInput.h"

// RC Input Data (iBUS channel values 1000-2000)
uint16_t rc_channels[IBUS_CHANNELS] = {1500};
unsigned long rc_last_update_time = 0;
bool rc_signal_detected = false;

// RC input mapped values
float rc_roll_input = 0.0f;
float rc_pitch_input = 0.0f;
float rc_yaw_input = 0.0f;
float rc_throttle_input = 0.0f;

// iBUS packet buffer and decoder state
static uint8_t ibusPacket[32];       // 32-byte iBUS packet buffer
static uint8_t ibusIndex = 0;        // Current packet index
static unsigned long lastByteTime = 0;  // Last byte receive time

// ===== IBUS CHECKSUM CALCULATION =====
uint16_t calculateChecksum(uint8_t* data, uint8_t length) {
    uint16_t checksum = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) {
        checksum -= data[i];
    }
    return checksum;
}

// ===== IBUS PACKET DECODER =====
void decodeIbusPacket() {
    // iBUS packet structure (32 bytes total):
    // [0-1]   = 0x20 0x40 (header)
    // [2-29]  = 14 channels (2 bytes each, little-endian)
    // [30-31] = Checksum (little-endian)
    
    if (ibusPacket[0] == 0x20 && ibusPacket[1] == 0x40) {
        // Calculate checksum
        uint16_t receivedChecksum = ibusPacket[30] | (ibusPacket[31] << 8);
        uint16_t calculatedChecksum = calculateChecksum(ibusPacket, 30);
        
        if (receivedChecksum == calculatedChecksum) {
            // Extract all 14 channels (16-bit each, little-endian)
            for (uint8_t i = 0; i < IBUS_CHANNELS; i++) {
                rc_channels[i] = ibusPacket[2 + (i * 2)] | (ibusPacket[3 + (i * 2)] << 8);
            }
            
            rc_last_update_time = millis();
            rc_signal_detected = true;
        }
    }
}

// ===== SETUP RC INPUT =====
void setupRC() {
    // DEBUG_SERIAL.println("[RC] Initializing iBUS receiver...");
    
    // Initialize iBUS serial: 115200 baud, 8 data bits, no parity, 1 stop bit
    IBUS_SERIAL.begin(115200, SERIAL_8N1);
    
    // Initialize all channels to center/minimum
    for (uint8_t i = 0; i < IBUS_CHANNELS; i++) {
        rc_channels[i] = (i == 2) ? RC_MIN_PULSE : RC_MID_PULSE;  // CH3 (throttle) = min, others = center
    }
    
    DEBUG_SERIAL.println("  Protocol: iBUS (115200 baud)");
    DEBUG_SERIAL.println("  Channels: 14 (10 used)");
    DEBUG_SERIAL.println("  Pin: Serial2 RX (GPIO 7)");
    DEBUG_SERIAL.println("  Status: Waiting for signal...");
}

// ===== READ AND DECODE IBUS =====
void readIbus() {
    while (IBUS_SERIAL.available()) {
        uint8_t inByte = IBUS_SERIAL.read();
        unsigned long currentTime = millis();
        
        // Reset packet if gap between bytes > 3ms (indicates new packet)
        if (currentTime - lastByteTime > 3) {
            ibusIndex = 0;
        }
        lastByteTime = currentTime;
        
        // Wait for start bytes (0x20 0x40)
        if (ibusIndex == 0 && inByte != 0x20) {
            continue;  // Not start byte, skip
        }
        if (ibusIndex == 1 && inByte != 0x40) {
            ibusIndex = 0;  // Invalid second byte, reset
            continue;
        }
        
        // Store byte in packet buffer
        ibusPacket[ibusIndex++] = inByte;
        
        // Complete packet received (32 bytes)
        if (ibusIndex == 32) {
            ibusIndex = 0;
            decodeIbusPacket();
        }
    }
}

// ===== UPDATE RC INPUT MAPPINGS =====
void updateRCInputs() {
    // Map iBUS channels to flight inputs
    // Roll: CH1 (1000-2000) -> (-1.0 to +1.0)
    rc_roll_input = (rc_channels[0] - RC_MID_PULSE) / 500.0f;
    
    // Pitch: CH2 (1000-2000) -> (-1.0 to +1.0)
    rc_pitch_input = (rc_channels[1] - RC_MID_PULSE) / 500.0f;
    
    // Yaw: CH4 (1000-2000) -> (-1.0 to +1.0)
    rc_yaw_input = (rc_channels[3] - RC_MID_PULSE) / 500.0f;
    
    // Throttle: CH3 (1000-2000) -> (0.0 to 1.0)
    rc_throttle_input = (rc_channels[2] - RC_MIN_PULSE) / 1000.0f;
    
    // Apply deadband to sticks (RC_DEADBAND from Config.h, normalized to ±1.0 range)
    float deadband = RC_DEADBAND / 500.0f;  // Convert µs to normalized (10µs / 500µs = 0.02)
    if (abs(rc_roll_input) < deadband) rc_roll_input = 0.0f;
    if (abs(rc_pitch_input) < deadband) rc_pitch_input = 0.0f;
    if (abs(rc_yaw_input) < deadband) rc_yaw_input = 0.0f;
    
    // Clamp values to safe ranges
    rc_roll_input = constrain(rc_roll_input, -1.0f, 1.0f);
    rc_pitch_input = constrain(rc_pitch_input, -1.0f, 1.0f);
    rc_yaw_input = constrain(rc_yaw_input, -1.0f, 1.0f);
    rc_throttle_input = constrain(rc_throttle_input, 0.0f, 1.0f);
}

// ===== FLIGHT MODE FROM CH7 =====
int getFlightMode() {
    // Channel 7 (Switch C) determines flight mode
    // Manual: < 1300 | Altitude: 1300-1700 | Auto: > 1700
    uint16_t ch7 = rc_channels[6];
    
    if (ch7 < 1300) {
        return FLIGHT_MODE_MANUAL;
    } else if (ch7 < 1700) {
        return FLIGHT_MODE_ALTITUDE;
    } else {
        return FLIGHT_MODE_AUTO;
    }
}

// ===== ARM STATUS FROM CH5 =====
bool isArmed() {
    // Channel 5 (Switch A) - Armed when HIGH (> 1500)
    return rc_channels[4] > 1500;
}

// ===== RETURN TO HOME FROM CH8 =====
bool isRTH() {
    // Channel 8 (Switch D) - RTH when HIGH (> 1500)
    return rc_channels[7] > 1500;
}

// ===== RC SIGNAL VALIDITY CHECK =====
bool isRCValid() {
    // Check if iBUS signal received within last 500ms
    unsigned long now = millis();
    return rc_signal_detected && ((now - rc_last_update_time) < RC_TIMEOUT);
}
