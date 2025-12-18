/**
 * I2C Communication Module - Implementation
 * ESP32-S3 Master <-> Teensy 4.1 Slave
 */

#include "I2CComm.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// ============================================================================
// I2C MUTEX - THREAD-SAFE protection for AsyncWebServer
// ============================================================================
static SemaphoreHandle_t i2cMutex = NULL;

void setupI2CMaster() {
    DEBUG_SERIAL.println("[I2C] Initializing as Master...");
    
    // Create FreeRTOS mutex for thread-safe I2C access
    i2cMutex = xSemaphoreCreateMutex();
    if (i2cMutex == NULL) {
        DEBUG_SERIAL.println("[I2C] ERROR: Mutex creation failed!");
        while (1) delay(10); // Halt - cannot proceed without mutex
    }
    DEBUG_SERIAL.println("[I2C] Mutex created successfully");
    
    // Initialize I2C on specified pins
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ);
    
    DEBUG_SERIAL.print("  SDA: GPIO ");
    DEBUG_SERIAL.println(I2C_SDA_PIN);
    DEBUG_SERIAL.print("  SCL: GPIO ");
    DEBUG_SERIAL.println(I2C_SCL_PIN);
    DEBUG_SERIAL.print("  Teensy Address: 0x");
    DEBUG_SERIAL.println(TEENSY_I2C_ADDR, HEX);
    DEBUG_SERIAL.println("  Status: OK");
}

// Cache last valid PID data
static PIDParams lastValidPID = {};
static bool hasValidPID = false;

I2CResult requestPIDValues(PIDParams& params) {
    // Acquire mutex with timeout (thread-safe for AsyncWebServer)
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        DEBUG_SERIAL.println("[I2C] Mutex timeout, PID request skipped");
        if (hasValidPID) {
            params = lastValidPID;
            return I2C_CACHED;
        }
        return I2C_FAIL;
    }
    
    // Send GET_PID command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_PID);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.print("[I2C] Error requesting PID: ");
        DEBUG_SERIAL.println(error);
        if (hasValidPID) {
            params = lastValidPID;
            return I2C_CACHED;
        }
        return I2C_FAIL;
    }
    
    delay(10); // Give Teensy time to prepare response
    
    // Request 10 floats = 40 bytes (cascaded PID structure)
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 40);
    
    if (bytesReceived != 40) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.print("[I2C] Incomplete data received: ");
        DEBUG_SERIAL.print(bytesReceived);
        DEBUG_SERIAL.println(" bytes");
        if (hasValidPID) {
            params = lastValidPID;
            return I2C_CACHED;
        }
        return I2C_FAIL;
    }
    
    // Read PID values (10 floats)
    uint8_t* ptr = (uint8_t*)&params;
    for (int i = 0; i < 40; i++) {
        ptr[i] = Wire.read();
    }
    
    // Cache valid data
    lastValidPID = params;
    hasValidPID = true;
    
    xSemaphoreGive(i2cMutex); // Release mutex
    
    // Log only occasionally (every 5 seconds) to avoid spam
    static unsigned long lastLog = 0;
    if (millis() - lastLog >= 5000) {
        lastLog = millis();
        DEBUG_SERIAL.println("[I2C] PID values received from Teensy");
    }
    return I2C_OK;
}

bool sendPIDValues(const PIDParams& params) {
    // Acquire mutex with timeout (thread-safe for AsyncWebServer)
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        DEBUG_SERIAL.println("[I2C] Mutex timeout, PID send skipped");
        return false;
    }
    
    DEBUG_SERIAL.println("[I2C] Sending PID values to Teensy...");
    
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_SET_PID);
    
    // Send PIDParams structure (9 floats = 36 bytes)
    const uint8_t* ptr = (const uint8_t*)&params;
    for (int i = 0; i < sizeof(PIDParams); i++) {
        Wire.write(ptr[i]);
    }
    
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.printf("[I2C] Error sending PID: %d\n", error);
        return false;
    }
    
    delay(10); // Give Teensy time to process
    
    // Wait for ACK
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 1);
    if (bytesReceived == 1) {
        uint8_t ack = Wire.read();
        xSemaphoreGive(i2cMutex);
        if (ack == CMD_ACK) {
            DEBUG_SERIAL.println("[I2C] ✓ PID values sent and acknowledged");
            return true;
        }
        DEBUG_SERIAL.printf("[I2C] Wrong ACK received: 0x%02X\n", ack);
        return false;
    }
    
    xSemaphoreGive(i2cMutex);
    DEBUG_SERIAL.println("[I2C] No ACK received from Teensy");
    return false;
}

bool savePIDToTeensy() {
    // Acquire mutex for thread-safe I2C access
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        DEBUG_SERIAL.println("[I2C] Mutex timeout, save skipped");
        return false;
    }
    
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_SAVE_PID);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error sending SAVE command: ");
        DEBUG_SERIAL.println(error);
        xSemaphoreGive(i2cMutex);
        return false;
    }
    
    delay(200); // Give Teensy time to write to SD card (file operations can be slow)
    
    // Wait for ACK
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 1);
    if (bytesReceived == 1) {
        uint8_t ack = Wire.read();
        if (ack == CMD_ACK) {
            DEBUG_SERIAL.println("[I2C] PID saved to SD card");
            xSemaphoreGive(i2cMutex);
            return true;
        }
    }
    
    DEBUG_SERIAL.println("[I2C] Save failed - no ACK");
    xSemaphoreGive(i2cMutex);
    return false;
}

bool requestArmedStatus(bool& isArmed) {
    // Send GET_STATUS command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_STATUS);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error requesting status: ");
        DEBUG_SERIAL.println(error);
        return false;
    }
    
    delay(5); // Give Teensy time to prepare response
    
    // Request 1 byte (armed status: 0=disarmed, 1=armed)
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 1);
    
    if (bytesReceived != 1) {
        DEBUG_SERIAL.println("[I2C] No status data received");
        return false;
    }
    
    isArmed = (Wire.read() == 1);
    return true;
}

// Cache last valid health data
static SystemHealth lastValidHealth = {false, false, false, 0};
static bool hasValidHealth = false;

I2CResult requestSystemHealth(SystemHealth& health) {
    // Acquire mutex with timeout (thread-safe for AsyncWebServer)
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        DEBUG_SERIAL.println("[I2C] Mutex timeout, health request skipped");
        if (hasValidHealth) {
            health = lastValidHealth;
            return I2C_CACHED;
        }
        return I2C_FAIL;
    }
    
    // Send GET_HEALTH command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_HEALTH);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.print("[I2C] Error requesting health: ");
        DEBUG_SERIAL.println(error);
        if (hasValidHealth) {
            health = lastValidHealth;
            return I2C_CACHED;
        }
        return I2C_FAIL;
    }
    
    delay(5); // Give Teensy time to prepare response
    
    // Request 4 bytes (SystemHealth structure)
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 4);
    
    if (bytesReceived != 4) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.println("[I2C] Incomplete health data");
        if (hasValidHealth) {
            health = lastValidHealth;
            return I2C_CACHED;
        }
        return I2C_FAIL;
    }
    
    health.ahrs_ok = Wire.read();
    health.rc_ok = Wire.read();
    health.armed = Wire.read();
    health.reserved = Wire.read();
    
    // Cache valid data
    lastValidHealth = health;
    hasValidHealth = true;
    
    xSemaphoreGive(i2cMutex);
    return I2C_OK;  // Real data received
}

// Cache last valid sensor data
static SensorData lastValidSensors = {};
static bool hasValidSensors = false;

I2CResult requestSensorData(SensorData& sensors) {
    // Acquire mutex with timeout (thread-safe for AsyncWebServer)
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        DEBUG_SERIAL.println("[I2C] Mutex timeout, sensor request skipped");
        if (hasValidSensors) {
            sensors = lastValidSensors;
            return I2C_CACHED;
        }
        // CRITICAL: Zero struct if no cache available
        memset(&sensors, 0, sizeof(sensors));
        return I2C_FAIL;
    }
    
    // Send GET_SENSORS command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_SENSORS);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.print("[I2C] Error requesting sensors: ");
        DEBUG_SERIAL.println(error);
        if (hasValidSensors) {
            sensors = lastValidSensors;
            return I2C_CACHED;
        }
        // CRITICAL: Zero struct if no cache available
        memset(&sensors, 0, sizeof(sensors));
        return I2C_FAIL;
    }
    
    delay(10); // Give Teensy time to prepare response
    
    // Request 36 bytes (SensorData structure with AGL altitude)
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 36);
    
    if (bytesReceived != 36) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.print("[I2C] Incomplete sensor data: ");
        DEBUG_SERIAL.print(bytesReceived);
        DEBUG_SERIAL.println(" bytes");
        if (hasValidSensors) {
            sensors = lastValidSensors;
            return I2C_CACHED;
        }
        // CRITICAL: Zero struct if no cache available
        memset(&sensors, 0, sizeof(sensors));
        return I2C_FAIL;
    }
    
    // Read sensor data
    uint8_t* ptr = (uint8_t*)&sensors;
    for (int i = 0; i < 36; i++) {
        ptr[i] = Wire.read();
    }
    
    // Cache valid data
    lastValidSensors = sensors;
    hasValidSensors = true;
    
    xSemaphoreGive(i2cMutex);
    
    // Log with actual values for debugging
    static unsigned long lastLog = 0;
    if (millis() - lastLog >= 5000) {
        lastLog = millis();
        DEBUG_SERIAL.printf("[I2C] Sensors: GPS=%d Lat=%.6f Lon=%.6f Alt=%.1fm Sats=%d Baro=%.1fm Temp=%.1fC\n",
                           sensors.gps_valid, sensors.latitude, sensors.longitude, 
                           sensors.gps_altitude, sensors.satellites, sensors.baro_altitude, 
                           sensors.temperature);
    }
    
    return I2C_OK;  // Real data received
}

// ============================================================================
// REQUEST TELEMETRY STATUS - ATOMIC SINGLE-SOURCE TRUTH
// ============================================================================
// Cache last valid telemetry data
static TelemetryStatus lastValidTelemetry = {false, false, false, false};
static bool hasValidTelemetry = false;

I2CResult requestTelemetryStatus(TelemetryStatus& status) {
    // Acquire mutex with timeout (thread-safe for AsyncWebServer)
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        DEBUG_SERIAL.println("[I2C] Mutex timeout, telemetry request skipped");
        if (hasValidTelemetry) {
            status = lastValidTelemetry;
            return I2C_CACHED;
        }
        // FAIL-SAFE: If no cached data, assume DISARMED
        status.armed = false;
        status.ahrs_ok = false;
        status.rc_ok = false;
        status.gps_valid = false;
        return I2C_FAIL;
    }
    
    // Send GET_TELEMETRY command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_TELEMETRY);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.print("[I2C] Error requesting telemetry: ");
        DEBUG_SERIAL.println(error);
        if (hasValidTelemetry) {
            status = lastValidTelemetry;
            return I2C_CACHED;
        }
        // FAIL-SAFE: If no cached data, assume DISARMED
        status.armed = false;
        status.ahrs_ok = false;
        status.rc_ok = false;
        status.gps_valid = false;
        return I2C_FAIL;
    }
    
    delay(5); // Give Teensy time to prepare response
    
    // Request 4 bytes (TelemetryStatus structure)
    uint8_t bytesReceived = Wire.requestFrom((int)TEENSY_I2C_ADDR, 4);
    
    if (bytesReceived != 4) {
        xSemaphoreGive(i2cMutex);
        DEBUG_SERIAL.println("[I2C] Incomplete telemetry data");
        if (hasValidTelemetry) {
            status = lastValidTelemetry;
            return I2C_CACHED;
        }
        // FAIL-SAFE: If no cached data, assume DISARMED
        status.armed = false;
        status.ahrs_ok = false;
        status.rc_ok = false;
        status.gps_valid = false;
        return I2C_FAIL;
    }
    
    status.armed = Wire.read();
    status.ahrs_ok = Wire.read();
    status.rc_ok = Wire.read();
    status.gps_valid = Wire.read();
    
    // Cache valid data
    lastValidTelemetry = status;
    hasValidTelemetry = true;
    
    xSemaphoreGive(i2cMutex);
    
    // Log occasionally
    static unsigned long lastLog = 0;
    if (millis() - lastLog >= 5000) {
        lastLog = millis();
        DEBUG_SERIAL.printf("[I2C] Telemetry: Armed=%d AHRS=%d RC=%d GPS=%d\n",
                           status.armed, status.ahrs_ok, status.rc_ok, status.gps_valid);
    }
    
    return I2C_OK;  // Real data received
}
