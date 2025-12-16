/**
 * GPS Module - Implementation
 */

#include "GPS.h"

// TinyGPS++ object
TinyGPSPlus gps;

// Current GPS data
GPSData currentGPS = {
    .valid = false,
    .latitude = 0.0,
    .longitude = 0.0,
    .altitude = 0.0,
    .speed = 0.0,
    .course = 0.0,
    .satellites = 0,
    .hdop = 99.9,
    .timestamp = 0
};

void setupGPS() {
    // DEBUG_SERIAL.println("[GPS] Initializing M9N GNSS receiver...");
    
    // Initialize Serial1 for GPS communication
    GPS_SERIAL.begin(GPS_BAUD);
    
    // Wait for GPS to stabilize
    delay(1000);
    
    DEBUG_SERIAL.print("  Port: Serial1 (RX=");
    DEBUG_SERIAL.print(GPS_RX_PIN);
    DEBUG_SERIAL.print(", TX=");
    DEBUG_SERIAL.print(GPS_TX_PIN);
    DEBUG_SERIAL.println(")");
    DEBUG_SERIAL.print("  Baud: ");
    DEBUG_SERIAL.println(GPS_BAUD);
    DEBUG_SERIAL.println("  Status: Waiting for fix...");
}

void updateGPS() {
    // Read available GPS data from Serial1 (UART)
    // This is the recommended method - reliable and efficient
    while (GPS_SERIAL.available() > 0) {
        char c = GPS_SERIAL.read();
        gps.encode(c);
    }
    
    // Update GPS data if we have a valid fix
    if (gps.location.isValid()) {
        currentGPS.valid = true;
        currentGPS.latitude = gps.location.lat();
        currentGPS.longitude = gps.location.lng();
        currentGPS.altitude = gps.altitude.meters();
        currentGPS.speed = gps.speed.mps();  // meters per second
        currentGPS.course = gps.course.deg();
        currentGPS.satellites = gps.satellites.value();
        currentGPS.hdop = gps.hdop.hdop();
        currentGPS.timestamp = millis();
    } else {
        currentGPS.valid = false;
    }
}

GPSData getGPSData() {
    return currentGPS;
}

bool isGPSReady() {
    return currentGPS.valid && (currentGPS.satellites >= 4);
}
