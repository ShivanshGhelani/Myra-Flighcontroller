#ifndef GPS_DATA_H
#define GPS_DATA_H

#include <Arduino.h>

/**
 * @brief GPS Data Structure
 * Shared between Teensy and Nano for GPS information
 */
struct GPSData {
    // Position
    double latitude;        // Decimal degrees
    double longitude;       // Decimal degrees
    float altitude;         // Meters above MSL
    
    // Velocity
    float speed;            // Ground speed in m/s
    float course;           // Course over ground in degrees
    
    // Quality indicators
    uint8_t satellites;     // Number of satellites in use
    float hdop;             // Horizontal Dilution of Precision
    
    // Time (UTC)
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint16_t millisecond;
    
    // Date (UTC)
    uint8_t day;
    uint8_t month;
    uint16_t year;
    
    // Status
    bool valid;             // GPS fix valid
    uint32_t age;           // Age of last update (ms)
    
    // Constructor
    GPSData() : 
        latitude(0.0), longitude(0.0), altitude(0.0f),
        speed(0.0f), course(0.0f),
        satellites(0), hdop(99.99f),
        hour(0), minute(0), second(0), millisecond(0),
        day(0), month(0), year(0),
        valid(false), age(0) {}
};

/**
 * @brief GPS Configuration
 * Default settings for GPS module
 */
namespace GPSConfig {
    constexpr uint32_t BAUD_RATE = 9600;     // Standard GPS baud rate
    constexpr uint32_t UPDATE_RATE_MS = 100; // 10Hz GPS update
    constexpr uint32_t TIMEOUT_MS = 1500;    // GPS data timeout
}

#endif // GPS_DATA_H
