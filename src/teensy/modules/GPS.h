/**
 * GPS Module - M9N GNSS Receiver
 * Handles GPS data parsing and provides position/velocity information
 */

#ifndef GPS_H
#define GPS_H

#include "Config.h"
#include <TinyGPSPlus.h>

// GPS data structure
struct GPSData {
    bool valid;           // GPS fix valid
    double latitude;      // Latitude in degrees
    double longitude;     // Longitude in degrees
    float altitude;       // Altitude in meters (MSL)
    float speed;          // Ground speed in m/s
    float course;         // Course over ground in degrees
    uint8_t satellites;   // Number of satellites in use
    float hdop;           // Horizontal dilution of precision
    uint32_t timestamp;   // Last update timestamp (millis)
};

// Function declarations
void setupGPS();
void updateGPS();
GPSData getGPSData();
bool isGPSReady();

#endif // GPS_H
