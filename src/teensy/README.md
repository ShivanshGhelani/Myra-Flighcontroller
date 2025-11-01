# Teensy 4.1 - GPS Data Reader

GPS data acquisition system for GPS-denied drone flight controller.

## Hardware Configuration

### Teensy 4.1
- **MCU**: NXP i.MX RT1062 (ARM Cortex-M7 @ 600MHz)
- **RAM**: 1MB (+ 8MB PSRAM optional)
- **Flash**: 8MB
- **Voltage**: 3.3V I/O

### GPS Module Connection
```
GPS Module    →    Teensy 4.1
─────────────────────────────
VCC (3.3V-5V) →    3.3V or VIN
GND           →    GND
TX            →    Pin 0 (RX1)
RX            →    Pin 1 (TX1)
```

**Serial Port**: Hardware Serial1 (UART1)
- **RX1**: Pin 0 (Teensy receives GPS data)
- **TX1**: Pin 1 (Teensy transmits to GPS - optional)
- **Baud Rate**: 9600 (default for most GPS modules)

---

## File Structure

```
src/teensy/
├── main.cpp          # GPS reader implementation
└── README.md         # This file

include/
├── GPSData.h         # Shared GPS data structure
└── AHRSData.h        # Shared AHRS data structure (for future integration)
```

---

## Features

### Current Implementation
✅ **GPS Data Reading**
- Reads NMEA sentences from GPS module via Serial1
- Parses GPS data using TinyGPS++ library
- 10Hz update rate

✅ **Data Parsing**
- Position (latitude, longitude, altitude)
- Velocity (speed, course)
- Time and date (UTC)
- Quality indicators (satellites, HDOP)

✅ **Status Monitoring**
- Real-time GPS fix status
- Satellite count
- Data validity checks
- Sentence statistics

### Future Integration
🔄 **AHRS Integration** (next step)
- I2C communication with Arduino Nano 33 BLE
- Receive roll/pitch/yaw from AHRS sensor
- Sensor fusion with GPS data

🔄 **Flight Controller** (planned)
- Combine GPS + AHRS for full navigation
- Altitude hold
- Position hold
- Return to home

---

## Build & Upload

### Using PlatformIO

```bash
# Build for Teensy 4.1
pio run -e teensy41

# Upload to Teensy 4.1
pio run -e teensy41 -t upload

# Monitor Serial output
pio device monitor -e teensy41
```

### Using Arduino IDE

1. Install Teensyduino: https://www.pjrc.com/teensy/td_download.html
2. Install TinyGPSPlus library
3. Select **Tools → Board → Teensy 4.1**
4. Select **Tools → USB Type → Serial**
5. Upload

---

## GPS Module Setup

### Recommended GPS Modules

1. **u-blox NEO-6M** (Budget)
   - Update rate: 1Hz default (configurable to 10Hz)
   - Accuracy: ~2.5m
   - Cost: ~$10

2. **u-blox NEO-M8N** (Better)
   - Update rate: 10Hz default
   - Accuracy: ~2m
   - Cost: ~$15-20

3. **u-blox NEO-M9N** (Best)
   - Update rate: 25Hz
   - Accuracy: ~1.5m
   - Multi-constellation (GPS, GLONASS, Galileo, BeiDou)
   - Cost: ~$30-40

### Wiring Example (NEO-6M/M8N/M9N)

```
┌─────────────┐         ┌──────────────┐
│  GPS Module │         │  Teensy 4.1  │
├─────────────┤         ├──────────────┤
│ VCC (3.3-5V)│────────▶│ 3.3V or VIN  │
│ GND         │────────▶│ GND          │
│ TX          │────────▶│ Pin 0 (RX1)  │
│ RX          │◀────────│ Pin 1 (TX1)  │
└─────────────┘         └──────────────┘
```

**Note**: Most GPS modules can accept 3.3V or 5V power, but logic levels are 3.3V (safe for Teensy).

---

## Serial Output Format

```
╔════════════════════════════════════════════════════════════════╗
║              GPS STATUS - Teensy 4.1 Flight Controller         ║
╚════════════════════════════════════════════════════════════════╝
GPS Fix: ✓ VALID | Satellites: 8 | HDOP: 1.20
Position: 37.774929°, -122.419418° | Alt: 15.3m
Speed: 0.12 m/s | Course: 245.7°
Time: 2025-11-01 14:35:22 UTC
Data Age: 120 ms
Sentences: 456 valid | 2 invalid | 454 passed checksum
─────────────────────────────────────────────────────────────────
```

---

## Troubleshooting

### No GPS Data Received

1. **Check Wiring**
   - Verify TX (GPS) → RX1 (Teensy Pin 0)
   - Verify GND connection
   - Check power (3.3V or 5V)

2. **Check Baud Rate**
   - Most GPS modules use 9600 baud
   - Some use 115200 (check datasheet)

3. **Check GPS Module**
   - LED should blink when searching for satellites
   - Solid LED = GPS fix acquired

### GPS Fix Not Acquired

1. **Go Outside**
   - GPS doesn't work indoors
   - Clear view of sky needed

2. **Wait Longer**
   - Cold start: 30-60 seconds
   - Warm start: 10-20 seconds
   - Hot start: 1-5 seconds

3. **Check Antenna**
   - Active antenna needs power
   - Passive antenna needs clear view

---

## Data Structure

GPS data is stored in `GPSData` struct (defined in `include/GPSData.h`):

```cpp
struct GPSData {
    // Position
    double latitude;        // Decimal degrees
    double longitude;       // Decimal degrees
    float altitude;         // Meters above MSL
    
    // Velocity
    float speed;            // m/s
    float course;           // degrees
    
    // Quality
    uint8_t satellites;     // Number of satellites
    float hdop;             // Horizontal dilution
    
    // Time/Date (UTC)
    uint8_t hour, minute, second;
    uint8_t day, month;
    uint16_t year;
    
    // Status
    bool valid;             // GPS fix valid
    uint32_t age;           // Data age (ms)
};
```

---

## Configuration

Edit `src/teensy/main.cpp`:

```cpp
// GPS Serial Port
#define GPS_SERIAL Serial1
#define GPS_BAUD 9600              // Change if your GPS uses different baud

// Update intervals
#define GPS_READ_INTERVAL_MS 100    // 10Hz
#define STATUS_PRINT_INTERVAL_MS 1000 // Print every 1 second
```

---

## Performance

| Metric | Value |
|--------|-------|
| **Update Rate** | 10 Hz (100ms) |
| **Serial Baud** | 9600 bps |
| **CPU Usage** | <1% @ 600MHz |
| **RAM Usage** | ~2KB |

---

## Next Steps

1. ✅ **GPS Data Reading** (Current)
2. 🔄 **I2C Communication** (Next)
   - Receive AHRS data from Arduino Nano 33 BLE
   - I2C Master mode on Teensy
3. 🔄 **Sensor Fusion**
   - Combine GPS + AHRS
   - Kalman filter for position estimation
4. 🔄 **Flight Controller**
   - PID control loops
   - Altitude/position hold
   - Autonomous navigation

---

## References

- [TinyGPS++ Library](http://arduiniana.org/libraries/tinygpsplus/)
- [Teensy 4.1 Pinout](https://www.pjrc.com/teensy/pinout.html)
- [NMEA Protocol](https://www.gpsinformation.org/dale/nmea.htm)

---

**Version**: 1.0  
**Date**: 2025-11-01
