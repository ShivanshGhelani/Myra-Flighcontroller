# PID Tuning System - Quick Start Guide

## System Architecture

```
┌─────────────────┐         ┌──────────────────┐         ┌──────────────────┐
│   ESP32-S3      │  I2C2   │   Teensy 4.1     │  I2C    │   Nano 33 BLE    │
│  Web Server     │◄───────►│  Flight Control  │◄───────►│   AHRS Sensor    │
│  192.168.4.1    │         │  + SD Card       │         │   100Hz Output   │
└─────────────────┘         └──────────────────┘         └──────────────────┘
      WiFi AP                    │                              
         │                       │ RC Input (10ch)
    [Your Phone/                 │ Motor Output (4x ESC)
     Laptop]                     │ PID Control @ 100Hz
```

## Hardware Connections

### ESP32-S3 ↔ Teensy 4.1 (I2C2)
- **ESP32 GPIO 8 (SDA)** → **Teensy GPIO 17 (SDA2)**
- **ESP32 GPIO 9 (SCL)** → **Teensy GPIO 16 (SCL1)**
- **4.7kΩ pullup resistors** to 3.3V on both SDA and SCL
- **Common GND**

### Teensy 4.1 SD Card
- Use **built-in SD card slot**
- Stores PID configuration persistently
- Auto-loads on boot

## How to Use

### 1. Upload Firmware

**Teensy 4.1:**
```bash
pio run -e teensy41 -t upload
```

**ESP32-S3:**
```bash
pio run -e esp32s3 -t upload
```

### 2. Connect to Web Interface

1. **Power on** both Teensy and ESP32
2. **Wait 5 seconds** for boot
3. **Connect to WiFi:**
   - SSID: `FlightController`
   - Password: `12345678`
4. **Open browser** and navigate to: `http://192.168.4.1`

### 3. Tune PID Parameters

The web interface shows:

**Pitch & Roll PID** (one line with 3 boxes):
- **Kp** (Proportional gain) - Default: 1.50
- **Ki** (Integral gain) - Default: 0.05
- **Kd** (Derivative gain) - Default: 0.80

**Yaw PID** (one line with 3 boxes):
- **Kp** (Proportional gain) - Default: 2.00
- **Ki** (Integral gain) - Default: 0.10
- **Kd** (Derivative gain) - Default: 0.50

**Control Loop Timing** (one box):
- **dt** (seconds) - Default: 0.01 (100Hz)

### 4. Button Functions

- **Apply** - Sends values to Teensy, updates PID controllers immediately
- **Save to SD** - Saves current values to SD card (persistent across reboots)
- **Reload** - Refreshes values from Teensy (shows currently active values)

## Features

✅ **Real-time PID tuning** - No need to recompile/upload code
✅ **Persistent storage** - SD card saves configuration
✅ **Auto-load on boot** - Teensy loads saved values at startup
✅ **WiFi interface** - Easy access from phone/laptop
✅ **Clean UI** - Simple, clear value boxes
✅ **Modular code** - ESP32 and Teensy both use DRY architecture

## File Structure

```
src/
├── esp32/                    # ESP32-S3 Web Server
│   ├── main.cpp
│   └── modules/
│       ├── Config.h          # ESP32 configuration
│       ├── I2CComm.h/cpp     # I2C master communication
│       └── WebServer.h/cpp   # Web interface
│
└── teensy/                   # Teensy 4.1 Flight Controller
    ├── main.cpp
    └── modules/
        ├── Config.h          # Teensy configuration
        ├── I2CComm.h/cpp     # AHRS from Nano (I2C)
        ├── I2C2Slave.h/cpp   # PID tuning from ESP32 (I2C2)
        ├── SDStorage.h/cpp   # SD card read/write
        ├── RCInput.h/cpp     # 10-channel RC input
        ├── PIDController.h/cpp    # Stabilization
        ├── MotorControl.h/cpp     # ESC control
        └── FlightController.h/cpp # Main control loop
```

## Troubleshooting

**Web interface not accessible:**
- Check ESP32 serial output for IP address
- Verify WiFi connection (SSID: FlightController)
- Confirm ESP32 is powered and running

**PID values not updating:**
- Check I2C2 connections (GPIO 8/9 ESP32 ↔ GPIO 17/16 Teensy)
- Verify pullup resistors (4.7kΩ to 3.3V)
- Check Teensy serial output for I2C2 messages

**SD card not working:**
- Insert SD card into Teensy 4.1 built-in slot
- Format as FAT32 if needed
- Check Teensy serial output for SD card status

**Values not persisting after reboot:**
- Click "Save to SD" button after changing values
- Verify SD card is working (check serial output)
- Ensure `pid_config.bin` file exists on SD card

## Default PID Values

These are loaded if no SD card configuration exists:

| Parameter | Roll/Pitch | Yaw |
|-----------|------------|-----|
| Kp        | 1.50       | 2.00 |
| Ki        | 0.05       | 0.10 |
| Kd        | 0.80       | 0.50 |
| dt        | 0.01 (100Hz) |     |

## Safety Notes

⚠️ **Always test with propellers OFF first!**
⚠️ **Start with conservative (low) PID gains**
⚠️ **Increase gains gradually during flight testing**
⚠️ **Save working configurations to SD card**
⚠️ **Keep a backup of good PID values**

## Next Steps

1. ✅ Upload firmware to both boards
2. ✅ Connect hardware (I2C2, pullups, SD card)
3. ✅ Power on and connect to WiFi
4. ✅ Test web interface (change values, click Apply)
5. ✅ Click "Save to SD" to make permanent
6. ✅ Reboot and verify values load from SD
7. 🚁 Begin flight testing with low gains!

---

**System Status Indicators (Teensy Serial):**
- `[SD] Status: OK` - SD card working
- `[I2C2] Status: OK` - ESP32 connection ready
- `[I2C2] PID configuration updated from ESP32` - Values received
- `[SD] PID saved to SD card` - Configuration saved

Enjoy safe tuning! 🛠️🚁
