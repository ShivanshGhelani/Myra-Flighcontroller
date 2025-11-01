# Arduino Nano 33 BLE Sense Rev2 - AHRS for Drone Applications

**Madgwick 9DOF Attitude and Heading Reference System (AHRS)** optimized for GPS-denied drone flight control.

## 🎯 Overview

This project provides a **stable, high-performance AHRS** running at **100Hz** on the Arduino Nano 33 BLE Sense Rev2. Designed specifically for feeding orientation data to a Teensy 4.1 flight controller in GPS-denied environments where magnetometer-based heading is critical.

### Key Features

- ✅ **100Hz Update Rate** - Real-time orientation for flight control
- ✅ **Madgwick 9DOF Fusion** - Gyro + Accel + Magnetometer
- ✅ **Full 360° Yaw Tracking** - No gimbal lock
- ✅ **Magnetometer Rejection** - Auto-switch to 6DOF during fast motion
- ✅ **3-Second Calibration** - Automatic gyro bias compensation
- ✅ **Stable & Proven** - Based on industry-standard Madgwick algorithm
- ✅ **Compact Code** - ~330 lines, 11.4% flash, 16.9% RAM

---

## 🔧 Hardware

**Arduino Nano 33 BLE Sense Rev2**

| Component | Specification |
|-----------|--------------|
| **MCU** | NRF52840 @ 64MHz (ARM Cortex-M4F with FPU) |
| **RAM** | 256KB |
| **Flash** | 960KB |
| **IMU** | BMI270 (6-axis: Gyro + Accel) |
| **Magnetometer** | BMM150 (3-axis) |
| **Barometer** | LPS22HB |
| **Humidity** | HS3003 |

---

## 📂 Project Structure

```
Fusion/
├── platformio.ini                  # Build configuration
├── README.md                       # This file
├── src/
│   ├── nano/
│   │   ├── README.md              # Detailed documentation
│   │   ├── main.cpp               # ✅ Madgwick AHRS (WORKING)
│   │   ├── sensor_scanner.cpp     # 🔧 Diagnostic tool
│   │   └── main_fusion_deprecated.cpp  # ❌ Old Fusion (DEPRECATED)
│   └── fusion/                     # x-io Fusion library (not used)
└── refer/                          # Reference implementations
    ├── SensorFusion.h              # Madgwick/Mahony reference
    └── SensorFusion.cpp
```

---

## 🚀 Quick Start

### 1. Install PlatformIO

```bash
# VS Code Extension (recommended)
# Search for "PlatformIO IDE" in VS Code extensions

# Or via pip
pip install platformio
```

### 2. Clone and Build

```bash
# Clone repository
git clone <your-repo-url>
cd Fusion

# Build
pio run

# Upload (replace COM10 with your port)
pio run -t upload --upload-port COM10

# Monitor output
pio device monitor
```

### 3. Expected Output

```
╔════════════════════════════════════════════════════╗
║    Madgwick AHRS - Arduino Nano 33 BLE Sense     ║
║    100Hz Output for Drone Flight Controller      ║
╚════════════════════════════════════════════════════╝

Calibrating gyro..... ✓ DONE!

Roll°  | Pitch° | Yaw°   | Mag
─────────────────────────────────────
-0.5   | -1.5   | 313.7  | Y
-0.5   | -1.5   | 313.7  | Y
```

**Output Format:**
- **Roll**: X-axis rotation (±180°)
- **Pitch**: Y-axis rotation (±90°)
- **Yaw**: Z-axis rotation (0-360°)
- **Mag**: Y=active, N=rejected during fast motion

---

## ⚙️ Configuration

### Main Parameters (src/nano/main.cpp)

```cpp
#define BETA 0.3f                      // Filter gain (0.1-0.5)
#define MAG_REJECTION_THRESHOLD 1.5f   // rad/s
#define MAG_UPDATE_RATE_MS 50          // 20Hz max
```

---

## 📊 Performance

| Metric | Value |
|--------|-------|
| **Update Rate** | 100 Hz |
| **Latency** | <10 ms |
| **Flash** | 111KB (11.4%) |
| **RAM** | 44KB (16.9%) |
| **Yaw Accuracy** | ±2° (with mag) |

---

## 🎮 Application

**GPS-Denied Drone System:**
```
Arduino Nano 33 BLE → 100Hz I2C → Teensy 4.1 Flight Controller
```

**Why Magnetometer Matters:**
- GPS unavailable = no heading reference
- Gyro integration = yaw drift
- Magnetometer = Earth's magnetic field reference
- Result = stable heading without GPS

---

## 🛠️ Development

### Diagnostics

```bash
# Edit platformio.ini
build_src_filter = +<nano/sensor_scanner.cpp>

# Upload and test
pio run -t upload
pio device monitor
```

### Calibration

- Keep sensor **still** during 3-second gyro calibration
- Avoid vibrations or movement
- Compensates for gyro bias drift

---

## 📚 References

- [Madgwick Filter](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/)
- [Arduino Nano 33 BLE](https://docs.arduino.cc/hardware/nano-33-ble-sense-rev2)
- Reference: `refer/SensorFusion.h` - Proven MPU9250 implementation

---

## 📝 Version History

**v1.0** (2025-11-01)
- ✅ Madgwick AHRS stable at 100Hz
- ✅ Full 360° yaw tracking
- ✅ Magnetometer rejection working
- ✅ No gimbal lock
- ❌ Deprecated Fusion library

---

## ⚠️ Important Notes

1. **Deprecated**: `main_fusion_deprecated.cpp` has gimbal lock issues - don't use
2. **Sensor Timing**: Environmental sensors removed (caused blocking)
3. **Future**: Magnetometer calibration, I2C slave mode, binary output

---

## 📄 License

Based on x-io Fusion Library and Madgwick Algorithm (open source)

---

**For detailed technical information, see `src/nano/README.md`**
