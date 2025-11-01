# Arduino Nano 33 BLE Sense Rev2 - AHRS Implementation

## 📂 Files

### ✅ **main.cpp** (ACTIVE - WORKING)
**Madgwick AHRS Implementation**
- **Status**: ✅ Working perfectly, production-ready
- **Algorithm**: Madgwick 9DOF sensor fusion
- **Output Rate**: 100Hz (suitable for drone flight controllers)
- **Features**:
  - Stable orientation tracking (Roll, Pitch, Yaw)
  - Full 360° yaw rotation tracking
  - Magnetometer rejection during fast motion (prevents disturbances)
  - 3-second gyro calibration at startup
  - Simple single-parameter tuning (beta=0.3)
  - No gimbal lock issues
  - Compact code (~330 lines)

**Performance**:
- Flash: 111,764 bytes (11.4%)
- RAM: 44,248 bytes (16.9%)
- Update Rate: 100Hz
- Latency: <10ms

**Configuration**:
```cpp
#define BETA 0.3f  // Filter gain (0.1-0.5)
#define MAG_REJECTION_THRESHOLD 1.5f  // rad/s
#define MAG_UPDATE_RATE_MS 50  // 20Hz max
```

---

### 🔧 **sensor_scanner.cpp** (DIAGNOSTIC TOOL)
**Sensor Diagnostics & Testing**
- **Purpose**: Test and verify all onboard sensors
- **Features**:
  - Tests BMI270 (6-axis IMU)
  - Tests BMM150 (magnetometer)
  - Tests LPS22HB (barometer)
  - Tests HS3003 (temp/humidity)
  - Real-time sensor data display
  - I2C communication verification

**Usage**: Uncomment in `platformio.ini`:
```ini
build_src_filter = +<nano/sensor_scanner.cpp>
```

---

### ❌ **main_fusion_deprecated.cpp** (DEPRECATED)
**Old x-io Fusion AHRS Implementation**
- **Status**: ❌ DEPRECATED - Do not use
- **Issues Found**:
  - Gimbal lock at large tilt angles (90°)
  - Angles jumping erratically (-90° → +25° → +87°)
  - Yaw drift (360° rotation only showed 30° change)
  - Complex tuning required (gain, rejection, recovery)
  - Unreliable in dynamic conditions
  - Larger code size and complexity

**Why Deprecated**: After extensive testing and tuning, the Fusion library showed fundamental issues with gimbal lock and yaw tracking. Switched to proven Madgwick algorithm which provides stable, reliable orientation estimation.

---

## 🚀 Quick Start

### 1. Build and Upload
```bash
pio run -t upload --upload-port COM10
```

### 2. Monitor Output
```bash
pio device monitor
```

### 3. Expected Output
```
╔════════════════════════════════════════════════════╗
║    Madgwick AHRS - Arduino Nano 33 BLE Sense     ║
║    100Hz Output for Drone Flight Controller      ║
╚════════════════════════════════════════════════════╝

• Barometer... OK
• Humidity... OK
• IMU + Magnetometer... OK

╔════════════════════════════════════════════════════╗
║  CALIBRATION: Keep sensor STILL for 3 seconds!   ║
╚════════════════════════════════════════════════════╝

Calibrating gyro..... ✓ DONE!

Roll°  | Pitch° | Yaw°   | Mag
─────────────────────────────────────
-0.5   | -1.5   | 313.7  | Y
-0.5   | -1.5   | 313.7  | Y
```

---

## 📊 Hardware

**Arduino Nano 33 BLE Sense Rev2**
- MCU: NRF52840 @ 64MHz (ARM Cortex-M4F with FPU)
- RAM: 256KB
- Flash: 960KB
- Sensors:
  - BMI270: 6-axis IMU (Gyro + Accel)
  - BMM150: 3-axis Magnetometer
  - LPS22HB: Barometer
  - HS3003: Temp/Humidity

---

## 🎯 Application

**GPS-Denied Drone Sensor Hub**
- Primary Use: Provides orientation data to Teensy 4.1 flight controller
- Update Rate: 100Hz via I2C
- Coordinate System: NWU (North-West-Up)
- Axes: Roll (X), Pitch (Y), Yaw (Z)
- Magnetometer: Essential for heading reference in GPS-denied areas

---

## 🛠️ Tuning

### Beta Parameter (main.cpp)
- **0.1**: Slow convergence, very stable, less responsive
- **0.3**: Fast convergence, stable, responsive (CURRENT - RECOMMENDED)
- **0.5**: Very fast, may oscillate during rapid motion

### Magnetometer Rejection
- Threshold: 1.5 rad/s gyro magnitude
- During fast motion (>1.5 rad/s): Switches to 6DOF (gyro+accel only)
- During slow motion: Uses 9DOF (gyro+accel+mag) for yaw correction

---

## 📝 Version History

**v1.0** (2025-11-01)
- ✅ Initial Madgwick implementation working
- ✅ 100Hz output stable
- ✅ Full 360° yaw tracking verified
- ✅ Magnetometer rejection during fast motion
- ✅ No gimbal lock issues
- ❌ Deprecated Fusion library (gimbal lock problems)

---

## 🔗 References

- **Madgwick Algorithm**: [An efficient orientation filter for IMUs and MARGs](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/)
- **Reference Implementation**: Based on proven MPU9250 implementation (see `/refer/SensorFusion.h`)
- **Arduino Nano 33 BLE**: [Official Documentation](https://docs.arduino.cc/hardware/nano-33-ble-sense-rev2)
