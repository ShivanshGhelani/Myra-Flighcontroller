# Advanced EKF Sensor Fusion Test

## Purpose
This test demonstrates **all 7 critical sensor fusions** used in professional drone autopilots:

### ✅ Fusion 1: Gyro + Accel → Roll/Pitch
- **Why**: Gyro drifts, accel is noisy but gravity-referenced
- **Output**: Stable roll & pitch attitude
- **Used for**: Angle mode, level flight, stabilization

### ✅ Fusion 2: Gyro + Accel + Mag → Yaw
- **Why**: Gyro yaw drifts catastrophically, mag gives absolute heading
- **Output**: Stable yaw locked to magnetic north
- **Used for**: Heading hold, waypoint navigation, RTH

### ✅ Fusion 3: Accel + Baro → Vertical velocity + altitude
- **Why**: Baro drifts with weather, accel has short-term accuracy
- **Output**: Smooth altitude and vertical speed
- **Used for**: Altitude hold, auto takeoff/landing

### ✅ Fusion 4: IMU + GPS velocity → Horizontal velocity
- **Why**: GPS low-rate (1-10Hz), IMU high-rate but drifts
- **Output**: Fast accurate horizontal velocity
- **Used for**: Position hold in wind, smooth transitions

### ✅ Fusion 5: IMU + GPS position → Drift-free position
- **Why**: IMU double-integration = garbage in seconds, GPS corrects
- **Output**: Reliable position estimate
- **Used for**: Waypoints, precise loiter, mapping

### ✅ Fusion 6: GPS + Baro + IMU → Absolute altitude
- **Why**: GPS alt noisy, baro drifts, IMU short-term
- **Output**: Stable absolute altitude (AMSL or AGL)
- **Used for**: Terrain following, missions

### ✅ Fusion 7: Mag + GPS course → Robust yaw outdoors
- **Why**: Mag corrupted by motors, GPS only valid when moving
- **Output**: Yaw that works in all conditions
- **Used for**: High-speed navigation, long-range missions

## Hardware Requirements
- **Teensy 4.1**
- **ICM-20948**: IMU + Magnetometer (I2C @ 0x69)
- **MS5611**: Barometer (I2C2 @ 0x77)
- **NEO-M9N**: GPS (Serial5 @ 38400 baud)

## Output Format
Real-time display shows:
- Fused attitude (roll, pitch, yaw)
- Fused altitude and vertical speed
- Fused horizontal velocity (North/East)
- Fused position (NED frame)
- GPS status and raw sensor data

## Implementation Notes

### Current Version: Complementary Filter
This test uses **simplified complementary filters** to demonstrate the concepts:
- Attitude: 98% gyro + 2% accel
- Vertical: Baro correction on IMU integration
- Horizontal: GPS correction on IMU prediction
- Yaw: Mag (slow) + GPS course (fast)

### Future: Full EKF
For production integration, implement:
- **Extended Kalman Filter (EKF)** with full state covariance
- **16-state vector**: attitude (4), position (3), velocity (3), biases (6)
- **Automatic gain tuning** based on sensor noise characteristics
- **Outlier rejection** for bad GPS/mag data
- **Covariance propagation** for uncertainty estimation

## Testing Procedure

1. **Upload firmware**:
   ```bash
   pio run -e ekf_test -t upload
   ```

2. **Monitor output**:
   ```bash
   pio device monitor -e ekf_test
   ```

3. **Verify each fusion**:
   - [ ] Attitude stable on table (roll/pitch < ±5°)
   - [ ] Yaw changes when rotating board
   - [ ] Altitude matches barometer calibration
   - [ ] Vertical speed ~0 when stationary
   - [ ] GPS velocity shows 0 when stationary
   - [ ] Position drifts minimally without GPS
   - [ ] Yaw uses GPS course when moving

4. **Outdoor GPS test**:
   - Move drone outdoors for GPS lock
   - Walk with drone, observe velocity fusion
   - Check position estimate tracks GPS
   - Verify yaw switches to GPS course when speed > 1.5m/s

## Integration Plan

Once validated:
1. Create `SensorFusion.h/cpp` module
2. Implement full EKF with covariance
3. Add to FlightController
4. Use fused estimates in PID controllers:
   - Attitude controller: Use fused roll/pitch/yaw
   - Position controller: Use fused position/velocity
   - Altitude controller: Use fused altitude/vertical speed

## References
- PX4 EKF2: https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html
- ArduPilot EKF: https://ardupilot.org/copter/docs/common-apm-navigation-extended-kalman-filter-overview.html
- Complementary Filter: https://www.pieter-jan.com/node/11
