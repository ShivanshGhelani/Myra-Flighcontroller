/**
 * Flight Controller Module - Implementation
 * Main stabilization and control logic
 */

#include "FlightController.h"

// External sensor objects (defined in main.cpp)
extern MS5611 barometer;

// CPU usage tracking
static unsigned long loop_start_time = 0;
static unsigned long loop_max_time = 0;
static unsigned long loop_total_time = 0;
static unsigned int loop_count = 0;

// Filtered gyro rates to match DMP phase delay (critical for stability)
static float gyro_roll_filtered = 0.0f;
static float gyro_pitch_filtered = 0.0f;
static float gyro_yaw_filtered = 0.0f;

// Altitude estimation (complementary filter: accel prediction + baro correction)
static float altitude_zero = 0.0f;          // Baseline altitude captured at ARM
static float altitude_fused = 0.0f;         // Fused altitude estimate (m AGL)
static float vertical_velocity = 0.0f;      // Estimated vertical velocity (m/s)
static float last_baro_altitude = 0.0f;     // Last baro reading for velocity calc
static float baro_bias = 0.0f;              // Slow thermal drift correction
static float accel_z_bias = 0.0f;           // Vertical accel bias (gravity removal error)
static bool altitude_zeroed = false;        // True after ARM zeroing
static bool was_armed = false;              // Track ARM state transition
static bool baro_initialized = false;       // True after first baro update (replaces 0.0f sentinel)
static const float BIAS_LEARN_RATE = 0.0005f; // Baro bias learning (30-60s time constant)
static const float ACCEL_BIAS_LEARN_RATE = 0.001f; // Accel bias learning when DISARMED only
static const float BARO_DT = 0.1f;          // Barometer update period (10Hz = 0.1s)
// Correction gains for altitude error feedback (rate-independent, scaled by BARO_DT)
static const float K_ALT = 0.02f;  // Altitude correction gain (m/s per m error)

void setupFlightController() {
    // DEBUG_SERIAL.println("\n[FLIGHT CONTROLLER] Initializing...");
    
    // Initialize AHRS (ICM-20948 9DOF with I2C bypass mode)
    if (!setupAHRS()) {
        // DEBUG_SERIAL.println("  ERROR: AHRS initialization failed!");
        while(1) delay(10);
    }
    // DEBUG_SERIAL.println("  AHRS: ICM-20948 9DOF OK (Bypass Mode)");
    
    // Initialize Barometer (MS5611 on Wire2)
    if (!barometer.begin()) {
        // DEBUG_SERIAL.println("  ERROR: Barometer initialization failed!");
        while(1) delay(10);
    }
    
    // Calibration for Ahmedabad, India
    barometer.setSeaLevelPressure(1016.0);  // QNH sea level pressure (hPa) - update from weather
    
    // CRITICAL CALIBRATION:
    // Temperature: Sensor reads ~31°C, actual 29°C = -2°C offset (reduced self-heating)
    // Altitude: Will be zeroed at arming (dynamic baseline)
    barometer.setTemperatureOffset(-2.0);   // Compensate for self-heating (-2°C)
    barometer.setAltitudeOffset(0.0);       // No static offset - zeroed dynamically
    
    // DEBUG_SERIAL.println("  Barometer: MS5611 OK (Wire2)");
    // 
    // DEBUG_SERIAL.print("  Control Rate: ");
    // DEBUG_SERIAL.print(CONTROL_LOOP_HZ);
    // DEBUG_SERIAL.println(" Hz");
    // DEBUG_SERIAL.print("  Delta Time: ");
    // DEBUG_SERIAL.print(CONTROL_LOOP_DT * 1000);
    // DEBUG_SERIAL.println(" ms");
    
    // Initialize altitude estimation (sensor fusion)
    // NOTE: Altitude zero is captured at ARM time, not boot time
    // This prevents thermal drift between power-on and flight
    // DEBUG_SERIAL.println("\n[ALTITUDE] Warming up barometer (3s)...");
    delay(3000);  // Let MS5611 stabilize temperature
    
    altitude_zero = 0.0f;
    altitude_fused = 0.0f;
    vertical_velocity = 0.0f;
    last_baro_altitude = 0.0f;
    baro_bias = 0.0f;
    altitude_zeroed = false;  // Will be set true when armed
    
    // DEBUG_SERIAL.println("  Altitude will be ZEROED AT ARM (not at boot)");
    // DEBUG_SERIAL.println("  Complementary filter: accel + baro + bias estimator");
    // DEBUG_SERIAL.println("  Status: READY FOR FLIGHT!");
}

void controlLoop() {
    // Start timing for CPU usage measurement
    loop_start_time = micros();
    
    // Read iBUS packets from receiver
    readIbus();
    
    // Update RC inputs
    updateRCInputs();
    
    // Update AHRS (9DOF sensor fusion @ 100Hz)
    updateAHRS();
    
    // Get current AHRS angles from global variables
    float current_roll = ahrs_roll;
    // NOTE: Pitch axis is inverted relative to the airframe frame (verified by tilt test).
    // Keep roll/yaw unchanged, but flip pitch for control + altitude projection consistency.
    float current_pitch = -ahrs_pitch;
    float current_yaw = ahrs_yaw;
    
    // ===== ALTITUDE ZERO ON ARM =====
    // Capture altitude reference RIGHT when user arms (not at boot)
    // This prevents thermal drift between power-on and flight
    bool currently_armed = isArmed();
    
    // Detect arming transition (DISARMED → ARMED)
    if (currently_armed && !was_armed && !altitude_zeroed) {
        // User just armed! Capture reference altitude NOW
        altitude_zero = barometer.getAltitude();
        altitude_fused = 0.0f;          // Reset to 0 AGL
        vertical_velocity = 0.0f;       // Reset velocity
        last_baro_altitude = 0.0f;      // Will be initialized on first baro update
        baro_bias = 0.0f;               // Reset bias estimator
        baro_initialized = false;       // Force re-initialization on first baro update
        altitude_zeroed = true;
        
        // DEBUG_SERIAL.print("[ALTITUDE] ZEROED AT ARM: ");
        // DEBUG_SERIAL.print(altitude_zero, 1);
        // DEBUG_SERIAL.println("m ASL → 0.0m AGL");
    }
    
    was_armed = currently_armed;  // Track state for next loop
    
    // ===== ALTITUDE ESTIMATION: TEMPORARILY DISABLED FOR STABILIZATION TUNING =====
    // This code adds 2-3ms per loop cycle and is not needed for manual flight
    // Re-enable after stable manual hover is achieved
    #if 0
    if (altitude_zeroed) {
        // CRITICAL: Detect FLYING state (not just ARMED)
        // ARMED at idle throttle = still on ground = DO NOT integrate accel
        // Only integrate accel when actually flying (throttle > threshold)
        bool is_disarmed = !isArmed();
        bool attitude_active = isArmed() && isRCValid();
        bool flying = attitude_active && (rc_throttle_input > 0.1f);  // 10% throttle threshold
        
        if (is_disarmed) {
            // ===== DISARMED: Trust baro 100%, learn accel bias =====
            // Force velocity to zero (no motion on ground)
            vertical_velocity = 0.0f;
            
            // Learn vertical accel bias (gravity removal error)
            // ONLY when disarmed - prevents bias corruption from vibration/thrust
            float pitch_rad = current_pitch * DEG_TO_RAD;
            float roll_rad = current_roll * DEG_TO_RAD;
            
            // Raw world-frame vertical accel (before bias removal)
            float a_z_raw = accel_x * sin(pitch_rad)
                          - accel_y * sin(roll_rad) * cos(pitch_rad)
                          + accel_z * cos(roll_rad) * cos(pitch_rad);
            
            // On ground disarmed, vertical accel SHOULD equal +1.0g (Earth frame)
            // Any deviation is IMU calibration error
            float accel_error = a_z_raw - 1.0f;  // Should be zero
            accel_z_bias += ACCEL_BIAS_LEARN_RATE * accel_error;  // Learn bias slowly
            accel_z_bias = constrain(accel_z_bias, -0.5f, 0.5f);  // Clamp to ±0.5g
            
            // Skip accel integration (prevents drift on bench)
        } else if (!attitude_active) {
            // ===== ARMED BUT RC INVALID (safety gate will stop motors later) =====
            // Avoid estimator/attitude coupling during transient RC dropouts.
            vertical_velocity = 0.0f;
            // Skip accel integration
        } else if (!flying) {
            // ===== ARMED BUT NOT FLYING (idle throttle on ground) =====
            // This is the critical state: armed at idle throttle
            // Motors may be spinning, power rails changed, bias is no longer valid
            // DO NOT integrate accel - creates fake descent
            vertical_velocity = 0.0f;  // Force velocity to zero
            // Skip accel integration
        } else {
            // ===== FLYING (armed + throttle > threshold): Full sensor fusion active =====
            
            // Convert body-frame accel to world-frame vertical
            float pitch_rad = current_pitch * DEG_TO_RAD;
            float roll_rad = current_roll * DEG_TO_RAD;
            
            // Project accel to world Z-axis
            float a_z_raw = accel_x * sin(pitch_rad)
                          - accel_y * sin(roll_rad) * cos(pitch_rad)
                          + accel_z * cos(roll_rad) * cos(pitch_rad);
            
            // Remove gravity (1g) and learned bias, clamp in g units, then convert to m/s²
            float a_z_world = a_z_raw - 1.0f - accel_z_bias;  // Remove gravity + bias
            a_z_world = constrain(a_z_world, -3.0f, 3.0f);    // Clamp to ±3g
            a_z_world *= 9.81f;                                // Convert g → m/s²
            
            // PREDICT: Integrate accel (PRIMARY estimate in flight ONLY)
            vertical_velocity += a_z_world * CONTROL_LOOP_DT;  // v += a*dt
            altitude_fused += vertical_velocity * CONTROL_LOOP_DT;  // h += v*dt
            
            // Velocity damping: kills residual bias energy without affecting real motion
            // 0.999^100 = 0.905 over 1 second → very weak, only removes DC drift
            vertical_velocity *= 0.999f;
            
            // Safety clamp for velocity (catch estimator bugs)
            vertical_velocity = constrain(vertical_velocity, -30.0f, 30.0f);
        }
    }
    
    #endif  // End of disabled altitude estimation code
    
    // Update barometer at 10Hz (MS5611 takes ~10ms) - DISABLED
    #if 0
    static unsigned long last_baro_update = 0;
    if (micros() - last_baro_update >= 100000) {  // 100ms = 10Hz
        last_baro_update = micros();
        
        // CORRECT: Baro drift correction using altitude error feedback
        if (altitude_zeroed) {
            float baro_altitude = barometer.getAltitude() - altitude_zero;  // Relative AGL
            
            // Apply thermal drift bias correction
            float baro_corrected = baro_altitude + baro_bias;
            
            // Initialize last_baro_altitude on first update after ARM (clean sentinel)
            if (!baro_initialized) {
                last_baro_altitude = baro_corrected;  // Prevent velocity spike
                baro_initialized = true;
            }
            
            // Compute altitude error (baro is reference - correct sign for negative feedback)
            float altitude_error = baro_corrected - altitude_fused;
            
            // Learn baro bias VERY slowly (removes thermal creep)
            baro_bias += BIAS_LEARN_RATE * altitude_error;
            
            // State-aware correction
            bool is_disarmed = !isArmed();
            
            if (is_disarmed) {
                // DISARMED: Trust baro 100% (no accel integration anyway)
                altitude_fused = baro_corrected;
                vertical_velocity = 0.0f;  // Velocity is zero on ground
            } else {
                // ARMED: Correct altitude only (avoid position->velocity feedback loop)
                altitude_fused += K_ALT * altitude_error * BARO_DT;      // m/s * 0.1s = m
            }
            
            last_baro_altitude = baro_corrected;
        }
    }
    #endif  // End of disabled barometer update code
    // Fused altitude available: altitude_fused (m), vertical_velocity (m/s)
    
    // Roll/Pitch display removed - use 1Hz PID heartbeat instead
    
    // Safety check: Stop motors if not armed or RC invalid
    bool imu_healthy = (micros() - lastAHRSUpdate) < 50000UL;  // 50ms timeout
    if (!isArmed() || !isRCValid() || !imu_healthy) {
        stopAllMotors();
        pidResetAll();
        
        // Track timing even for early exit
        unsigned long loop_time = micros() - loop_start_time;
        loop_total_time += loop_time;
        loop_count++;
        if (loop_time > loop_max_time) loop_max_time = loop_time;
        
        return;
    }
    
    // ============================================================================
    // CASCADED PID CONTROL - Industry Standard Architecture
    // ============================================================================
    
    // CRITICAL FIX #1: Reduce filter lag for faster response
    // Was alpha=0.3 (40ms lag) - too sluggish for corrections
    // Now alpha=0.5 (15ms lag) - much faster while still filtering noise
    float gyro_roll_rate_ctrl = gyro_roll_rate;
    float gyro_pitch_rate_ctrl = -gyro_pitch_rate;
    float gyro_yaw_rate_ctrl = gyro_yaw_rate;

    gyro_roll_filtered = gyro_roll_filtered * 0.5f + gyro_roll_rate_ctrl * 0.5f;
    gyro_pitch_filtered = gyro_pitch_filtered * 0.5f + gyro_pitch_rate_ctrl * 0.5f;
    gyro_yaw_filtered = gyro_yaw_filtered * 0.5f + gyro_yaw_rate_ctrl * 0.5f;
    
    // Step 1: RC → desired angle
    float desired_roll_angle = rc_roll_input * MAX_ANGLE;   // ±20°
    float desired_pitch_angle = rc_pitch_input * MAX_ANGLE; // ±20°
    
    // Step 2: ANGLE LOOP (outer) → desired rate
    // Simple P control converts angle error to rate setpoint
    float roll_angle_error = desired_roll_angle - current_roll;
    float pitch_angle_error = desired_pitch_angle - current_pitch;
    
    // Angle deadband: DISABLED for takeoff stability
    // 0.5° deadband was preventing corrections during critical liftoff phase
    // Small tilts were ignored → became large tilts → flip
    // Can re-enable with smaller value (0.1°) after stable hover achieved
    // if (fabs(roll_angle_error) < 0.1f) roll_angle_error = 0.0f;
    // if (fabs(pitch_angle_error) < 0.1f) pitch_angle_error = 0.0f;
    
    float desired_roll_rate = angle_loop_kp * roll_angle_error;
    float desired_pitch_rate = angle_loop_kp * pitch_angle_error;
    
    // Constrain desired rates to prevent excessive rotation
    desired_roll_rate = constrain(desired_roll_rate, -MAX_RATE, MAX_RATE);
    desired_pitch_rate = constrain(desired_pitch_rate, -MAX_RATE, MAX_RATE);
    
    // Yaw stays rate-only (direct RC → rate)
    float desired_yaw_rate = rc_yaw_input * 180.0f;  // ±180 deg/s
    
    // CRITICAL FIX #5: Lower flying detection threshold for integral term
    // Reduced to 3% to enable integral very early during takeoff
    // This helps accumulate correction authority before leaving ground
    bool flying = isArmed() && (rc_throttle_input > 0.03f);
    
    // Step 3: RATE LOOP (inner) → motor torque
    // Full PID on rate error (this is what stabilizes the quad)
    // Uses FILTERED gyro rates to match DMP phase (critical!)
    float roll_correction = pidCompute(&pid_roll_rate, desired_roll_rate, gyro_roll_filtered, 
                                       CONTROL_LOOP_DT, flying);
    float pitch_correction = pidCompute(&pid_pitch_rate, desired_pitch_rate, gyro_pitch_filtered, 
                                        CONTROL_LOOP_DT, flying);
    float yaw_correction = pidCompute(&pid_yaw_rate, desired_yaw_rate, gyro_yaw_filtered, 
                                      CONTROL_LOOP_DT, flying);
    
    // PROPS-OFF TEST: Disabled - Serial prints cause 100% CPU @ 100Hz
    // Uncomment ONLY for bench testing (1Hz rate), NEVER during flight
    // DEBUG_SERIAL.printf("R: %.2f,%.2f,%.2f | P: %.2f,%.2f,%.2f\n",
    //     desired_roll_rate, gyro_roll_filtered, roll_correction,
    //     desired_pitch_rate, gyro_pitch_filtered, pitch_correction);
    
    // Motor mixer (X-configuration quadcopter)
    // PID outputs already limited by PID_ROLL_MAX/PITCH_MAX/YAW_MAX
    motorMixer(rc_throttle_input, roll_correction, pitch_correction, yaw_correction);

    // Motor debug output (PROPS-OFF tilt test only)
    // Prints at low rate and only near idle throttle to avoid disrupting flight.
    static unsigned long last_motor_debug_ms = 0;
    unsigned long now_ms = millis();
    if ((now_ms - last_motor_debug_ms) >= 100) {  // 10Hz
        last_motor_debug_ms = now_ms;
        if (isArmed() && isRCValid() && (rc_throttle_input < 0.06f)) {
            DEBUG_SERIAL.printf(
                "[MOT] FL:%u FR:%u RR:%u RL:%u | R:%.1f P:%.1f | thr:%.2f\n",
                motor_fl, motor_fr, motor_rr, motor_rl,
                current_roll, current_pitch, rc_throttle_input
            );
        }
    }
    
    // Track loop timing
    unsigned long loop_time = micros() - loop_start_time;
    loop_total_time += loop_time;
    loop_count++;
    if (loop_time > loop_max_time) loop_max_time = loop_time;
}

void checkRCTimeouts() {
    // iBUS handles timeout checking internally via isRCValid()
    // This function is now a no-op, kept for API compatibility
}

void printStatus() {
    return;  // DISABLED - Only PID diagnostics enabled
    
    // Get current AHRS angles from global variables
    float roll = ahrs_roll;
    float pitch = ahrs_pitch;
    float yaw = ahrs_yaw;
    
    // Get barometer data
    float altitude = barometer.getAltitude();
    float pressure = barometer.getPressure();
    float temperature = barometer.getTemperature();
    
    // Status: ARM | MODE | RC | IMU | MAG | BARO | GPS | R/P/Y | ALT | TEMP
    DEBUG_SERIAL.print(isArmed() ? "ARM" : "DIS");
    DEBUG_SERIAL.print(" | ");
    
    int mode = getFlightMode();
    if (mode == FLIGHT_MODE_MANUAL) DEBUG_SERIAL.print("MAN");
    else if (mode == FLIGHT_MODE_ALTITUDE) DEBUG_SERIAL.print("ALT");
    else DEBUG_SERIAL.print("AUT");
    DEBUG_SERIAL.print(" | ");
    
    DEBUG_SERIAL.print("RC:");
    DEBUG_SERIAL.print(isRCValid() ? "OK" : "NO");
    DEBUG_SERIAL.print(" | ");
    
    // IMU status (check if AHRS is updating)
    DEBUG_SERIAL.print("IMU:");
    DEBUG_SERIAL.print(ahrs_updated ? "OK" : "NO");
    DEBUG_SERIAL.print(" | ");
    
    // DMP status (hardware sensor fusion active)
    DEBUG_SERIAL.print("DMP:");
    DEBUG_SERIAL.print(ahrs_updated ? "OK" : "NO");
    DEBUG_SERIAL.print(" | ");
    
    // Barometer status
    DEBUG_SERIAL.print("BARO:");
    DEBUG_SERIAL.print((pressure > 900 && pressure < 1100) ? "OK" : "NO");
    DEBUG_SERIAL.print(" | ");
    
    // GPS status (check if GPS has valid fix)
    DEBUG_SERIAL.print("GPS:");
    DEBUG_SERIAL.print(isGPSReady() ? "OK" : "NO");
    DEBUG_SERIAL.print(" | ");
    
    // Show AHRS angles (Roll/Pitch/Yaw)
    DEBUG_SERIAL.print("R:");
    DEBUG_SERIAL.print(roll, 1);
    DEBUG_SERIAL.print("° P:");
    DEBUG_SERIAL.print(pitch, 1);
    DEBUG_SERIAL.print("° Y:");
    DEBUG_SERIAL.print(yaw, 1);
    DEBUG_SERIAL.print("° | ");
    
    // Show fused altitude (AGL) with complementary filter
    DEBUG_SERIAL.print("Alt:");
    DEBUG_SERIAL.print(altitude_fused, 2);  // Fused altitude (baro+accel)
    DEBUG_SERIAL.print("m V:");
    DEBUG_SERIAL.print(vertical_velocity, 1);
    DEBUG_SERIAL.print("m/s T:");
    DEBUG_SERIAL.print(temperature, 1);
    DEBUG_SERIAL.print("°C | ");
    
    // Show pressure
    DEBUG_SERIAL.print("P:");
    DEBUG_SERIAL.print(pressure, 1);
    DEBUG_SERIAL.print("hPa | ");
    
    // Show motor outputs (CRITICAL for ESC debugging)
    DEBUG_SERIAL.print("M:");
    DEBUG_SERIAL.print(motor_fl);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(motor_fr);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(motor_rr);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(motor_rl);
    
    // Detailed diagnostics every 1 second (100 loops @ 100Hz)
    static uint8_t detail_counter = 0;
    if (++detail_counter >= 10) {
        detail_counter = 0;
        DEBUG_SERIAL.print(" | THR:");
        DEBUG_SERIAL.print(rc_throttle_input, 3);
        DEBUG_SERIAL.print(" RPID:");
        DEBUG_SERIAL.print(pid_roll_rate.lastOutput, 1);
        DEBUG_SERIAL.print(" PPID:");
        DEBUG_SERIAL.print(pid_pitch_rate.lastOutput, 1);
        DEBUG_SERIAL.print(" YPID:");
        DEBUG_SERIAL.print(pid_yaw_rate.lastOutput, 1);
    }
    
    // CPU usage (updated every 100 loops = 1 second @ 100Hz)
    if (loop_count >= 100) {
        unsigned long avg_time = loop_total_time / loop_count;
        float cpu_percent = (avg_time / 10000.0f) * 100.0f; // 10ms target per loop
        
        DEBUG_SERIAL.print(" | CPU:");
        DEBUG_SERIAL.print(cpu_percent, 1);
        DEBUG_SERIAL.print("% Avg:");
        DEBUG_SERIAL.print(avg_time);
        DEBUG_SERIAL.print("µs Max:");
        DEBUG_SERIAL.print(loop_max_time);
        DEBUG_SERIAL.print("µs");
        
        // Reset for next measurement window
        loop_total_time = 0;
        loop_max_time = 0;
        loop_count = 0;
    }
    
    DEBUG_SERIAL.println();
    
    // Track loop timing
    unsigned long loop_time = micros() - loop_start_time;
    loop_total_time += loop_time;
    loop_count++;
    if (loop_time > loop_max_time) loop_max_time = loop_time;
}

float getFusedAltitude() {
    return altitude_fused;
}
