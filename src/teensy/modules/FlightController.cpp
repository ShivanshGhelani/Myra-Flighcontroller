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

// Altitude estimation (complementary filter: accel prediction + baro correction)
static float altitude_zero = 0.0f;          // Baseline altitude captured at ARM
static float altitude_fused = 0.0f;         // Fused altitude estimate (m AGL)
static float vertical_velocity = 0.0f;      // Estimated vertical velocity (m/s)
static float last_baro_altitude = 0.0f;     // Last baro reading for velocity calc
static float baro_bias = 0.0f;              // Slow thermal drift correction
static float accel_z_bias = 0.0f;           // Vertical accel bias (gravity removal error)
static bool altitude_zeroed = false;        // True after ARM zeroing
static bool was_armed = false;              // Track ARM state transition
static const float ACCEL_WEIGHT = 0.98f;    // Trust accel prediction 98% (IN FLIGHT)
static const float BARO_WEIGHT = 0.02f;     // Baro correction 2% (IN FLIGHT)
static const float BIAS_LEARN_RATE = 0.0005f; // Baro bias learning (30-60s time constant)
static const float ACCEL_BIAS_LEARN_RATE = 0.001f; // Accel bias learning when stationary

void setupFlightController() {
    DEBUG_SERIAL.println("\n[FLIGHT CONTROLLER] Initializing...");
    
    // Initialize AHRS (ICM-20948 9DOF with I2C bypass mode)
    if (!setupAHRS()) {
        DEBUG_SERIAL.println("  ERROR: AHRS initialization failed!");
        while(1) delay(10);
    }
    DEBUG_SERIAL.println("  AHRS: ICM-20948 9DOF OK (Bypass Mode)");
    
    // Initialize Barometer (MS5611 on Wire2)
    if (!barometer.begin()) {
        DEBUG_SERIAL.println("  ERROR: Barometer initialization failed!");
        while(1) delay(10);
    }
    
    // Calibration for Ahmedabad, India
    barometer.setSeaLevelPressure(1016.0);  // QNH sea level pressure (hPa) - update from weather
    
    // CRITICAL CALIBRATION:
    // Temperature: Sensor reads ~31°C, actual 29°C = -2°C offset (reduced self-heating)
    // Altitude: Will be zeroed at arming (dynamic baseline)
    barometer.setTemperatureOffset(-2.0);   // Compensate for self-heating (-2°C)
    barometer.setAltitudeOffset(0.0);       // No static offset - zeroed dynamically
    
    DEBUG_SERIAL.println("  Barometer: MS5611 OK (Wire2)");
    
    DEBUG_SERIAL.print("  Control Rate: ");
    DEBUG_SERIAL.print(CONTROL_LOOP_HZ);
    DEBUG_SERIAL.println(" Hz");
    DEBUG_SERIAL.print("  Delta Time: ");
    DEBUG_SERIAL.print(CONTROL_LOOP_DT * 1000);
    DEBUG_SERIAL.println(" ms");
    
    // Initialize altitude estimation (sensor fusion)
    // NOTE: Altitude zero is captured at ARM time, not boot time
    // This prevents thermal drift between power-on and flight
    DEBUG_SERIAL.println("\n[ALTITUDE] Warming up barometer (3s)...");
    delay(3000);  // Let MS5611 stabilize temperature
    
    altitude_zero = 0.0f;
    altitude_fused = 0.0f;
    vertical_velocity = 0.0f;
    last_baro_altitude = 0.0f;
    baro_bias = 0.0f;
    altitude_zeroed = false;  // Will be set true when armed
    
    DEBUG_SERIAL.println("  Altitude will be ZEROED AT ARM (not at boot)");
    DEBUG_SERIAL.println("  Complementary filter: accel + baro + bias estimator");
    DEBUG_SERIAL.println("  Status: READY FOR FLIGHT!");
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
    float current_pitch = ahrs_pitch;
    float current_yaw = ahrs_yaw;
    
    // ===== ALTITUDE ZERO ON ARM =====
    // Capture altitude reference RIGHT when user arms (not at boot)
    // This prevents thermal drift between power-on and flight
    bool currently_armed = isArmed();
    
    // Detect arming transition (DISARMED → ARMED)
    if (currently_armed && !was_armed && !altitude_zeroed) {
        // User just armed! Capture reference altitude NOW
        barometer.update();
        altitude_zero = barometer.getAltitude();
        altitude_fused = 0.0f;          // Reset to 0 AGL
        vertical_velocity = 0.0f;       // Reset velocity
        last_baro_altitude = 0.0f;
        baro_bias = 0.0f;               // Reset bias estimator
        altitude_zeroed = true;
        
        DEBUG_SERIAL.print("[ALTITUDE] ZEROED AT ARM: ");
        DEBUG_SERIAL.print(altitude_zero, 1);
        DEBUG_SERIAL.println("m ASL → 0.0m AGL");
    }
    
    was_armed = currently_armed;  // Track state for next loop
    
    // ===== ALTITUDE ESTIMATION: State-Aware Complementary Filter =====
    // Detect stationary-on-ground state: trust baro 100%, learn accel bias
    if (altitude_zeroed) {
        // State detection: ON GROUND if disarmed OR (armed but low throttle + stable orientation)
        bool is_disarmed = !isArmed();
        bool low_throttle = (motor_fl == MOTOR_MIN && motor_fr == MOTOR_MIN);
        bool stable_orientation = (fabs(current_roll) < 10.0f && fabs(current_pitch) < 10.0f);
        
        bool is_on_ground = is_disarmed || (low_throttle && stable_orientation);
        
        if (is_on_ground) {
            // ===== ON GROUND: Trust baro 100%, learn accel bias =====
            // Force velocity to zero (no motion on ground)
            vertical_velocity = 0.0f;
            
            // Learn vertical accel bias (gravity removal error)
            // This corrects IMU calibration errors that cause integrator drift
            float pitch_rad = current_pitch * DEG_TO_RAD;
            float roll_rad = current_roll * DEG_TO_RAD;
            
            float a_z_world = accel_x * sin(pitch_rad)
                            - accel_y * sin(roll_rad) * cos(pitch_rad)
                            + accel_z * cos(roll_rad) * cos(pitch_rad)
                            - 1.0f;  // Nominal gravity removal
            
            // On ground, a_z_world SHOULD be zero. Any non-zero value is bias.
            accel_z_bias += ACCEL_BIAS_LEARN_RATE * a_z_world;  // Learn bias slowly
            accel_z_bias = constrain(accel_z_bias, -0.5f, 0.5f);  // Clamp to ±0.5g
            
            // Skip accel integration (prevents drift on bench)
        } else {
            // ===== IN FLIGHT: Full sensor fusion active =====
            
            // Convert body-frame accel to world-frame vertical (remove gravity + tilt)
            float pitch_rad = current_pitch * DEG_TO_RAD;
            float roll_rad = current_roll * DEG_TO_RAD;
            
            float a_z_world = accel_x * sin(pitch_rad)
                            - accel_y * sin(roll_rad) * cos(pitch_rad)
                            + accel_z * cos(roll_rad) * cos(pitch_rad)
                            - 1.0f  // Remove gravity (1g)
                            - accel_z_bias;  // Remove learned bias
            
            // Clamp to prevent spikes during IMU glitches (±3g max)
            a_z_world = constrain(a_z_world * 9.81f, -3.0f * 9.81f, 3.0f * 9.81f);
            
            // PREDICT: Integrate accel (this is the PRIMARY estimate in flight)
            vertical_velocity += a_z_world * CONTROL_LOOP_DT;  // v += a*dt
            
            // Clamp unrealistic velocities (prevents runaway integration)
            // Max ±10 m/s @ low throttle (safety check for estimator bugs)
            if (low_throttle) {
                vertical_velocity = constrain(vertical_velocity, -10.0f, 10.0f);
            }
            
            altitude_fused += vertical_velocity * CONTROL_LOOP_DT;  // h += v*dt
        }
    }
    
    // Update barometer at 10Hz (MS5611 takes ~10ms)
    static unsigned long last_baro_update = 0;
    if (micros() - last_baro_update >= 100000) {  // 100ms = 10Hz
        last_baro_update = micros();
        barometer.update();
        
        // CORRECT: Baro drift correction (adaptive trust based on state)
        if (altitude_zeroed) {
            float baro_altitude = barometer.getAltitude() - altitude_zero;  // Relative AGL
            
            // Apply slow bias correction for thermal drift
            float baro_corrected = baro_altitude + baro_bias;
            
            // Learn baro bias VERY slowly (removes thermal creep)
            float altitude_error = altitude_fused - baro_corrected;
            baro_bias += BIAS_LEARN_RATE * altitude_error;
            
            // State-aware correction: stronger when stationary, weaker in flight
            bool is_disarmed = !isArmed();
            bool low_throttle = (motor_fl == MOTOR_MIN && motor_fr == MOTOR_MIN);
            bool stable_orientation = (fabs(current_roll) < 10.0f && fabs(current_pitch) < 10.0f);
            bool is_on_ground = is_disarmed || (low_throttle && stable_orientation);
            
            if (is_on_ground) {
                // ON GROUND: Trust baro 100% (no accel integration anyway)
                altitude_fused = baro_corrected;
                vertical_velocity = 0.0f;  // Velocity is zero on ground
            } else {
                // IN FLIGHT: Blend accel prediction 98%, baro correction 2%
                altitude_fused = ACCEL_WEIGHT * altitude_fused + BARO_WEIGHT * baro_corrected;
                
                // Correct velocity drift from baro-derived velocity
                float baro_velocity = (baro_corrected - last_baro_altitude) / 0.1f;  // 10Hz
                vertical_velocity = ACCEL_WEIGHT * vertical_velocity + BARO_WEIGHT * baro_velocity;
            }
            
            last_baro_altitude = baro_corrected;
        }
    }
    // Fused altitude available: altitude_fused (m), vertical_velocity (m/s)
    
    // Safety check: Stop motors if not armed or RC invalid
    if (!isArmed() || !isRCValid()) {
        stopAllMotors();
        pidResetAll();
        
        // Track timing even for early exit
        unsigned long loop_time = micros() - loop_start_time;
        loop_total_time += loop_time;
        loop_count++;
        if (loop_time > loop_max_time) loop_max_time = loop_time;
        
        return;
    }
    
    // Calculate desired angles from RC input (in degrees)
    // Max bank angle = 45 degrees
    float desired_roll = rc_roll_input * 45.0f;
    float desired_pitch = rc_pitch_input * 45.0f;
    
    // Yaw rate control (degrees per second)
    // Max yaw rate = 180 deg/s
    float desired_yaw_rate = rc_yaw_input * 180.0f;
    
    // Compute PID corrections using actual AHRS data
    float roll_correction = pidCompute(&pid_roll, desired_roll, current_roll, CONTROL_LOOP_DT);
    float pitch_correction = pidCompute(&pid_pitch, desired_pitch, current_pitch, CONTROL_LOOP_DT);
    float yaw_correction = pidCompute(&pid_yaw, desired_yaw_rate, 0.0f, CONTROL_LOOP_DT);  // Yaw rate control
    
    // Motor mixer (X-configuration quadcopter)
    motorMixer(rc_throttle_input, roll_correction, pitch_correction, yaw_correction);
    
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
    DEBUG_SERIAL.print("hPa");
    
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
