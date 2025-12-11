/**
 * Flight Controller Module - Implementation
 * Main stabilization and control logic
 */

#include "FlightController.h"

// External sensor objects (defined in main.cpp)
extern MS5611 barometer;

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
    barometer.setSeaLevelPressure(1007.5);  // Local sea level pressure (hPa)
    
    // CRITICAL CALIBRATION:
    // Temperature: MS5611 reads 34\u00b0C but ambient is 19\u00b0C = -15\u00b0C offset (self-heating from Teensy)
    // Altitude: 5th floor + Ahmedabad elevation 60m = ~15-20m building + 60m = need to add height
    barometer.setTemperatureOffset(-15.0);  // Compensate for self-heating (-15\u00b0C)
    barometer.setAltitudeOffset(55.0);      // Ground elevation (60m Ahmedabad - 5m sensor reading)
    
    DEBUG_SERIAL.println("  Barometer: MS5611 OK (Wire2)");
    
    DEBUG_SERIAL.print("  Control Rate: ");
    DEBUG_SERIAL.print(CONTROL_LOOP_HZ);
    DEBUG_SERIAL.println(" Hz");
    DEBUG_SERIAL.print("  Delta Time: ");
    DEBUG_SERIAL.print(CONTROL_LOOP_DT * 1000);
    DEBUG_SERIAL.println(" ms");
    DEBUG_SERIAL.println("  Status: READY FOR FLIGHT!");
}

void controlLoop() {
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
    
    // Update barometer (altitude)
    barometer.update();
    // Altitude and pressure available for altitude hold mode
    
    // Safety check: Stop motors if not armed or RC invalid
    if (!isArmed() || !isRCValid()) {
        stopAllMotors();
        pidResetAll();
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
    
    // Magnetometer status (check if mag is valid)
    DEBUG_SERIAL.print("MAG:");
    DEBUG_SERIAL.print(ahrs_mag_valid ? "OK" : "NO");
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
    
    // Show altitude and temperature
    DEBUG_SERIAL.print("Alt:");
    DEBUG_SERIAL.print(altitude, 1);
    DEBUG_SERIAL.print("m T:");
    DEBUG_SERIAL.print(temperature, 1);
    DEBUG_SERIAL.print("°C | ");
    
    // Show pressure
    DEBUG_SERIAL.print("P:");
    DEBUG_SERIAL.print(pressure, 1);
    DEBUG_SERIAL.print("hPa");
    DEBUG_SERIAL.print(" | ");
    
    // Show motor outputs
    DEBUG_SERIAL.print("M:");
    DEBUG_SERIAL.print(motor_fl);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(motor_fr);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(motor_rr);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.println(motor_rl);
}
