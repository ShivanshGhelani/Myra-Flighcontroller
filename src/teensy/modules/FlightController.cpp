/**
 * Flight Controller Module - Implementation
 * Main stabilization and control logic
 */

#include "FlightController.h"

void setupFlightController() {
    DEBUG_SERIAL.println("\n[FLIGHT CONTROLLER] Initializing...");
    DEBUG_SERIAL.print("  Control Rate: ");
    DEBUG_SERIAL.print(CONTROL_LOOP_HZ);
    DEBUG_SERIAL.println(" Hz");
    DEBUG_SERIAL.print("  Delta Time: ");
    DEBUG_SERIAL.print(CONTROL_LOOP_DT * 1000);
    DEBUG_SERIAL.println(" ms");
    DEBUG_SERIAL.println("  Status: OK");
}

void controlLoop() {
    // Update RC inputs
    updateRCInputs();
    
    // Safety check: Stop motors if not armed or RC invalid
    if (!isArmed() || !isRCValid() || !ahrs_updated) {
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
    
    // Compute PID corrections
    float roll_correction = pidCompute(&pid_roll, desired_roll, ahrs_roll, CONTROL_LOOP_DT);
    float pitch_correction = pidCompute(&pid_pitch, desired_pitch, ahrs_pitch, CONTROL_LOOP_DT);
    float yaw_correction = pidCompute(&pid_yaw, desired_yaw_rate, 0.0f, CONTROL_LOOP_DT);  // Yaw rate control
    
    // Motor mixer (X-configuration quadcopter)
    motorMixer(rc_throttle_input, roll_correction, pitch_correction, yaw_correction);
}

void checkRCTimeouts() {
    uint32_t now = micros();
    for (int i = 0; i < 10; i++) {
        if (now - rc_last_update[i] > RC_TIMEOUT) {
            rc_valid[i] = false;
        }
    }
}

void printStatus() {
    // One-liner status: ARM | MODE | RC | AHRS | THR/YAW | R/P/Y | RAW_RC | MOTORS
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
    
    DEBUG_SERIAL.print("AHRS:");
    DEBUG_SERIAL.print(ahrs_updated ? "OK" : "NO");
    DEBUG_SERIAL.print(" | ");
    
    // Show throttle and yaw inputs
    DEBUG_SERIAL.print("T:");
    DEBUG_SERIAL.print((int)(rc_throttle_input * 100));
    DEBUG_SERIAL.print("% Y:");
    DEBUG_SERIAL.print(rc_yaw_input, 2);
    DEBUG_SERIAL.print(" | ");
    
    // Show AHRS angles
    DEBUG_SERIAL.print("R:");
    DEBUG_SERIAL.print(ahrs_roll, 1);
    DEBUG_SERIAL.print(" P:");
    DEBUG_SERIAL.print(ahrs_pitch, 1);
    DEBUG_SERIAL.print(" Y:");
    DEBUG_SERIAL.print(ahrs_yaw, 1);
    DEBUG_SERIAL.print(" | ");
    
    // Show raw RC channels (CH1-CH4: Roll/Pitch/Throttle/Yaw)
    DEBUG_SERIAL.print("RAW:");
    DEBUG_SERIAL.print(rc_channels[0]); // CH1 Roll
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(rc_channels[1]); // CH2 Pitch
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(rc_channels[2]); // CH3 Throttle
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(rc_channels[3]); // CH4 Yaw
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
