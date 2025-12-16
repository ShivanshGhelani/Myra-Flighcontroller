/**
 * AHRS Module for ICM-20948 with DMP - Implementation
 * Hardware-accelerated 9DOF sensor fusion @ 200Hz
 */

#include "AHRS_ICM20948.h"
#include "Config.h"

// DMP sensor instance
ICM_20948_I2C myICM;

// Global variables
float ahrs_roll = 0.0f, ahrs_pitch = 0.0f, ahrs_yaw = 0.0f;
bool ahrs_updated = false;

// Quaternion from DMP
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// Raw accelerometer (for altitude fusion)
float accel_x = 0.0f, accel_y = 0.0f, accel_z = 0.0f;  // in g

// Raw gyroscope (deg/s) - MUST use raw data for D-term, NOT differentiated angles
float gyro_roll_rate = 0.0f, gyro_pitch_rate = 0.0f, gyro_yaw_rate = 0.0f;

// Last valid angles for spike detection
float last_valid_roll = 0.0f, last_valid_pitch = 0.0f, last_valid_yaw = 0.0f;
bool has_valid_angles = false;

// Timing
unsigned long lastAHRSUpdate = 0;

bool setupAHRS() {
    // DEBUG_SERIAL.println("\n[AHRS] Initializing ICM-20948 with DMP...");
    
    // Initialize I2C
    Wire.begin();
    Wire.setClock(400000); // 400kHz - MAX speed for DMP @ 200Hz (CRITICAL!)
    delay(100);
    
    // Initialize sensor
    myICM.begin(Wire, 1); // AD0 = 1 for address 0x69
    
    // DEBUG_SERIAL.print("  Initialization of sensor: ");
    // DEBUG_SERIAL.println(myICM.statusString());
    if (myICM.status != ICM_20948_Stat_Ok) {
        // DEBUG_SERIAL.println("    ✗ FAILED - retrying...");
        delay(500);
        myICM.begin(Wire, 1);
        if (myICM.status != ICM_20948_Stat_Ok) {
            return false;
        }
    }
    // DEBUG_SERIAL.println("    ✓ Device connected");
    
    // Configure sensor ranges: ±1000dps gyro, ±8g accel (for flight)
    ICM_20948_fss_t myFSS;
    myFSS.a = gpm8;    // ±8g accelerometer (aggressive maneuvers)
    myFSS.g = dps1000; // ±1000dps gyroscope (360° flip in 0.36s)
    myICM.setFullScale((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myFSS);
    // DEBUG_SERIAL.println("    ✓ Ranges: ±8g accel, ±1000dps gyro");
    
    // Enable DMP
    DEBUG_SERIAL.println("  Enabling DMP (Digital Motion Processor)...");
    bool success = true;
    
    // Initialize DMP
    success &= (myICM.initializeDMP() == ICM_20948_Stat_Ok);
    
    // Enable game rotation vector (6-axis: accel + gyro)
    success &= (myICM.enableDMPSensor(INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR) == ICM_20948_Stat_Ok);
    
    // Enable raw accelerometer (helps stabilize DMP)
    success &= (myICM.enableDMPSensor(INV_ICM20948_SENSOR_RAW_ACCELEROMETER) == ICM_20948_Stat_Ok);
    
    // Set ODR (Output Data Rate) to max: 225Hz
    success &= (myICM.setDMPODRrate(DMP_ODR_Reg_Quat6, 0) == ICM_20948_Stat_Ok);
    
    // Enable FIFO
    success &= (myICM.enableFIFO() == ICM_20948_Stat_Ok);
    
    // Enable DMP
    success &= (myICM.enableDMP() == ICM_20948_Stat_Ok);
    
    // Reset DMP and FIFO
    success &= (myICM.resetDMP() == ICM_20948_Stat_Ok);
    success &= (myICM.resetFIFO() == ICM_20948_Stat_Ok);
    
    if (!success) {
        DEBUG_SERIAL.println("    ✗ DMP configuration failed");
        DEBUG_SERIAL.println("    ⚠ Falling back to non-DMP mode");
        return false;
    }
    
    // DEBUG_SERIAL.println("  ✓ AHRS ready @ 225Hz (DMP 6-axis game rotation)");
    
    return true;
}

void updateAHRS() {
    icm_20948_DMP_data_t data;
    
    // Drain FIFO to get most recent data (eliminates latency)
    // DMP @ 225Hz produces more samples than our 100Hz poll rate
    // Keep reading until we get the newest packet
    int fifo_reads = 0;
    do {
        myICM.readDMPdataFromFIFO(&data);
        fifo_reads++;
        
        // Safety: limit FIFO drain to prevent infinite loop
        if (fifo_reads > 5) break;
        
    } while (myICM.status == ICM_20948_Stat_FIFOMoreDataAvail);
    
    // Check if we got valid data
    if ((myICM.status != ICM_20948_Stat_Ok) && (myICM.status != ICM_20948_Stat_FIFOMoreDataAvail)) {
        // No data available or error
        ahrs_updated = false;
        return;
    }
    
    // Check if quaternion data is available (game rotation vector: 6-axis)
    if ((data.header & DMP_header_bitmap_Quat6) > 0) {
        // Extract quaternion from DMP (already normalized by hardware)
        // Q30 format: divide by 2^30 = 1073741824
        double q1_d = ((double)data.Quat6.Data.Q1) / 1073741824.0;
        double q2_d = ((double)data.Quat6.Data.Q2) / 1073741824.0;
        double q3_d = ((double)data.Quat6.Data.Q3) / 1073741824.0;
        
        // Calculate magnitude of vector components
        double sqSum = (q1_d * q1_d) + (q2_d * q2_d) + (q3_d * q3_d);
        
        // Strict validation: quaternion vector magnitude should be very close to <= 1.0
        // Corrupted FIFO reads produce invalid quaternions with sqSum >> 1.0
        if (sqSum > 1.02) {  // Tightened from 1.1 - only allow tiny numerical error
            // Corrupted quaternion - skip this update, keep last good values
            ahrs_updated = false;
            return;
        }
        
        // Calculate q0 (scalar part) from normalization: q0^2 + q1^2 + q2^2 + q3^2 = 1
        // Clamp to handle slight numerical overshoot
        double q0_d = sqrt(fmax(0.0, 1.0 - sqSum));
        
        // Store as floats
        float new_q0 = (float)q0_d;
        float new_q1 = (float)q1_d;
        float new_q2 = (float)q2_d;
        float new_q3 = (float)q3_d;
        
        // Convert quaternion to Euler angles (temporary)
        float new_roll, new_pitch, new_yaw;
        quaternionToEuler(new_q0, new_q1, new_q2, new_q3, new_roll, new_pitch, new_yaw);
        
        // Rate-of-change validation: reject physically impossible angle jumps
        // At 225Hz DMP rate, max change in 1 sample should be < 10° even during aggressive movement
        if (has_valid_angles) {
            float d_roll = abs(new_roll - last_valid_roll);
            float d_pitch = abs(new_pitch - last_valid_pitch);
            float d_yaw = abs(new_yaw - last_valid_yaw);
            
            // Handle yaw wraparound (359° -> 1° is 2°, not 358°)
            if (d_yaw > 180.0f) d_yaw = 360.0f - d_yaw;
            
            // Reject if any axis changed more than 30° in one sample (indicates corruption)
            if (d_roll > 30.0f || d_pitch > 30.0f || d_yaw > 30.0f) {
                // Angle spike detected - corrupted data, keep last good values
                ahrs_updated = false;
                return;
            }
        }
        
        // Valid quaternion and angles - accept update
        q0 = new_q0;
        q1 = new_q1;
        q2 = new_q2;
        q3 = new_q3;
        ahrs_roll = new_roll;
        ahrs_pitch = new_pitch;
        ahrs_yaw = new_yaw;
        
        // Store for next rate-of-change check
        last_valid_roll = new_roll;
        last_valid_pitch = new_pitch;
        last_valid_yaw = new_yaw;
        has_valid_angles = true;
        
        ahrs_updated = true;
        lastAHRSUpdate = micros();
    } else {
        // No quaternion data in this packet (might be accelerometer or other sensor)
        ahrs_updated = false;
    }
    
    // Read raw accelerometer if available (for altitude fusion)
    if ((data.header & DMP_header_bitmap_Accel) > 0) {
        // DMP raw accel is in Q16 fixed-point (divide by 2^16)
        accel_x = (float)data.Raw_Accel.Data.X / 32768.0f;  // Convert to g
        accel_y = (float)data.Raw_Accel.Data.Y / 32768.0f;
        accel_z = (float)data.Raw_Accel.Data.Z / 32768.0f;
    }
    
    // Read RAW GYRO directly from sensor registers (NOT from DMP FIFO)
    // CRITICAL: D-term MUST use raw angular velocity, not differentiated angles
    // DMP FIFO doesn't include gyro data, so we read it separately
    if (myICM.dataReady()) {
        myICM.getAGMT();  // Read all sensor data (accel, gyro, mag, temp)
        
        // Gyro full scale: ±1000 dps (configured in setupAHRS)
        // ICM library automatically converts to deg/s
        gyro_roll_rate = myICM.gyrX();   // X-axis gyro (roll rate)
        gyro_pitch_rate = myICM.gyrY();  // Y-axis gyro (pitch rate)
        gyro_yaw_rate = myICM.gyrZ();    // Z-axis gyro (yaw rate)
    }
}

void quaternionToEuler(float q0, float q1, float q2, float q3, 
                       float &roll, float &pitch, float &yaw) {
    // Roll (X-axis rotation)
    float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    roll = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;
    
    // Pitch (Y-axis rotation)
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f)
        pitch = copysignf(90.0f, sinp); // Use 90 degrees if out of range
    else
        pitch = asinf(sinp) * RAD_TO_DEG;
    
    // Yaw (Z-axis rotation)
    float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    yaw = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG;
    
    // Normalize yaw to 0-360
    if (yaw < 0) yaw += 360.0f;
}
