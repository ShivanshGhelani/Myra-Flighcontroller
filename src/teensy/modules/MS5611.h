#ifndef MS5611_H
#define MS5611_H

#include <Arduino.h>
#include <Wire.h>

class MS5611 {
public:
    MS5611(TwoWire& wirePort = Wire2, uint8_t address = 0x77);
    
    bool begin();
    bool update();
    
    float getPressure() const { return pressure; }      // hPa
    float getTemperature() const { return temperature; } // °C
    float getAltitude() const { return altitude; }       // meters
    
    void setSeaLevelPressure(float slp) { seaLevelPressure = slp; } // Set reference pressure for altitude
    float getSeaLevelPressure() const { return seaLevelPressure; }
    
    void setTemperatureOffset(float offset) { temperatureOffset = offset; } // Compensation for self-heating
    void setAltitudeOffset(float offset) { altitudeOffset = offset; } // Ground level elevation
    
    bool isReady() const { return initialized; }

private:
    TwoWire& wire;
    uint8_t addr;
    bool initialized;

    enum class ConversionState : uint8_t {
        Idle,
        WaitingD1,
        WaitingD2,
    };
    
    // Calibration coefficients from PROM
    uint16_t C[8];
    
    // Converted values
    float pressure;      // hPa
    float temperature;   // °C
    float altitude;      // meters
    float seaLevelPressure;  // Reference pressure for altitude (hPa)
    float temperatureOffset; // Compensation for self-heating (°C)
    float altitudeOffset;    // Ground level elevation (meters)
    
    // Raw ADC values
    uint32_t D1;  // Pressure
    uint32_t D2;  // Temperature

    ConversionState convState;
    uint32_t convStartUs;
    static const uint32_t CONVERSION_TIME_US = 10000; // OSR=4096 ~9-10ms
    
    bool readPROM();
    bool startConversion(uint8_t cmd);
    uint32_t readADCResult();
    void calculate();
    
    // Commands
    static const uint8_t CMD_RESET = 0x1E;
    static const uint8_t CMD_CONV_D1_4096 = 0x48;  // Pressure OSR=4096
    static const uint8_t CMD_CONV_D2_4096 = 0x58;  // Temperature OSR=4096
    static const uint8_t CMD_ADC_READ = 0x00;
    static const uint8_t CMD_PROM_READ = 0xA0;
};

#endif
