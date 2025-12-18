#include "MS5611.h"

MS5611::MS5611(TwoWire& wirePort, uint8_t address)
    : wire(wirePort), addr(address), initialized(false),
      pressure(0), temperature(0), altitude(0), seaLevelPressure(1013.25),
            temperatureOffset(0), altitudeOffset(0), D1(0), D2(0),
            convState(ConversionState::Idle), convStartUs(0) {
    for (int i = 0; i < 8; i++) C[i] = 0;
}

bool MS5611::begin() {
    wire.begin();
    wire.setClock(100000); // 100kHz - barometer doesn't need speed
    
    // Reset device
    wire.beginTransmission(addr);
    wire.write(CMD_RESET);
    if (wire.endTransmission() != 0) {
        return false;
    }
    delay(10);
    
    // Read calibration coefficients
    if (!readPROM()) {
        return false;
    }
    
    initialized = true;
    convState = ConversionState::Idle;
    convStartUs = micros();

    // Prime the first conversion so values become available quickly.
    // update() will complete the pipeline when called periodically.
    startConversion(CMD_CONV_D1_4096);
    convState = ConversionState::WaitingD1;
    convStartUs = micros();
    return true;
}

bool MS5611::readPROM() {
    for (uint8_t i = 0; i < 8; i++) {
        wire.beginTransmission(addr);
        wire.write(CMD_PROM_READ + (i * 2));
        if (wire.endTransmission() != 0) {
            return false;
        }
        
        if (wire.requestFrom(addr, (uint8_t)2) != 2) {
            return false;
        }
        
        C[i] = (wire.read() << 8) | wire.read();
    }
    
    return true;
}

bool MS5611::startConversion(uint8_t cmd) {
    wire.beginTransmission(addr);
    wire.write(cmd);
    return (wire.endTransmission() == 0);
}

uint32_t MS5611::readADCResult() {
    // Read ADC result (3 bytes)
    wire.beginTransmission(addr);
    wire.write(CMD_ADC_READ);
    if (wire.endTransmission() != 0) {
        return 0;
    }

    if (wire.requestFrom(addr, (uint8_t)3) != 3) {
        return 0;
    }

    uint32_t result = 0;
    result = (uint32_t)wire.read() << 16;
    result |= (uint32_t)wire.read() << 8;
    result |= wire.read();
    return result;
}

void MS5611::calculate() {
    // Temperature calculation
    int32_t dT = D2 - ((uint32_t)C[5] << 8);
    int32_t TEMP = 2000 + ((int64_t)dT * C[6] / 8388608);
    
    // Pressure calculation with temperature compensation
    int64_t OFF = ((int64_t)C[2] << 16) + ((int64_t)C[4] * dT / 128);
    int64_t SENS = ((int64_t)C[1] << 15) + ((int64_t)C[3] * dT / 256);
    
    // Second order temperature compensation
    int64_t T2 = 0, OFF2 = 0, SENS2 = 0;
    
    if (TEMP < 2000) {
        T2 = ((int64_t)dT * dT) / 2147483648;
        OFF2 = 5 * ((TEMP - 2000) * (TEMP - 2000)) / 2;
        SENS2 = 5 * ((TEMP - 2000) * (TEMP - 2000)) / 4;
        
        if (TEMP < -1500) {
            OFF2 = OFF2 + 7 * ((TEMP + 1500) * (TEMP + 1500));
            SENS2 = SENS2 + 11 * ((TEMP + 1500) * (TEMP + 1500)) / 2;
        }
    }
    
    TEMP -= T2;
    OFF -= OFF2;
    SENS -= SENS2;
    
    int32_t P = ((D1 * SENS / 2097152) - OFF) / 8192;
    
    // CRITICAL: GY-63 2x correction ONLY applies to PRESSURE, NOT temperature!
    // Temperature is correct as-is from MS5611 datasheet calculation
    float rawTemp = TEMP / 100.0;  // Raw sensor temperature
    temperature = rawTemp + temperatureOffset;  // Apply compensation for self-heating
    pressure = (P / 100.0) / 2.0;  // hPa (divide by 2 for GY-63 modules)
    
    // Calculate altitude using barometric formula with configurable reference
    // h = 44330 * (1 - (P/P0)^0.1903) where P0 = sea level pressure
    // Use actual current sea level pressure for accurate altitude
    float rawAltitude = 44330.0 * (1.0 - pow(pressure / seaLevelPressure, 0.1903));
    altitude = rawAltitude + altitudeOffset;  // Add building/ground elevation offset
}

bool MS5611::update() {
    if (!initialized) return false;

    uint32_t nowUs = micros();

    switch (convState) {
        case ConversionState::Idle:
            if (!startConversion(CMD_CONV_D1_4096)) return false;
            convState = ConversionState::WaitingD1;
            convStartUs = nowUs;
            return false;

        case ConversionState::WaitingD1:
            if ((uint32_t)(nowUs - convStartUs) < CONVERSION_TIME_US) return false;
            D1 = readADCResult();
            if (D1 == 0) {
                convState = ConversionState::Idle;
                return false;
            }
            if (!startConversion(CMD_CONV_D2_4096)) {
                convState = ConversionState::Idle;
                return false;
            }
            convState = ConversionState::WaitingD2;
            convStartUs = nowUs;
            return false;

        case ConversionState::WaitingD2:
            if ((uint32_t)(nowUs - convStartUs) < CONVERSION_TIME_US) return false;
            D2 = readADCResult();
            if (D2 == 0) {
                convState = ConversionState::Idle;
                return false;
            }

            calculate();

            // Immediately start next pressure conversion to keep readings fresh.
            if (startConversion(CMD_CONV_D1_4096)) {
                convState = ConversionState::WaitingD1;
                convStartUs = nowUs;
            } else {
                convState = ConversionState::Idle;
            }

            return true;
    }

    return false;
}
