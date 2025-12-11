# NEO-M9N GPS Configuration using u-blox u-center

## Overview
This guide configures your SmartElex NEO-M9N GPS module for optimal drone flight performance.

**Target Configuration:**
- Update Rate: 25Hz (maximum for 4 concurrent GNSS)
- Baud Rate: 38400 or 115200 (faster than default 9600)
- GNSS Systems: GPS + GLONASS + Galileo + BeiDou (all 4 enabled)
- Dynamic Platform Model: Airborne <2g (optimized for drones)
- NMEA + UBX protocol output

---

## Prerequisites

### 1. Download u-center Software
- Visit: https://www.u-blox.com/en/product/u-center
- Download latest version (u-center 2 or classic u-center)
- Install on Windows PC
- **Free software, no registration required**

### 2. Hardware Connection
**IMPORTANT:** Disconnect GPS from Teensy before connecting to PC!

**Option A: Direct USB-to-Serial Adapter** (Recommended)
```
USB-Serial Adapter    →    NEO-M9N Breakout
    VCC (3.3V)        →    VCC
    GND               →    GND
    TX                →    RX
    RX                →    TX
```

**Option B: Through Teensy** (if USB-Serial not available)
- Keep GPS connected to Teensy pins 0/1
- Upload a simple serial passthrough sketch to Teensy
- Connect Teensy to PC via USB

---

## Step-by-Step Configuration

### Step 1: Connect to GPS Module

1. **Launch u-center**
2. **Connect GPS to PC** via USB-Serial adapter
3. **In u-center menu:**
   - Click `Receiver` → `Port` → Select your COM port (e.g., COM15)
   - Click `Receiver` → `Baudrate` → Select `9600` (default)
4. **Wait for connection** (green indicator bottom-right)
5. **Verify data flow:**
   - You should see messages in the `Text Console` window
   - Satellites should appear in `Satellite` view (skyplot)

---

### Step 2: Configure Update Rate to 25Hz

1. **Open Configuration View:**
   - Menu: `View` → `Configuration View` (or press F9)

2. **Navigate to Rate (Rates) Settings:**
   - In left panel, click `RATE (Rates)`

3. **Set Measurement Rate:**
   - `Measurement Period`: **40 ms** (1000ms / 25Hz = 40ms)
   - `Navigation Rate`: **1** (cycles)
   - This gives you 25 position updates per second

4. **Apply Settings:**
   - Click `Send` button at bottom-left of configuration window
   - **Important:** This only applies to RAM, not saved yet!

---

### Step 3: Configure GNSS Systems (All 4 Constellations)

1. **In Configuration View, navigate to:**
   - `GNSS (GNSS Config)`

2. **Enable All Systems:**
   - ✅ GPS (USA) - Enable
   - ✅ GLONASS (Russia) - Enable
   - ✅ Galileo (Europe) - Enable
   - ✅ BeiDou (China) - Enable
   - ❌ QZSS - Disable (only useful in Japan)
   - ❌ IMES - Disable (indoor positioning, not needed)

3. **Verify Channels:**
   - Total channels should be ≤92 (module limit)
   - Recommended distribution:
     - GPS: 24 channels
     - GLONASS: 24 channels
     - Galileo: 22 channels
     - BeiDou: 22 channels

4. **Apply Settings:**
   - Click `Send` button

---

### Step 4: Set Dynamic Platform Model (Airborne)

1. **In Configuration View, navigate to:**
   - `NAV5 (Navigation 5)`

2. **Set Dynamic Platform Model:**
   - Select: **Airborne < 2g**
   - This optimizes GPS for drone flight (not pedestrian or automotive)

3. **Benefits of Airborne Mode:**
   - Better handling of rapid position changes
   - Optimized Kalman filter for flight dynamics
   - Improved velocity estimation during maneuvers

4. **Apply Settings:**
   - Click `Send` button

---

### Step 5: Increase Baud Rate (Optional but Recommended)

**Why?** 25Hz at 9600 baud can be tight. Higher baud rate = more headroom.

1. **In Configuration View, navigate to:**
   - `PRT (Ports)`

2. **Select UART1 (Serial Port):**
   - Port: `UART1` (the serial port you're using)

3. **Set Baud Rate:**
   - Change from `9600` to `38400` or `115200`
   - **Recommended:** `38400` (good balance, widely supported)

4. **Apply Settings:**
   - Click `Send` button
   - **Connection will be lost!**

5. **Reconnect at New Baud Rate:**
   - Menu: `Receiver` → `Baudrate` → Select `38400`
   - Connection should re-establish

6. **Update Teensy Code:**
   - Change `GPS_BAUD` in `Config.h` from `9600` to `38400`

---

### Step 6: Configure NMEA Message Output (Fine-tuning)

**Goal:** Only output essential NMEA messages to reduce data overhead.

1. **In Configuration View, navigate to:**
   - `MSG (Messages)`

2. **Enable Essential Messages for UART1:**
   - ✅ `GGA` (Global Positioning System Fix Data) - **ESSENTIAL**
   - ✅ `RMC` (Recommended Minimum) - **ESSENTIAL**
   - ✅ `GSA` (GPS DOP and active satellites) - Useful
   - ✅ `GSV` (Satellites in view) - Optional (heavy data)
   - ❌ `GLL`, `VTG`, `ZDA` - Disable (redundant)

3. **Set Output Rate:**
   - For each enabled message, set UART1 output rate to `1` (every solution)

4. **Apply Settings:**
   - Click `Send` for each message

---

### Step 7: Enable UBX Binary Protocol (Optional, Advanced)

**SKIP THIS STEP FOR NOW** - Your current TinyGPS++ library only supports NMEA, not UBX.

**Why Skip?**
- TinyGPS++ library parses NMEA text messages (like $GPGGA, $GPRMC)
- UBX is a different binary format that requires a different library
- Your GPS is already working perfectly with NMEA at 25Hz!

**If You Still Want UBX (Future Enhancement):**

1. **Finding UBX Messages in u-center:**
   - In Configuration View, click `MSG (Messages)`
   - **Look at the TOP of the window** - there are TWO tabs:
     - `NMEA` tab (default) - This is what you've been using
     - `UBX` tab - **Click this tab** to switch to UBX messages
   
2. **Enable UBX Messages:**
   - After clicking UBX tab, you'll see a list like:
     - `01-07 NAV-PVT` (Navigation Position Velocity Time)
     - `01-35 NAV-SAT` (Satellite Information)
   - Select `01-07 NAV-PVT`
   - In the right panel, set `UART1` output rate to `1`
   - Click `Send`
   - Repeat for `01-35 NAV-SAT`

3. **IMPORTANT: You MUST change your Teensy library:**
   - TinyGPS++ will NOT work with UBX!
   - You need SparkFun u-blox library instead
   - This requires rewriting your GPS.cpp code

**Recommendation:** Stick with NMEA for now. It's working great and TinyGPS++ is simpler. You can always switch to UBX later if you need the extra efficiency.

---

### Step 8: Save Configuration to Flash

**CRITICAL:** All changes above are in RAM and will be lost on power cycle!

1. **In Configuration View, navigate to:**
   - `CFG (Configuration)`

2. **Save Current Configuration:**
   - Section: `Save current configuration`
   - Select devices to save to:
     - ✅ BBR (Battery-backed RAM)
     - ✅ Flash (Non-volatile memory)
     - ❌ EEPROM (not applicable)

3. **Click `Send`**
   - Configuration is now permanent!

4. **Verify:**
   - Power cycle the GPS module
   - Reconnect in u-center
   - Check that all settings are still active

---

### Step 9: Test Configuration

1. **Check Update Rate:**
   - Menu: `View` → `Packet Console`
   - Observe message timestamps
   - Should see updates every 40ms (25Hz)

2. **Check Satellite Count:**
   - Menu: `View` → `Satellite`
   - Should see satellites from multiple constellations (GPS, GLONASS, Galileo, BeiDou)

3. **Check Accuracy:**
   - In `Data View`, check `hAcc` (horizontal accuracy)
   - With 12+ satellites and HDOP <1.0, expect <2m accuracy

4. **Verify NMEA Output:**
   - Menu: `View` → `Text Console`
   - Should see GGA, RMC messages streaming at 25Hz

---

## Summary of Optimized Settings

| Parameter | Default | Optimized | Reason |
|-----------|---------|-----------|--------|
| Update Rate | 1Hz | **25Hz** | Maximum speed for 4 GNSS |
| Baud Rate | 9600 | **38400** | Higher bandwidth for 25Hz |
| GNSS Systems | GPS only | **GPS+GLO+GAL+BDS** | 92 channels, better accuracy |
| Platform Model | Portable | **Airborne <2g** | Optimized for drone flight |
| NMEA Messages | All | **GGA+RMC only** | Reduce bandwidth |

---

## Teensy Code Changes After Configuration

After configuring GPS to 38400 baud and 25Hz:

**File:** `src/teensy/modules/Config.h`
```cpp
#define GPS_BAUD        38400       // Updated from 9600
#define GPS_UPDATE_HZ   25          // Already set to 25Hz
```

**Recompile and upload** flight firmware after making these changes.

---

## Troubleshooting

### GPS Not Connecting in u-center
- Check COM port number in Device Manager
- Verify 3.3V power supply (NEO-M9N is 3.3V only!)
- Try different USB-Serial adapter
- Check TX/RX not swapped

### Configuration Not Saving
- Make sure to click `Send` in CFG window
- Select both BBR and Flash
- Power cycle to verify

### No Satellites After Configuration
- Wait 30-60 seconds for cold start
- Ensure GPS antenna has clear sky view
- Check GNSS systems are enabled in u-center

### 25Hz Too Fast (Data Overload)
- Reduce to 10Hz (100ms measurement period)
- Disable GSV messages (reduces bandwidth significantly)
- Increase baud rate to 115200

### Baud Rate Change Lost Connection
- Reconnect at new baud rate in u-center
- Update Teensy code to match
- If locked out, use u-center recovery: `Receiver` → `Baudrate` → `Autobaud`

---

## Advanced: UBX Protocol Integration (Future)

If you want even better performance, switch from NMEA to UBX binary:

**Advantages:**
- More efficient (binary vs text)
- Higher precision (double vs ASCII)
- More data (velocity vectors, DOP values, etc.)
- Less bandwidth at 25Hz

**Arduino Library:**
```ini
lib_deps = 
    sparkfun/SparkFun u-blox GNSS Arduino Library@^2.2.26
```

**Sample Code:**
```cpp
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
SFE_UBLOX_GNSS myGPS;

void setup() {
    myGPS.begin(Serial1);
    myGPS.setNavigationFrequency(25); // 25Hz
}
```

---

## References

- u-blox NEO-M9N Datasheet: https://www.u-blox.com/en/product/neo-m9n-module
- u-blox Protocol Specification: https://www.u-blox.com/en/docs/UBX-18010854
- u-center User Guide: https://www.u-blox.com/en/product/u-center

---

**Configuration Date:** December 1, 2025  
**GPS Module:** SmartElex NEO-M9N GNSS Breakout  
**Target Platform:** Teensy 4.1 Flight Controller  
**Current Status:** GPS lock achieved with 12 satellites, HDOP 0.72 (EXCELLENT)
