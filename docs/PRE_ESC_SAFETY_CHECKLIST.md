# Pre-ESC Safety Checklist - DO NOT SKIP

## Critical Reality Check

**Before blaming ESCs, prove the control system works.**

If any of these 5 tests fail, ESCs are NOT the problem.

---

## Test 1: KD=0 → Motors Are Smooth

### Current State:
```cpp
// Config.h
ROLL_KD  = 0.0f
PITCH_KD = 0.0f
YAW_KD   = 0.0f
```

### Test Procedure:
1. Build and upload firmware
2. Remove propellers
3. ARM at idle
4. Move roll/pitch/yaw sticks rapidly
5. Watch motor outputs: `M:1000,1000,1000,1000`

### ✅ Pass Criteria:
- Motors stay at idle (1000µs)
- No kicks or spikes
- Smooth, even response
- No noise when disarmed

### ❌ Fail Indicators:
- Motors jump on stick movement → D-term sign wrong or still coupled to error
- One motor different → ESC calibration issue (expected)
- All motors kick together → derivative kick (shouldn't happen with KD=0)

**Status**: ⏳ Pending bench test

---

## Test 2: Increasing KP → Stiff Response, No Oscillation

### Current State:
```cpp
ROLL_KP  = 1.2f
PITCH_KP = 1.2f
```

### Test Procedure (Hand Test, Props Off):
1. ARM at idle
2. Hold drone, tilt right 10° → watch motor outputs
3. Verify: Right motors (FR, RR) speed up
4. Increase KP: 1.2 → 1.5 → 2.0
5. Repeat tilt test

### ✅ Pass Criteria:
- Higher KP → stronger motor response to same tilt
- Motors respond smoothly, no oscillation
- Proportional: 10° tilt → small correction, 30° tilt → large correction
- Returns to idle when level

### ❌ Fail Indicators:
- Oscillation at KP > 1.5 → P/D coupling issue (expected with hybrid architecture)
- Wrong motors speed up → motor mixer signs wrong
- No response → P-term not working or AHRS angles bad

### Tuning Ceiling:
With hybrid architecture, expect oscillation at KP > 2.0-2.5.  
That's the architecture limit, not a bug.

**Status**: ⏳ Pending hand test

---

## Test 3: Gyro Rates Are deg/s, Not Raw ADC

### Current Implementation:
```cpp
// AHRS_ICM20948.cpp
float dt = (current_time - prev_angle_time) / 1000000.0f;
gyro_roll_rate = (new_roll - prev_roll) / dt;
gyro_pitch_rate = (new_pitch - prev_pitch) / dt;
```

**Input**: `new_roll` is in degrees (from Euler conversion)  
**Output**: `gyro_rate` is in deg/s

### Verification Test:
1. Build and upload
2. ARM at idle
3. Add debug output:
   ```cpp
   DEBUG_SERIAL.print("GR:");
   DEBUG_SERIAL.print(gyro_roll_rate, 1);
   DEBUG_SERIAL.print(" GP:");
   DEBUG_SERIAL.print(gyro_pitch_rate, 1);
   DEBUG_SERIAL.print(" GY:");
   DEBUG_SERIAL.println(gyro_yaw_rate, 1);
   ```
4. Tilt drone by hand (gentle, ~45° in 1 second)

### ✅ Pass Criteria:
- Stationary: Gyro rates near 0 (±5 deg/s noise is OK)
- Gentle tilt: 20-60 deg/s (human hand speed)
- Fast movement: 100-300 deg/s
- **NOT**: 0-65535 (raw ADC), 0-1 (normalized), 0-10 (radians)

### ❌ Fail Indicators:
- Rates are 0-4096 → raw ADC counts, wrong scale
- Rates are 0.1-0.5 → radians, need conversion (deg = rad × 57.3)
- Rates are 0-1 → normalized, missing scaling
- Rates are ±1000+ when stationary → noise, bad computation

**Status**: ⏳ Pending verification (likely correct, but MUST verify)

---

## Test 4: Roll/Pitch Signs Correct

### Motor Mixer (X-Configuration):
```cpp
// MotorControl.cpp
float fl = base_throttle + roll_correction + pitch_correction - yaw_correction;
float fr = base_throttle - roll_correction + pitch_correction + yaw_correction;
float rr = base_throttle - roll_correction - pitch_correction - yaw_correction;
float rl = base_throttle + roll_correction - pitch_correction + yaw_correction;
```

### Expected Behavior:
```
Tilt RIGHT  (roll > 0):  FL↑ RL↑ FR↓ RR↓  (left motors speed up)
Tilt LEFT   (roll < 0):  FL↓ RL↓ FR↑ RR↑  (right motors speed up)
Tilt BACK   (pitch > 0): FL↑ FR↑ RL↓ RR↓  (front motors speed up)
Tilt FORWARD(pitch < 0): FL↓ FR↓ RL↑ RR↑  (rear motors speed up)
```

### Test Procedure (Hand Test, Props Off):
1. ARM at idle throttle (5-10%)
2. Hold drone, tilt RIGHT
3. Watch serial: `M:1050,1000,1000,1050` (FL/RL increase)
4. Repeat for LEFT, BACK, FORWARD

### ✅ Pass Criteria:
- Tilt right → left side speeds up (FL, RL)
- Tilt back → front motors speed up (FL, FR)
- Magnitude reasonable: ±50µs for 10° tilt @ KP=1.2

### ❌ Fail Indicators:
- Tilt right → right motors speed up → **roll sign wrong**
- Tilt back → rear motors speed up → **pitch sign wrong**
- All motors same → PID not running or gains too low
- Inverted: correct motors but opposite direction → **AHRS frame wrong**

### Fix If Wrong:
```cpp
// FlightController.cpp - flip PID input signs
float desired_roll = -rc_roll_input * 45.0f;   // Negate if wrong
float desired_pitch = -rc_pitch_input * 45.0f; // Negate if wrong
```

**Status**: ⏳ Pending hand test

---

## Test 5: Yaw Responds, Not Drifting

### Current Implementation Issue:
```cpp
// FlightController.cpp (WEIRD but functional)
float yaw_correction = pidCompute(&pid_yaw, desired_yaw_rate, 0.0f, 
                                  CONTROL_LOOP_DT, flying, gyro_yaw_rate);
```

**Problem**: `measured = 0.0f` (constant)  
**Effect**: P-term becomes `kp * desired_yaw_rate` instead of `kp * rate_error`

### Test Procedure (Hand Test, Props Off):
1. ARM at idle throttle (10%)
2. Hold drone level, neutral yaw stick → all motors equal
3. Yaw stick RIGHT → watch motor outputs
4. Expected: FL↑ RL↑ FR↓ RR↓ (differential thrust)

### ✅ Pass Criteria:
- Neutral stick → all motors equal (no drift)
- Yaw right → FL/RL increase, FR/RR decrease
- Proportional: small stick → small diff, full stick → large diff
- Release stick → motors return to equal

### ❌ Fail Indicators:
- Neutral stick → motors different → **yaw drift** (expected without mag)
- Yaw right → wrong motors → **yaw sign inverted**
- No response → **yaw PID not working**

### Known Limitation:
**No heading hold** (no magnetometer). Yaw will drift slowly over time.  
This is **expected**. Manual correction needed.

If yaw drifts >10 deg/second while stationary → gyro bias or bad calculation.

**Status**: ⏳ Pending hand test

---

## Verification Matrix

| Test | What It Proves | If It Fails |
|------|----------------|-------------|
| **1. KD=0 smooth** | D-term not causing kicks | D-term implementation wrong |
| **2. KP scaling** | P-term proportional to error | P-term sign or AHRS wrong |
| **3. Gyro units** | Rates in deg/s, not raw | Scaling or unit conversion wrong |
| **4. Roll/pitch signs** | Motor mixer correct | Mixer signs or AHRS frame wrong |
| **5. Yaw response** | Yaw control functional | Yaw logic or gyro wrong |

---

## Decision Tree

### All 5 Tests Pass ✅
→ **Control system is correct**  
→ **Safe to calibrate ESCs**  
→ **Safe to hover test**  
→ Any remaining issues are hardware (ESCs, motors, props)

### Test 1 or 2 Fails ❌
→ **PID implementation problem**  
→ **DO NOT fly**  
→ Fix D-term coupling or P-term signs first

### Test 3 Fails ❌
→ **Gyro scaling wrong**  
→ **D-term using wrong units**  
→ Fix AHRS rate computation before flight

### Test 4 Fails ❌
→ **Motor mixer or AHRS frame wrong**  
→ **WILL crash immediately**  
→ Fix signs before applying power

### Test 5 Fails ❌
→ **Yaw control not working**  
→ Can fly without yaw (risky)  
→ Fix before autonomous flight

---

## The ESC Red Herring

### ESC Issues Look Like:
- One motor starts at 1500µs (calibration)
- Motors beep on ARM (protocol mismatch)
- Uneven spool-up (throttle curve)
- One motor hot (damaged ESC)

### PID Issues Look Like:
- All motors kick together (derivative kick)
- Wrong motors respond to tilt (mixer signs)
- Oscillation at low gains (P/D coupling)
- No response (PID not running)

**Don't confuse the two.**

Your "one motor at 1500µs" is **definitely** an ESC issue.  
But before fixing that, prove the FC output is correct.

---

## Pre-Flight Checklist (Complete This First)

```
[ ] Test 1: KD=0 bench test → motors smooth
[ ] Test 2: Hand tilt test → correct motors respond
[ ] Test 3: Gyro rate units → verify deg/s output
[ ] Test 4: Roll/pitch signs → verify motor mixer
[ ] Test 5: Yaw response → verify yaw control

[ ] All 5 pass → proceed to ESC calibration
[ ] Any fail → fix software first
```

---

## Debug Output Template

Add this to `FlightController.cpp` for testing:

```cpp
// In printStatus() or separate debug function
static uint8_t debug_counter = 0;
if (++debug_counter >= 50) {  // Every 0.5 seconds @ 100Hz
    debug_counter = 0;
    
    DEBUG_SERIAL.print("AHRS: R:");
    DEBUG_SERIAL.print(ahrs_roll, 1);
    DEBUG_SERIAL.print(" P:");
    DEBUG_SERIAL.print(ahrs_pitch, 1);
    DEBUG_SERIAL.print(" Y:");
    DEBUG_SERIAL.print(ahrs_yaw, 1);
    
    DEBUG_SERIAL.print(" | GR:");
    DEBUG_SERIAL.print(gyro_roll_rate, 1);
    DEBUG_SERIAL.print(" GP:");
    DEBUG_SERIAL.print(gyro_pitch_rate, 1);
    DEBUG_SERIAL.print(" GY:");
    DEBUG_SERIAL.print(gyro_yaw_rate, 1);
    
    DEBUG_SERIAL.print(" | PID: R:");
    DEBUG_SERIAL.print(pid_roll.output, 1);
    DEBUG_SERIAL.print(" P:");
    DEBUG_SERIAL.print(pid_pitch.output, 1);
    DEBUG_SERIAL.print(" Y:");
    DEBUG_SERIAL.print(pid_yaw.output, 1);
    
    DEBUG_SERIAL.println();
}
```

Expected output when stationary:
```
AHRS: R:0.2 P:-0.5 Y:45.3 | GR:0.3 GP:-0.2 GY:0.1 | PID: R:0.0 P:0.0 Y:0.0
```

Tilt right by hand:
```
AHRS: R:15.3 P:-0.5 Y:45.3 | GR:45.2 GP:-0.3 GY:0.1 | PID: R:18.4 P:0.0 Y:0.0
```

---

## The Harsh Reality

**If these 5 tests fail, ESC calibration won't help.**

You'll just have:
- Wrong control + miscalibrated ESCs
- Twice the problems
- No clear path to fix

**If these 5 tests pass, ESC calibration will fix the remaining issues.**

You'll have:
- Correct control + calibrated ESCs
- Clear cause and effect
- Predictable behavior

---

## Next Steps (In Order)

1. **Build and upload** current firmware
2. **Run all 5 tests** (15 minutes, props off)
3. **Document results** (pass/fail for each)
4. **Fix any failures** before touching ESCs
5. **Only then**: ESC calibration utility

**Do not skip this.**

ESCs are easy to recalibrate.  
Wrong PID signs will crash your drone.

---

*Checklist created: 2025-12-13*  
*Purpose: Verify control system before hardware changes*  
*Next: Complete tests, document results*
