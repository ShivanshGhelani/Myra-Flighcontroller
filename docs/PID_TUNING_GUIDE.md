# PID Tuning Quick Reference

## 🎯 Quick Start PID Tuning Guide

### Current Gains (Starting Point)
```cpp
// ROLL & PITCH
Kp = 1.5    Ki = 0.05    Kd = 0.8

// YAW
Kp = 2.0    Ki = 0.1     Kd = 0.5
```

## 🔧 Tuning Process (5 Minutes)

### Step 1: Test Proportional (Kp)
**What it does**: Immediate response to error

**Test**: Tilt drone manually, watch it try to level

**Signs**:
- ✅ **Good**: Returns to level smoothly
- ⚠️ **Too Low**: Slow response, feels sluggish
- ❌ **Too High**: Fast oscillations (vibrations)

**Action**: 
- If oscillates → **Reduce Kp by 0.3** (try 1.2)
- If sluggish → **Increase Kp by 0.3** (try 1.8)

### Step 2: Add Derivative (Kd)
**What it does**: Dampens oscillations, predicts future error

**Test**: Quick tilt and release

**Signs**:
- ✅ **Good**: Smooth return, no overshoot
- ⚠️ **Too Low**: Overshoots center, bounces
- ❌ **Too High**: Feels "locked", doesn't move smoothly

**Action**:
- If overshoots → **Increase Kd by 0.2** (try 1.0)
- If locked → **Reduce Kd by 0.2** (try 0.6)

### Step 3: Fine-tune Integral (Ki)
**What it does**: Eliminates steady-state error (drift)

**Test**: Hover and watch if drone drifts slowly

**Signs**:
- ✅ **Good**: Holds position with no drift
- ⚠️ **Too Low**: Slowly drifts off angle
- ❌ **Too High**: Slow wobble (2-5 second period)

**Action**:
- If drifts → **Increase Ki by 0.02** (try 0.07)
- If slow wobble → **Reduce Ki by 0.02** (try 0.03)

## 🚁 Symptoms & Solutions

| Problem | Likely Cause | Solution |
|---------|--------------|----------|
| High-frequency buzz/vibration | Kp too high | Reduce Kp by 20% |
| Slow wobble (1-5 sec) | Ki too high | Reduce Ki by 50% |
| Feels "locked up", won't move | Kd too high | Reduce Kd by 30% |
| Sluggish, slow to respond | Kp too low | Increase Kp by 20% |
| Overshoots and bounces back | Kd too low | Increase Kd by 25% |
| Drifts slowly over time | Ki too low | Increase Ki by 50% |
| Flips on takeoff | Wrong motor direction | Check motor rotation |

## 📊 Example Tuning Session

**Start**: Kp=1.5, Ki=0.05, Kd=0.8

### Iteration 1: Test
- Observation: Fast oscillation on roll axis
- Diagnosis: Kp too high
- Change: Reduce Kp from 1.5 → 1.2
- Result: Still oscillates slightly

### Iteration 2: Test
- Observation: Slight overshoot when releasing
- Diagnosis: Need more damping
- Change: Increase Kd from 0.8 → 1.0
- Result: Smooth! But slight drift

### Iteration 3: Test
- Observation: Slowly drifts left over 10 seconds
- Diagnosis: Ki too low
- Change: Increase Ki from 0.05 → 0.08
- Result: Perfect! No drift

**Final**: Kp=1.2, Ki=0.08, Kd=1.0 ✅

## 🎮 Tuning Different Axes

### Roll & Pitch (Tune Together)
- Use same gains (symmetric drone)
- Most important for stable flight
- Typical range: Kp 1.0-2.0, Ki 0.02-0.1, Kd 0.5-1.5

### Yaw (Tune Separately)
- Slower response than roll/pitch
- Can tolerate higher Kp
- Typical range: Kp 1.5-3.0, Ki 0.05-0.2, Kd 0.3-0.8

## ⚙️ Advanced: PID Limits

### Output Limits (Saturation)
```cpp
PID_ROLL_MAX    400   // Max correction (PWM units)
PID_PITCH_MAX   400
PID_YAW_MAX     200   // Yaw less aggressive
```

**When to change**:
- Motors reaching max/min → Reduce limits
- Not enough correction → Increase limits

### Integral Limits (Anti-Windup)
```cpp
PID_INTEGRAL_MAX 100   // Prevents integral runaway
```

**Signs of windup**:
- Drone "remembers" past tilt too long
- Overshoots heavily after strong input

## 🔬 Testing Methods

### Method 1: Bench Test (Props OFF)
1. Tilt drone by hand
2. Watch motor responses on serial monitor
3. All motors should change to counteract tilt
4. Safe, but less realistic

### Method 2: Tethered Test (Props ON)
1. Secure drone with ropes/bungees
2. Can lift off slightly
3. Feel real motor forces
4. Still safe from flyaways

### Method 3: Ground Effect Test
1. Very low hover (1-2 inches)
2. Easy to catch if unstable
3. Full dynamics active
4. Recommended for final tuning

### Method 4: Free Flight
1. Only after stable tethered tests!
2. Start with gentle inputs
3. Have kill switch ready
4. Wide open space

## 📝 Tuning Log Template

```
Date: _________  Flight #: ____

Current Gains:
  Roll:  Kp=___  Ki=___  Kd=___
  Pitch: Kp=___  Ki=___  Kd=___
  Yaw:   Kp=___  Ki=___  Kd=___

Test Conditions:
  Wind: ______
  Battery: ____ V
  Weight: ____ g

Observations:
  Roll:  ____________________________
  Pitch: ____________________________
  Yaw:   ____________________________

Changes Made:
  ____________________________________
  ____________________________________

Result: ☐ Better  ☐ Worse  ☐ Same

Next Test:
  ____________________________________
```

## 🚨 Safety Reminders

1. **REMOVE PROPS** for initial tests
2. **TEST OUTDOORS** - crashes happen
3. **LOWER THROTTLE** if oscillating
4. **HAVE KILL SWITCH** - arm switch or power
5. **ONE CHANGE AT A TIME** - systematic approach
6. **SAVE WORKING GAINS** - document them!

## 🎯 Target Feel

**Perfect Tune Feels Like**:
- Responds quickly but smoothly to stick
- Returns to level without overshoot
- Holds angle without drift
- No vibration or oscillation
- Slight resistance to external forces
- "Locked in" feeling when hovering

## 📞 Quick Help

**Drone won't arm?**
- Check RC Valid = YES
- Check AHRS updating
- Throttle at minimum?

**Motors spin differently?**
- Normal! PID is correcting
- Check if drone is level
- View motor outputs on monitor

**Can't stop oscillations?**
- Reduce ALL gains by 50%
- Start tuning from scratch
- Check for mechanical issues (loose props, damaged arms)

## 🔢 Math Behind PID

```cpp
error = setpoint - measured
P = Kp * error
I = Ki * Σ(error * dt)
D = Kd * (error - prev_error) / dt
output = P + I + D
```

**In English**:
- **P**: How far am I from target? Push harder!
- **I**: Have I been wrong for a while? Extra push!
- **D**: Am I approaching too fast? Slow down!

## 🎓 Learning Resources

- **PID Tuning**: Google "Ziegler-Nichols method"
- **Quadcopter Dynamics**: Look up "quadcopter control theory"
- **Real Examples**: Watch FPV drone PID tuning videos
- **Community**: Join RC drone forums (RCGroups, etc.)

---

**Remember**: Perfect PID tuning takes time and practice. Don't get discouraged! Every professional drone pilot went through the same process. 🚁

**Pro Tip**: Once you find good gains, write them down, save the code, and NEVER change them without documenting why!
