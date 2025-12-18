# Beginner PID Tuning Guide (Teensy Flight Controller)

This guide is written for your exact tuning variables:

- **Angle Loop (outer, Roll/Pitch):** `Kp`, `Ki` (optional)
- **Rate Loop (inner, Roll/Pitch):** `Kp`, `Ki`, `Kd`
- **Yaw Rate (inner):** `Kp`, `Ki`, `Kd`
- **Control Loop Timing:** `dt = 0.010` (100Hz)

Your current starting point:

- Angle (R/P): `Kp = 3.00`, `Ki = 0.000`
- Rate (R/P): `Kp = 0.180`, `Ki = 0.020`, `Kd = 0.0050`
- Yaw rate: `Kp = 0.150`, `Ki = 0.020`, `Kd = 0.0000`
- `dt = 0.010`

## Safety first (please do this)

1. **Props OFF for all first tests.** Remove props. No exceptions.
2. Use a **solid bench**, keep hands and wires away from motors.
3. **Arm switch OFF** while powering up.
4. If anything feels wrong in flight tests: **DISARM immediately**.

## How the loops work (simple)

- The **Angle loop** converts “I want to tilt X degrees” into a **desired rotation rate**.
- The **Rate loop** is the real stabilizer: it drives the motors to match the desired rotation rate using the gyro.

Rule of thumb:
- **Tune the Rate loop first** (it must be stable), then increase **Angle Kp** to get a crisp feel.

## How to change PID values (your ESP32 tuning UI)

1. Power both boards.
2. Connect phone/PC to the ESP32 Wi‑Fi AP.
3. Open `http://192.168.4.1`.
4. Press **Reload** (sync values from Teensy).
5. Change values and press **Apply/Update**.
6. **Save** only when **DISARMED** (the firmware refuses SD saves while armed).

## Before you tune: quick health checklist

- RC is detected and stable (no dropouts).
- AHRS is updating (attitude is live).
- Motors spin in the correct directions and mixing is correct.
- Frame is mechanically solid (loose screws = impossible tuning).

## Step-by-step tuning to get a stable hover

### Step 0 — Lock in `dt`

- Keep `dt = 0.010`.
- Don’t tune with a changing loop rate.

### Step 1 — Rate loop Roll/Pitch: find stable **Kp** (most important)

Goal: stop wobble, get clean response.

1. Set:
   - Rate R/P `Ki = 0.000` (temporary)
   - Rate R/P `Kd = 0.000` (temporary)
2. Start with Rate R/P `Kp = 0.12`.
3. Do a **short hover attempt** (very low altitude, ready to disarm), or if not safe yet: do quick “lift-lighten” tests.
4. Increase Rate R/P `Kp` in small steps:
   - **+0.02** each change (0.12 → 0.14 → 0.16 → …)

What you should see:
- **Too low Kp:** feels mushy, drifts, slow to stop.
- **Too high Kp:** fast oscillation / “buzzing” (especially on roll/pitch).

Stop when:
- You *just* start to see oscillation at hover, then reduce Kp slightly (about **10–15%**).

Example:
- If it oscillates at 0.22, go back to ~0.19–0.20.

### Step 2 — Add Rate **Kd** to remove bounce-back

Goal: stop the “springy” bounce after stick movement.

1. Keep the Kp from Step 1.
2. Increase Rate R/P `Kd` slowly:
   - Start `Kd = 0.0020`
   - Increase by **+0.0010** (0.002 → 0.003 → 0.004 …)

What you should see:
- **Too low Kd:** after a tilt, it overshoots and bounces once or twice.
- **Good Kd:** it stops cleanly.
- **Too high Kd:** noisy twitching, “grindy” sound, motors get hot.

If motors get hot quickly: reduce `Kd`.

### Step 3 — Add Rate **Ki** (only enough to stop slow drift)

Goal: remove slow drift from CG imbalance / slight sensor bias.

1. Start Rate R/P `Ki = 0.010`.
2. Increase in small steps:
   - **+0.005** (0.010 → 0.015 → 0.020)

What you should see:
- **Too low Ki:** slow drift you can’t trim out.
- **Too high Ki:** slow “wobble” or slowly growing oscillation, especially after throttle changes.

Keep Ki minimal. Many stable hovers use small Ki.

### Step 4 — Angle loop: set how “locked in” it feels (Angle Kp)

Goal: when you let go of the stick, it levels quickly but doesn’t wobble.

- Keep Angle `Ki = 0.000` for now.
- Start Angle `Kp = 2.0`.
- Increase by **+0.5** (2.0 → 2.5 → 3.0 → 3.5 …)

What you should see:
- **Too low Angle Kp:** it feels lazy, doesn’t hold angle firmly.
- **Too high Angle Kp:** it “snaps” and can excite oscillations (because it demands aggressive rates).

If raising Angle Kp causes oscillation, don’t keep raising it—your rate loop is either near the limit, or Angle Kp is simply too high for the frame/props.

### Step 5 — Yaw rate tuning (do last)

Yaw doesn’t affect hover stability as much as roll/pitch, so do it after hover is good.

1. Set yaw `Ki = 0.000` and yaw `Kd = 0.0000`.
2. Increase yaw `Kp` in steps:
   - +0.02 (0.10 → 0.12 → 0.14 → 0.16)

Then add yaw `Ki` small:
- Start 0.010, increase by +0.005 if yaw slowly drifts.

Yaw `Kd` is often left at 0.

## Quick “symptoms → fix” table

- **Fast oscillation/buzz at hover** → Reduce Rate R/P `Kp` (first), or reduce `Kd` if it’s high.
- **Bouncy stop after stick release** → Increase Rate R/P `Kd` a bit.
- **Slow drift you keep correcting** → Increase Rate R/P `Ki` a bit (small steps).
- **Lazy leveling** → Increase Angle `Kp`.
- **Motors hot / noisy twitching** → Reduce Rate `Kd`.

## A “good hover” checklist

You’re close to “perfect hover” when:
- It lifts smoothly without shaking.
- At mid-throttle it holds level with minimal stick input.
- Small stick bumps stop cleanly (no bounce).
- Motors are warm, not burning hot.

## Recommended tuning order (always)

1. Rate R/P `Kp`
2. Rate R/P `Kd`
3. Rate R/P `Ki`
4. Angle `Kp`
5. Yaw `Kp`, then small yaw `Ki`

## Saving your final tune

- Land.
- Disarm.
- Press **Save** in the ESP32 UI.

(If you try to save while armed, the firmware refuses it to protect flight stability.)
