# SpoolTool Cascade Control Loop - Technical Reference

**Version:** Phase B (Deficit-Based Torque-Following)
**Last Updated:** 2026-01-17
**Status:** Implementation Complete, Pending Validation

---

## Overview

SpoolTool uses a **cascade control architecture** with two nested feedback loops:

1. **Outer Loop (Torque-Following):** Slow loop that calculates boost target based on torque deficit
2. **Inner Loop (Boost Regulation):** Fast loop that controls PWM duty to achieve boost target

This architecture **separates time scales** and provides **robust disturbance rejection**:
- Outer loop handles slow dynamics (ECU torque control: ~50-90ms initial response, ~200-250ms full convergence)
- Inner loop handles fast dynamics (pneumatics: ~75ms lag, turbo spool: ~300ms lag)
- Safety mechanisms operate at inner loop rate (100 Hz) for fast fault response

**Note:** ECU torque lag measured from throttle blip in torquestream logs (idle conditions, no load). Under boost and load, response may be slower.

---

## System Architecture Diagram

```
                         OUTER LOOP (10-30 Hz, Torque Domain)
    ┌────────────────────────────────────────────────────────────────────┐
    │                                                                    │
    │   UDS Data (ECU)                                                   │
    │   ┌──────────────────┐               ┌──────────────────┐          │
    │   │ Desired Torque   │──────────────>│ Torque Deficit   │          │
    │   │ (Driver Request) │               │   Calculation    │          │
    │   └──────────────────┘               └────────┬─────────┘          │
    │                                               │                    │
    │   ┌──────────────────┐                        │                    │
    │   │ Actual Torque    │────────────────────────┘                    │
    │   │ (Engine Output)  │                                             │
    │   └──────────────────┘              Deficit > Deadband?            │
    │                                            │                       │
    │                                         ┌──┴──┐                    │
    │                                         │ YES │                    │
    │                                         └──┬──┘                    │
    │                                            │                       │
    │   ┌──────────────────┐              ┌──────▼───────┐               │
    │   │   RPM (UDS)      │─────────────>│ Feed-Forward │               │
    │   │                  │              │ Gain Lookup  │               │
    │   └──────────────────┘              └──────┬───────┘               │
    │                                            │                       │
    │                                   Boost_FF = Deficit / Gain        │
    │                                            │                       │
    │                                   ┌────────▼────────┐              │
    │                                   │  PI Correction  │              │
    │                                   │  (trim on error)│              │
    │                                   └────────┬────────┘              │
    │                                            │                       │
    │                                     Boost_Target = FF + PI         │
    │                                            │                       │
    └────────────────────────────────────────────┼───────────────────────┘
                                                 │
                                                 ▼
                         INNER LOOP (100 Hz, Pressure Domain)
    ┌────────────────────────────────────────────────────────────────────┐
    │                                                                    │
    │   ┌──────────────────┐               ┌──────────────────┐          │
    │   │  Boost Target    │──────────────>│   Boost Error    │          │
    │   │  (from outer)    │               │   Calculation    │          │
    │   └──────────────────┘               └────────┬─────────┘          │
    │                                               │                    │
    │   ┌──────────────────┐                        │                    │
    │   │  Boost Actual    │────────────────────────┘                    │
    │   │  (MAP sensor)    │                                             │
    │   └──────────────────┘                                             │
    │                                                                    │
    │                                   ┌────────────────┐               │
    │                                   │   Inner PID    │               │
    │                                   │ (error → PSI)  │               │
    │                                   └────────┬───────┘               │
    │                                            │                       │
    │                                   Boost_Command (PSI)              │
    │                                            │                       │
    │   ┌──────────────────┐               ┌─────▼────────┐              │
    │   │ Regulator Pressure│─────────────>│  Physics     │              │
    │   │ (PA1 sensor)     │               │  Model       │              │
    │   └──────────────────┘               └──────┬───────┘              │
    │                                            │                       │
    │                                    Duty = f(Boost_Cmd, Reg, Spring)│
    │                                            │                       │
    │                                   ┌────────▼────────┐              │
    │                                   │ Slew Limiter    │              │
    │                                   │ (asymmetric)    │              │
    │                                   └────────┬────────┘              │
    │                                            │                       │
    │                                   ┌────────▼────────┐              │
    │                                   │ Safety Clamps   │              │
    │                                   │ (duty limits)   │              │
    │                                   └────────┬────────┘              │
    │                                            │                       │
    │                                         PWM Duty                   │
    │                                            │                       │
    └────────────────────────────────────────────┼───────────────────────┘
                                                 │
                                                 ▼
                                    ┌────────────────────┐
                                    │  MAC Solenoid      │
                                    │  (4-port valve)    │
                                    └─────────┬──────────┘
                                              │
                                    Dome Pressures (Ptop, Pbot)
                                              │
                                              ▼
                                    ┌────────────────────┐
                                    │  Wastegate         │
                                    │  Position          │
                                    └─────────┬──────────┘
                                              │
                                              ▼
                                    ┌────────────────────┐
                                    │  Turbo Boost       │
                                    │  (feeds back to    │
                                    │   MAP sensor)      │
                                    └────────────────────┘
```

---

## Outer Loop: Torque-Following Control

**Purpose:** Calculate how much boost is needed to close the torque deficit.

**Update Rate:** 10-30 Hz (downsampled from 100 Hz UDS data)

**Why Downsample?**
- UDS data arrives at ~100 Hz (validated in torquestream logs)
- Outer loop doesn't need to run that fast - plant dynamics are slower
- Running at 20 Hz (50ms period) is sufficient for ~50-90ms ECU response lag
- Reduces computational load and avoids chasing high-frequency noise
- Separation of time scales: inner loop (100 Hz) handles fast dynamics, outer loop (20 Hz) handles slow setpoint changes

**Control Law:** Deficit-based feed-forward + PI correction

### Step 1: Calculate Torque Deficit

```c
float torque_error = desired_torque_lb_ft - actual_torque_lb_ft;
float torque_deficit = 0.0f;

if (torque_error > TORQUE_DEADBAND_LB_FT) {
    torque_deficit = torque_error - TORQUE_DEADBAND_LB_FT;
}
// else: deficit stays 0.0 (stay naturally aspirated)
```

**Key Points:**

- **Deadband (10 lb-ft):** Prevents chasing measurement noise and small transients
- **Deficit = 0 when error < deadband:** This is the "stay NA when possible" logic
- **Example:**
  - Desired = 250 lb-ft, Actual = 245 lb-ft → Error = 5 lb-ft → Deficit = 0 (stay NA)
  - Desired = 250 lb-ft, Actual = 230 lb-ft → Error = 20 lb-ft → Deficit = 10 lb-ft (boost!)

### Step 2: Feed-Forward Calculation

```c
// Lookup gain from RPM-indexed table
float ff_gain = LookupFFGain(rpm);  // Returns lb-ft per PSI

float boost_ff = 0.0f;
if (torque_deficit > 0.0f && ff_gain > 0.1f) {
    boost_ff = torque_deficit / ff_gain;
}
```

**Feed-Forward Gain Table:**

- **RPM Bins:** 1000, 1500, 2000, ..., 7000 (500 RPM steps, 13 bins total)
- **Phase B Baseline:** All bins initialized to **30.0 lb-ft/psi**
- **Linear interpolation** between bins for smooth response
- **Phase C Learning:** Bins will be tuned empirically from logged data

**Why Constant Gain Works for Phase B (MAF-Based System):**

**ASSUMPTION:** MAF-based engine management provides relatively linear torque-to-boost relationship.

**Reasoning:**
- More boost → higher air density → MAF reads higher airflow (direct measurement)
- ECU uses MAF reading for fueling decisions (not MAP/speed-density)
- MAF table was tuned for boost during previous engine work
- At constant RPM/throttle, boost → airflow → torque relationship is reasonably predictable

**CAVEATS - This assumption breaks down when:**
- RPM changes significantly (different VE, different exhaust energy available)
- AFR varies (rich/lean affects torque per unit airflow)
- Spark timing changes (ECU retards timing under knock/high load)
- VCT position changes (cam timing affects VE and torque production)
- Intercooler heat soak (IAT rises, air density drops, torque falls)

**Why RPM-indexed table exists:**
- Handles primary nonlinearity: turbo efficiency and VE vary with RPM
- Phase C will tune gains empirically from logged data
- If constant gain (30 lb-ft/psi) proves inadequate, table provides 13 tuning points

**Phase B Strategy:**
- Start with constant gain (simple, conservative)
- Monitor for systematic error patterns during testing
- If outer loop PI correction is consistently large → gain is wrong
- Tune table empirically in Phase C based on actual performance

**Aggression Mapping (Driver Feel):**
The **aggression** setting should primarily control how hard the controller chases torque deficit:

- **Deadband width:** Wider deadband = less intervention (low aggression). Narrower = more eager boost.
- **Mid-band slew rate:** Slower boost ramp through mid-range for low aggression, faster for high aggression.

**High aggression:** narrow deadband + faster mid-band slew = “balls-to-the-walls” response.  
**Low aggression:** wide deadband + slower mid-band slew = smoother, safer assist.

**Physical Interpretation:**

- If deficit = 60 lb-ft and gain = 30 lb-ft/psi → **need 2.0 PSI boost**
- This is the **inverse model:** We know the deficit, we calculate the boost needed
- **Assumes linear relationship** - validated for current tune, may need refinement

### Step 3: PI Correction

```c
float pi_trim = 0.0f;

if (torque_deficit > 0.0f) {
    // Run PI on deficit
    pi_trim = PID_Update(&outer_pid,
                         torque_deficit,  // Setpoint (want to eliminate deficit)
                         0.0f);           // Measurement (error = deficit)
} else {
    // No deficit - reset integrator to prevent windup
    PID_Reset(&outer_pid);
    pi_trim = 0.0f;
}
```

**Critical Anti-Windup Logic:**

- **Only integrate when deficit > 0**
- If we allowed integration during NA operation:
  - Small errors accumulate in integrator
  - When deficit finally appears, integrator already wound up
  - Results in overshoot and oscillation around NA/boost threshold
- **Reset when deficit = 0** ensures clean transition

**PI Gains (Phase B):**

```c
#define OUTER_PID_KP    0.01f   // Proportional
#define OUTER_PID_KI    0.001f  // Integral
#define OUTER_PID_KD    0.0f    // Derivative (not used)
#define OUTER_PID_I_MAX 2.0f    // Integral windup limit (±2 PSI)
```

- **Low gains:** Outer loop is intentionally slow
- **Purpose:** Handle steady-state bias and model mismatch
- **Feed-forward does heavy lifting, PI just trims**

### Step 4: Combine and Clamp

```c
float boost_target = boost_ff + pi_trim;

// Clamp to safety limits
if (boost_target < 0.0f) boost_target = 0.0f;
if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;

// Send to inner loop
g_control_state.boost_target_psi = boost_target;
```

**Safety Limits:**

- **MAX_BOOST_PSI = 5.0 PSI** (Phase B conservative limit)
- **Production: 7.0 PSI** (after validation)
- Inner loop will further clamp based on dynamic duty limits

---

## Inner Loop: Boost Regulation

**Purpose:** Command PWM duty to achieve boost target from outer loop.

**Update Rate:** 100 Hz (fixed, fast loop)

**Control Law:** PID in pressure domain + physics-based duty conversion

### Step 1: PID Control (Pressure → Pressure)

```c
float boost_error = boost_target_psi - boost_actual_psi;

int32_t boost_command_q16 = PID_Update(
    &inner_pid,
    FLOAT_TO_Q16(boost_target_psi),   // Setpoint
    FLOAT_TO_Q16(boost_actual_psi));  // Measurement

float boost_command_psi = Q16_TO_FLOAT(boost_command_q16);
```

**PID operates in PRESSURE DOMAIN:**

- Input: Boost error (PSI)
- Output: Commanded wastegate cracking pressure (PSI)
- **NOT** directly outputting duty cycle

**Inner PID Gains (Phase A baseline):**

```c
#define INNER_PID_KP    1.0f    // Proportional
#define INNER_PID_KI    0.5f    // Integral
#define INNER_PID_KD    0.0f    // Derivative (start without, add if needed)
#define INNER_PID_I_MAX 2.0f    // Integral windup limit (±2 PSI)
```

- **Moderate gains:** Balance response time vs overshoot
- **Will be tuned empirically** during Phase A bench testing

### Step 2: Physics-Based Duty Conversion

**This is the secret sauce that makes the controller regulator-invariant.**

```c
float BoostToDuty(float commanded_cracking_psi,
                  float regulator_psi,
                  float spring_psi) {
    // Physics model for 4-port proportional solenoid
    // Boost_cracking = Spring + Reg × (2×Duty - 1)
    //
    // Solving for Duty:
    // Duty = (Boost_cracking - Spring + Reg) / (2 × Reg)

    float duty = (commanded_cracking_psi - spring_psi + regulator_psi)
                 / (2.0f * regulator_psi);

    return duty;  // NOT clamped here - happens later
}
```

**Derivation of Formula:**

For a 4-port proportional solenoid with equal-area wastegate diaphragm:

```
Ptop = Duty × Regulator          (top dome pressure)
Pbot = (1 - Duty) × Regulator    (bottom dome pressure)
ΔP_dome = Ptop - Pbot = Regulator × (2×Duty - 1)

Wastegate cracking pressure:
Boost_cracking = Spring + ΔP_dome
Boost_cracking = Spring + Regulator × (2×Duty - 1)

Solve for Duty:
Regulator × (2×Duty - 1) = Boost_cracking - Spring
2×Duty - 1 = (Boost_cracking - Spring) / Regulator
2×Duty = (Boost_cracking - Spring) / Regulator + 1
Duty = [(Boost_cracking - Spring) / Regulator + 1] / 2
Duty = (Boost_cracking - Spring + Regulator) / (2 × Regulator)
```

**Example Calculation:**

```
Commanded cracking pressure: 7.0 PSI (from PID)
Regulator pressure: 10.0 PSI (measured via PA1)
Spring force: 5.0 PSI (constant)

Duty = (7.0 - 5.0 + 10.0) / (2 × 10.0)
     = 12.0 / 20.0
     = 0.60 = 60%
```

**Why This Matters:**

- If regulator sags to 9.0 PSI, formula automatically adjusts duty
- **Same PID gains work regardless of regulator pressure**
- Feed-forward learning operates in pressure domain, not duty domain
- **This is structural requirement for robust control**

### Step 3: Slew Rate Limiting

```c
float ApplySlewLimit(float commanded, float current, float dt_sec) {
    float delta = commanded - current;

    if (delta > 0.0f) {
        // INCREASING duty (building boost) - SLOWER
        float max_step = SLEW_RATE_INCREASE * dt_sec;
        if (delta > max_step) {
            return current + max_step;
        }
    } else if (delta < 0.0f) {
        // DECREASING duty (dumping boost) - FASTER
        float max_step = SLEW_RATE_DECREASE * dt_sec;
        if (-delta > max_step) {
            return current - max_step;
        }
    }

    return commanded;  // Within slew limit
}
```

**Asymmetric Rates:**

```c
#define SLEW_RATE_INCREASE  2.0f   // 200%/sec (0% → 100% in 500ms)
#define SLEW_RATE_DECREASE  5.0f   // 500%/sec (100% → 0% in 200ms)
```

**Why Asymmetric:**

- **"Open wastegates NOW"** is safer than **"close wastegates now"**
- Fast boost dump enables rapid fault response (overboost recovery)
- Slow boost build prevents overshoot in high-gain knife-edge region

**Knife-Edge Physics:**

The 4-port valve has a **sensitive operating point**:

```
Duty < 50%: Pbot > Ptop → Negative ΔP → Helps gate OPEN
Duty = 50%: Ptop = Pbot = 5 PSI → ΔP = 0 → Spring only (5 PSI)
Duty > 50%: Ptop > Pbot → Positive ΔP → Helps gate CLOSE

For 7 PSI target: Need ~60% duty
For 5 PSI target: Need ~50% duty

Only 10% duty margin = HIGH GAIN region
```

Without slew limiting, rapid changes through this region cause guaranteed overshoot.

### Step 4: Safety Clamping

```c
// Dynamic duty limit (regulator-invariant)
float max_safe_boost = OVERBOOST_THRESHOLD_PSI - SAFETY_MARGIN_PSI;
float dynamic_duty_limit = BoostToDuty(max_safe_boost,
                                       regulator_psi,
                                       spring_psi);

// Apply limits
if (duty < 0.0f) duty = 0.0f;
if (duty > dynamic_duty_limit) duty = dynamic_duty_limit;
if (duty > g_max_duty_cycle) duty = g_max_duty_cycle;  // User tuning limit
```

**Dynamic Duty Limiting:**

- **Prevents PID saturation at unsafe boost levels**
- Adapts to regulator pressure variation
- Even if PID saturates, physical ceiling prevents overboost
- **This is structural requirement**, not optional safety

**Phase B Limits:**

```c
OVERBOOST_THRESHOLD_PSI = 7.0f
SAFETY_MARGIN_PSI = 0.5f
→ max_safe_boost = 6.5 PSI

At 10 PSI regulator:
dynamic_duty_limit = (6.5 - 5.0 + 10.0) / 20.0 = 0.575 = 57.5%
```

### Step 5: Output PWM

```c
g_control_state.duty_cycle = duty;
HAL_SetPWM(BOOST_SOLENOID_PWM_PIN, duty);
```

**PWM Frequency:** 30 Hz (optimal for MAC 4-port solenoids)

---

## Overboost Recovery State Machine

**Purpose:** Automatic fault recovery for transient overboost events.

**Not a critical fault** - the system can safely recover without manual intervention.

### State Machine Logic

```c
// Check for overboost condition
if (boost_actual >= OVERBOOST_THRESHOLD_PSI &&
    mode != CONTROL_MODE_OVERBOOST_RECOVERY) {

    // ENTER RECOVERY MODE
    mode_before_recovery = current_mode;  // Save mode to return to
    mode = CONTROL_MODE_OVERBOOST_RECOVERY;

    // Log event
    overboost_event_count++;
    last_overboost_time = GetMillis();
    peak_boost_during_event = boost_actual;

    // Reset PIDs
    PID_Reset(&inner_pid);
    PID_Reset(&outer_pid);
}

// While in recovery mode
if (mode == CONTROL_MODE_OVERBOOST_RECOVERY) {
    // Track peak boost
    if (boost_actual > peak_boost_during_event) {
        peak_boost_during_event = boost_actual;
    }

    // Check for recovery condition (hysteresis)
    if (boost_actual < OVERBOOST_RECOVERY_PSI) {
        // RECOVERED - return to previous mode
        mode = mode_before_recovery;
    } else {
        // Still recovering - dump boost
        duty_cycle = 0.0f;
        HAL_SetPWM(PWM_PIN, 0.0f);
        return;  // Don't run control loops
    }
}
```

### Recovery Thresholds (Phase B)

```c
OVERBOOST_THRESHOLD_PSI = 7.0f        // Enter recovery
OVERBOOST_RECOVERY_PSI = 2.5f         // Exit recovery (MAX_BOOST × 0.5)
```

**Hysteresis:** 4.5 PSI gap prevents oscillation at threshold

### Recovery Sequence

1. **Detect:** Boost ≥ 7.0 PSI
2. **Enter Recovery:**
   - Save current mode (BOOST_ONLY or CASCADE)
   - Switch to OVERBOOST_RECOVERY mode
   - Reset both PID controllers (clear integrators)
   - Log event (count, timestamp, peak boost)
3. **During Recovery:**
   - Force duty = 0% (full wastegate dump)
   - Track peak boost during event
   - Monitor boost pressure
4. **Exit Recovery:**
   - Wait until boost < 2.5 PSI
   - Return to saved mode (BOOST_ONLY or CASCADE)
   - Resume normal control

### Why Not a Critical Fault?

- **Transient overshoot is expected** during aggressive maneuvers
- Recovery is **automatic and fast** (~0.5-1.0 seconds)
- System returns to normal operation without user intervention
- **True overboost fault (9+ PSI)** would be caught by Safety system as critical

---

## Safety Mechanisms

Multiple layers of defense ensure safe operation:

### 1. Data Staleness Detection

```c
// Check torque data age
if (age_ms > TORQUE_STALENESS_MS) {  // 150ms threshold
    // UDS link down - ENTER SAFE MODE
    boost_target_psi = 0.0f;
    mode = CONTROL_MODE_OFF;
    PID_Reset(&outer_pid);
    return;
}
```

**Action:** Dump boost, disable cascade control, stay in safe mode until fresh data arrives.

### 2. Sensor Validation

- **Plausibility checks:** Range validation on all sensors (Safety.c)
- **Stuck sensor detection:** No change for > 5 seconds → fault
- **Cross-sensor validation:** MAP vs dome pressure consistency check

**Action:** Force duty = 0%, enter fault state, require manual reset.

### 3. Dynamic Duty Limiting

```c
float CalculateMaxSafeDuty(float regulator_psi) {
    float max_safe_boost = OVERBOOST_THRESHOLD - SAFETY_MARGIN;
    float duty_max = BoostToDuty(max_safe_boost, regulator_psi, spring_psi);

    // Clamp to hardware limits
    duty_max = clamp(duty_max, MIN_DUTY_ACTIVE, MAX_DUTY_ABSOLUTE);
    return duty_max;
}
```

**Why Structural Requirement:**

- Prevents PID saturation far above knife-edge
- Only way to guarantee safe ΔPdome even if PID saturates
- **Without this: runaway boost is inevitable** in proportional valve architecture

### 4. Watchdog Timer

- **Independent hardware watchdog:** 50ms timeout
- **Pet every inner loop iteration:** Proves control loop is running
- **Watchdog timeout → MCU reset → duty = 0%** (fail-safe)

### 5. Overboost Recovery

- See state machine section above
- Automatic recovery for transient events
- Logged for post-analysis

---

## Control Loop Timing

### Inner Loop (100 Hz, 10ms period)

```c
void MainLoop(void) {
    uint32_t last_inner = 0;

    while (1) {
        uint32_t now = HAL_GetMillis();

        // Inner loop @ 100 Hz
        if (now - last_inner >= 10) {  // 10ms
            last_inner = now;
            BoostControl_UpdateInner();  // Read sensors, run PID, output PWM
            Safety_PetWatchdog();
        }

        // ... outer loop, telemetry, etc.
    }
}
```

**Inner Loop Tasks:**

1. Read sensors (MAP, regulator, dome pressures)
2. Check for overboost condition
3. Run inner PID (if not in recovery)
4. Convert boost command to duty
5. Apply slew limiting
6. Apply safety clamps
7. Output PWM
8. Pet watchdog

**Critical timing:** Must complete in < 10ms to maintain 100 Hz rate.

### Outer Loop (10-30 Hz, asynchronous)

```c
void UDS_DataCallback(TorqueData_t *torque) {
    // Called when new UDS data arrives (~100 Hz actual rate)
    // But we only update outer loop at 10-30 Hz

    static uint32_t last_outer = 0;
    uint32_t now = HAL_GetMillis();

    if (now - last_outer >= 50) {  // 20 Hz = 50ms
        last_outer = now;
        BoostControl_UpdateOuter(torque);  // Calculate boost target
    }
}
```

**Outer Loop Tasks:**

1. Validate torque data (valid flag, staleness check)
2. Calculate torque deficit with deadband
3. Lookup feed-forward gain (RPM-indexed)
4. Calculate feed-forward boost
5. Run outer PI correction
6. Combine FF + PI
7. Clamp to safety limits
8. Update boost target for inner loop

**Timing flexibility:** Can vary 10-30 Hz depending on UDS data arrival rate.

---

## Data Flow Summary

```
ECU (Ford PCM)
    │
    │ UDS over CAN (0x7E0 → 0x242)
    │ ~100 Hz actual rate
    │
    ▼
┌─────────────────────────┐
│ UDS Protocol Layer      │  Receives: RPM, Desired Torque, Actual Torque
│ (canbus.c, uds.c)       │  Validates: Age, format, sequence
└────────┬────────────────┘
         │
         │ TorqueData_t struct
         │ { requested_lb_ft, actual_lb_ft, timestamp, valid }
         │
         ▼
┌─────────────────────────┐
│ Outer Loop (20 Hz)      │  Calculates: boost_target_psi
│ BoostControl_UpdateOuter│  Uses: Deficit-based FF + PI
└────────┬────────────────┘
         │
         │ boost_target_psi
         │
         ▼
┌─────────────────────────┐
│ Inner Loop (100 Hz)     │  Reads: MAP sensor (PA0)
│ BoostControl_UpdateInner│        Regulator (PA1)
│                         │  Calculates: duty_cycle
│                         │  Uses: PID + physics model
│                         │        + slew limiter
│                         │        + safety clamps
└────────┬────────────────┘
         │
         │ PWM duty_cycle (0.0-1.0)
         │
         ▼
┌─────────────────────────┐
│ PWM Hardware (PA6)      │  Output: 30 Hz PWM signal
│ HAL_SetPWM()            │  Drives: MAC 4-port solenoid
└────────┬────────────────┘
         │
         │ Electrical signal
         │
         ▼
┌─────────────────────────┐
│ MAC Solenoid            │  Proportions: 10 PSI regulated air
│ 4-port valve            │  Outputs: Ptop, Pbot to wastegate
└────────┬────────────────┘
         │
         │ Pneumatic pressure
         │
         ▼
┌─────────────────────────┐
│ Wastegate Actuator      │  Position: Function of ΔP and spring
│ CompGate 40 (5 PSI)     │  Opens: When boost > cracking pressure
└────────┬────────────────┘
         │
         │ Exhaust bypass
         │
         ▼
┌─────────────────────────┐
│ Turbocharger            │  Spools: Based on exhaust energy
│ Twin-turbo setup        │  Produces: Boost pressure
└────────┬────────────────┘
         │
         │ Compressed air
         │
         ▼
┌─────────────────────────┐
│ Intake Manifold         │  Pressure: Measured by MAP sensor (PA0)
│ (MAP sensor)            │  ──────> Feeds back to inner loop
└─────────────────────────┘
```

---

## Key Equations Reference

### Outer Loop

**Torque Deficit:**
```
deficit = max(0, desired_torque - actual_torque - deadband)
```

**Feed-Forward:**
```
boost_ff = deficit / gain_table[rpm]
```

**PI Correction:**
```
pi_trim = Kp × deficit + Ki × ∫deficit dt
```
(Only when deficit > 0)

**Boost Target:**
```
boost_target = clamp(boost_ff + pi_trim, 0, MAX_BOOST)
```

### Inner Loop

**Boost Error:**
```
error = boost_target - boost_actual
```

**PID:**
```
boost_command = Kp × error + Ki × ∫error dt + Kd × d(error)/dt
```

**Duty Conversion:**
```
duty = (boost_command - spring + regulator) / (2 × regulator)
```

**Slew Limiting:**
```
if (Δduty > 0): duty_limited = duty_prev + min(Δduty, rate_inc × dt)
if (Δduty < 0): duty_limited = duty_prev + max(Δduty, -rate_dec × dt)
```

**Safety Clamp:**
```
duty_final = clamp(duty_limited, 0, min(dynamic_limit, user_limit))
```

### Physics Model

**4-Port Solenoid:**
```
Ptop = duty × Pregulator
Pbot = (1 - duty) × Pregulator
ΔPdome = Ptop - Pbot = Pregulator × (2×duty - 1)
```

**Wastegate Cracking Pressure:**
```
Pcracking = Pspring + ΔPdome
```

**Boost Production:**
```
If Pboost < Pcracking: wastegate closed, boost builds
If Pboost > Pcracking: wastegate opens, boost limited
```

---

## Phase B Parameters Summary

```c
// Safety Limits (Conservative for initial testing)
MAX_BOOST_PSI = 5.0f              // Operational ceiling
OVERBOOST_THRESHOLD_PSI = 7.0f    // Emergency recovery trigger
OVERBOOST_RECOVERY_PSI = 2.5f     // Recovery exit (hysteresis)

// Torque-Following
TORQUE_DEADBAND_LB_FT = 10.0f     // Stay NA below this deficit
FF_TABLE_INITIAL_GAIN = 30.0f     // lb-ft per PSI (all RPM bins)
TORQUE_STALENESS_MS = 150         // Max age for UDS data

// Inner PID
INNER_PID_KP = 1.0f
INNER_PID_KI = 0.5f
INNER_PID_KD = 0.0f
INNER_PID_I_MAX = 2.0f            // PSI

// Outer PID
OUTER_PID_KP = 0.01f
OUTER_PID_KI = 0.001f
OUTER_PID_KD = 0.0f
OUTER_PID_I_MAX = 2.0f            // PSI

// Slew Rates
SLEW_RATE_INCREASE = 2.0f         // 200%/sec (slow boost build)
SLEW_RATE_DECREASE = 5.0f         // 500%/sec (fast boost dump)

// Loop Rates
INNER_LOOP_RATE_HZ = 100          // 10ms period
OUTER_LOOP_RATE_HZ = 20           // 50ms period (nominal)

// Physics Constants
WASTEGATE_SPRING_PSI = 5.0f       // CompGate 40 spring
REGULATOR_NOMINAL_PSI = 10.0f     // Pneumatic supply
```

---

## Validation Checklist

Before deploying controller to car:

- [ ] **Simulator validation:** All test scenarios pass (see tools/simulator/README.md)
  - [ ] Stable convergence (no oscillation)
  - [ ] Torque-following logic works (stays NA when deficit < deadband)
  - [ ] Overboost recovery works (dumps boost, recovers smoothly)
  - [ ] Reasonable transient response (< 15% overshoot)

- [ ] **Bench testing:** Hardware validation without engine
  - [ ] PWM output verified (30 Hz, correct duty range)
  - [ ] Sensor readings valid (MAP, regulator, dome pressures)
  - [ ] Overboost recovery triggers at correct threshold
  - [ ] Staleness detection works (disconnect UDS → safe mode)

- [ ] **Phase A validation:** Inner loop only (BOOST_ONLY mode)
  - [ ] Set fixed boost target (e.g., 3 PSI)
  - [ ] Verify stable regulation ± 0.2 PSI
  - [ ] No oscillation or hunting
  - [ ] PID gains tuned empirically

- [ ] **Phase B validation:** Full cascade (CASCADE mode)
  - [ ] Enable torque-following
  - [ ] Verify stays NA during cruise
  - [ ] Verify boosts during WOT
  - [ ] Monitor for stability, log all events

- [ ] **Gradual tuning:** Increase limits conservatively
  - [ ] Start: 5.0 PSI max, 7.0 PSI overboost
  - [ ] Step up 0.5 PSI at a time after validation
  - [ ] Target: 7.0 PSI max, 9.0 PSI overboost (production)

---

## Document Version History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2026-01-17 | Initial Phase B documentation |

---

## References

- **Design Document:** `/docs/DESIGN.md` (high-level architecture)
- **Hardware Specification:** `/docs/HARDWARE.md` (sensor pinout, wiring)
- **UDS Protocol:** `/docs/ford_torque_did.md` (Ford ECU communication)
- **Blockers:** `/BLOCKERS.md` (validation status, pending items)
- **Simulator:** `/tools/simulator/README.md` (testing before car deployment)
- **Source Code:** `/src/control/BoostControl.c` (implementation)

---

**This document is the source of truth for cascade control loop operation.**
