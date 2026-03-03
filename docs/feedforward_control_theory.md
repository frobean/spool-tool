# SpoolTool Feedforward Controller - Technical Reference

**Version:** 2.0
**Last Updated:** 2026-02-01
**Status:** Design Complete

---

## Overview

SpoolTool uses a **calibration-based feedforward controller** that eliminates the need for PID tuning, avoids oscillation problems inherent in closed-loop turbo control, and works with any turbocharged engine after a simple calibration procedure.

### Design Philosophy

1. **Feedforward, not feedback** - Calculate duty from calibration tables, don't chase boost with PID
2. **Empirical calibration** - A few WOT pulls teach the system your engine's characteristics. No dyno, no spreadsheets.
3. **Predictive** - Set duty for where you're going, not where you are
4. **Slow adaptation** - Trim corrects for drift over time, but doesn't create control loops
5. **Universal** - Works with any engine/turbo combination after calibration
6. **Safe by design** - Layered protection with proportional response, hard cutoff only for true emergencies

### What "No Tuning" Means

This controller requires **calibration** (learning your engine's behavior) but not **tuning** (adjusting control parameters):

| Traditional Controller | This Controller |
|------------------------|-----------------|
| Adjust Kp, Ki, Kd | Not applicable |
| Iterate until stable | Works first time |
| Re-tune for conditions | Trim adapts automatically |
| Gains are magic numbers | Tables are measured physics |

The calibration captures real physics. The trim handles drift. There are no magic numbers to fiddle with.

### Why Not Closed-Loop?

Turbo systems have significant lag (300-500ms from duty change to boost change). Closed-loop control with this much lag forces a choice:

| Approach | Result |
|----------|--------|
| Aggressive gains | Overshoot, oscillation |
| Conservative gains | Slow response, watching taillights |

**Feedforward eliminates this tradeoff.** Duty output is immediate based on calibrated tables. The lag still exists, but the controller isn't fighting it - it's accounting for it.

---

## System Architecture

```
ECU (Ford PCM)
    │
    │ UDS over CAN
    │ Desired Torque, RPM
    │
    ▼
┌─────────────────────────────────────────────────────────────────┐
│                  FEEDFORWARD CONTROLLER                         │
│                                                                 │
│  ┌──────────────────┐                                           │
│  │ Desired Torque   │                                           │
│  │ (from ECU)       │                                           │
│  └────────┬─────────┘                                           │
│           │                                                     │
│           ▼                                                     │
│  ┌────────────────────────────────────────┐                     │
│  │ Find Target RPM                        │                     │
│  │ "At what RPM can this torque be made?" │                     │
│  │                                        │                     │
│  │ Scan baseline_torque[] + ceiling×tq/psi│                     │
│  │ until max_torque >= desired_torque     │                     │
│  └────────┬───────────────────────────────┘                     │
│           │                                                     │
│           │ target_rpm                                          │
│           ▼                                                     │
│  ┌────────────────────────────────────────┐                     │
│  │ Calculate Boost Needed                 │                     │
│  │                                        │                     │
│  │ shortfall = desired - baseline[target] │                     │
│  │ boost = shortfall / torque_per_psi     │                     │
│  │ boost = min(boost, CEILING)            │                     │
│  └────────┬───────────────────────────────┘                     │
│           │                                                     │
│           │ boost_target                                        │
│           ▼                                                     │
│  ┌────────────────────────────────────────┐                     │
│  │ Lookup Duty                            │                     │
│  │                                        │                     │
│  │ duty = duty_for_boost[target_rpm]      │                     │
│  │              [boost_target]            │                     │
│  └────────┬───────────────────────────────┘                     │
│           │                                                     │
│           │ duty (feedforward)                                  │
│           ▼                                                     │
│  ┌────────────────────────────────────────┐                     │
│  │ Safety Backstop                        │                     │
│  │                                        │                     │
│  │ if (boost_actual > CEILING) duty = 0   │                     │
│  └────────┬───────────────────────────────┘                     │
│           │                                                     │
│           │ duty (final)                                        │
│           │                                                     │
└───────────┼─────────────────────────────────────────────────────┘
            │
            ▼
       MAC Solenoid
```

---

## The Key Insight: Target RPM

The critical innovation is **setting duty for where you're going, not where you are**.

### The Problem with Current-RPM Control

At 2200 RPM, driver requests 520 lb-ft. Naive approach:
- Calculate boost needed for 520 lb-ft at 2200 RPM
- Look up duty for that boost at 2200 RPM
- Command high duty (60%+)

**But the turbo can't make that boost at 2200 RPM.** Not enough exhaust energy. So:
- Duty is high, dome pressure builds up
- Turbo delivers maybe 2-3 PSI (energy limited)
- RPM rises, turbo becomes capable
- Dome is overloaded, wastegate held shut too hard
- **Overshoot**

### The Solution: Target RPM Lookup

Same scenario, smarter approach:
- Driver requests 520 lb-ft
- Controller asks: "At what RPM can 520 lb-ft actually be made?"
- Scans tables, finds 3500 RPM
- Looks up duty for that boost at 3500 RPM (say 45%)
- Commands 45% duty NOW

Result:
- Dome loaded appropriately for where we're headed
- As RPM rises toward 3500, boost rises proportionally
- By 3500 RPM, boost is at target, duty is correct
- **No overshoot**

### Why This Works

The ECU will drive RPM up to meet the torque demand - that's its job. We know where this is headed. By setting duty for the destination, not the starting point, we avoid preloading the pneumatics for an impossible current state.

### What Target RPM Really Represents

The target RPM isn't a literal prediction of where the engine will end up - it's a **proxy for exhaust energy level**.

During calibration (WOT pulls), we capture: "at this exhaust energy level (indexed by RPM), this duty produces this boost." The duty-to-boost relationship is fundamentally about **resistance against exhaust energy**, not RPM directly.

Consider: if you're at 3000 RPM pulling hard up a hill (high load, can't accelerate), you have similar exhaust energy to 3500 RPM at lighter load. The duty appropriate for that energy level is still roughly correct, even though you never reach 3500 RPM.

**Why this is self-consistent:**
- High torque demand implies high throttle
- High throttle implies high exhaust energy
- High exhaust energy means WOT calibration applies

Edge cases like part-throttle operation don't break the model because part-throttle also means lower torque demand, so less boost is needed anyway. The system stays in balance.

**The target RPM lookup is really asking:** "What exhaust energy level corresponds to this torque demand, and what duty is appropriate for that energy level?"

---

## Calibration Process

The controller requires learned data captured in three calibration phases.

### Phase 1: Baseline Characterization (0% Duty)

**Purpose:** Learn what the engine produces with wastegate fully open.

**Procedure:**
1. Enter calibration mode (Phase 1)
2. SpoolTool outputs 0% duty (wastegate open)
3. Perform 2-3 WOT pulls in 4th gear (or nearest 1:1 ratio)
4. SpoolTool logs at each RPM bin:
   - `actual_torque` (from ECU)
   - `boost_actual` (from MAP sensor)

**Auto-detection:**
```c
bool in_pull = (throttle > 0.95f) && (rpm_rate > 100);
if (in_pull) {
    record_sample(rpm_bin, actual_torque, boost_actual);
}
```

**Output:**
```
baseline_torque[RPM]  - Torque at 0% duty
baseline_boost[RPM]   - Boost at 0% duty (incidental, ~1-2 PSI)
```

**Note:** This is not "NA torque" - there will be some incidental boost even with wastegate open. This is the true 0% duty baseline.

### Phase 2: Spring-Region Characterization (50% Duty)

**Purpose:** First duty-boost calibration point and torque-per-PSI measurement.

**Procedure:**
1. Enter calibration mode (Phase 2)
2. SpoolTool outputs fixed 60% duty
3. Perform 2-3 WOT pulls
4. SpoolTool logs at each RPM bin:
   - `actual_torque` (from ECU)
   - `boost_actual` (from MAP sensor)

**Safety limits:**
```c
#define CAL_PHASE2_DUTY         0.50f   // Fixed 50% duty
#define CAL_BOOST_ABORT         7.5f    // Abort if boost exceeds this
```
If boost exceeds `CAL_BOOST_ABORT`, **immediately set duty to 0** and exit the calibration run.  
*(V2 idea: step the calibration duty down and have the driver re-run the pull instead of a full abort.)*

**Output:**
```
phase2_torque[RPM]   - Torque at 50% duty
phase2_boost[RPM]    - Boost at 50% duty (~4-5 PSI typical)
```

### Phase 3: Operating-Range Characterization (60% Duty)

**Purpose:** Second duty-boost calibration point, closer to operating range.

**Procedure:**
1. Enter calibration mode (Phase 3)
2. SpoolTool outputs fixed 60% duty
3. Perform 2-3 WOT pulls
4. SpoolTool logs at each RPM bin:
   - `actual_torque` (from ECU)
   - `boost_actual` (from MAP sensor)

**Safety limits:**
```c
#define CAL_PHASE3_DUTY         0.60f   // Fixed 60% duty
#define CAL_BOOST_ABORT         7.5f    // Abort if boost exceeds this
```
If boost exceeds `CAL_BOOST_ABORT`, **immediately set duty to 0** and exit the calibration run.  
*(V2 idea: step the calibration duty down and have the driver re-run the pull instead of a full abort.)*

**Output:**
```
phase3_torque[RPM]   - Torque at 60% duty
phase3_boost[RPM]    - Boost at 60% duty (~6-7 PSI typical)
```

### Post-Calibration Calculations

After all phases complete:

```c
for (each rpm_bin) {
    // Torque per PSI (average from both phases)
    float delta_tq_p2 = phase2_torque[rpm] - baseline_torque[rpm];
    float delta_boost_p2 = phase2_boost[rpm] - baseline_boost[rpm];

    float delta_tq_p3 = phase3_torque[rpm] - baseline_torque[rpm];
    float delta_boost_p3 = phase3_boost[rpm] - baseline_boost[rpm];

    torque_per_psi[rpm] = (delta_tq_p2/delta_boost_p2 + delta_tq_p3/delta_boost_p3) / 2.0f;

    // Duty-boost relationship: three points (0%, 50%, 60%)
    // Stored for interpolation/extrapolation
    cal_duty[rpm][0] = 0.0f;
    cal_duty[rpm][1] = CAL_PHASE2_DUTY;
    cal_duty[rpm][2] = CAL_PHASE3_DUTY;

    cal_boost[rpm][0] = baseline_boost[rpm];
    cal_boost[rpm][1] = phase2_boost[rpm];
    cal_boost[rpm][2] = phase3_boost[rpm];
}
```

### Duty-Boost Relationship

With three calibration points (0%, 50%, 60%), we can detect curvature and interpolate/extrapolate more accurately:

```c
float lookup_duty_for_boost(float rpm, float boost_target) {
    // Three known points: (0%, baseline), (50%, phase2), (60%, phase3)
    float d0 = 0.0f,               b0 = baseline_boost[rpm];
    float d1 = CAL_PHASE2_DUTY,    b1 = phase2_boost[rpm];
    float d2 = CAL_PHASE3_DUTY,    b2 = phase3_boost[rpm];

    float duty;

    if (boost_target <= b1) {
        // Interpolate between baseline and phase2
        float slope = (d1 - d0) / (b1 - b0);
        duty = d0 + slope * (boost_target - b0);
    } else {
        // Interpolate/extrapolate between phase2 and phase3
        float slope = (d2 - d1) / (b2 - b1);
        duty = d1 + slope * (boost_target - b1);
    }

    return clamp(duty, 0.0f, DUTY_MAX);
}
```

This piecewise linear approach:
- Uses the lower slope (0-50%) for low boost requests
- Uses the upper slope (50-60%) for higher boost, which is closer to the operating range
- Extrapolation beyond 60% duty uses real data from nearby, not a distant low-duty point

---

## Control Algorithm

### Core Loop (runs at 100 Hz)

```c
void FeedforwardController_Update(float desired_torque,
                                   float current_rpm,
                                   float boost_actual) {

    // Step 1: Find target RPM where this torque is achievable
    float target_rpm = find_target_rpm(desired_torque);
    target_rpm = fmaxf(target_rpm, current_rpm);  // Never look backward

    // Step 2: Calculate boost needed at target RPM
    float baseline = lookup_baseline_torque(target_rpm);
    float tq_per_psi = lookup_torque_per_psi(target_rpm);

    float shortfall = desired_torque - baseline;
    float boost_needed = 0.0f;

    if (shortfall > 0.0f && tq_per_psi > 0.1f) {
        boost_needed = shortfall / tq_per_psi;
    }

    // Step 3: Cap at ceiling
    float boost_target = fminf(boost_needed, BOOST_CEILING_PSI);

    // Step 4: Lookup duty for this boost at target RPM
    float duty = lookup_duty_for_boost(target_rpm, boost_target);

    // Step 5: Safety backstop
    if (boost_actual > BOOST_CEILING_PSI) {
        duty = 0.0f;  // Hard cutoff
    }

    // Output
    set_duty(duty);
}
```

### Target RPM Lookup

```c
float find_target_rpm(float desired_torque) {
    // Scan RPM bins from low to high
    for (int i = 0; i < RPM_BIN_COUNT; i++) {
        float rpm = RPM_BIN_MIN + i * RPM_BIN_STEP;
        float baseline = baseline_torque[i];
        float tq_per_psi = torque_per_psi[i];

        // Max torque at this RPM with ceiling boost
        float max_torque = baseline + BOOST_CEILING_PSI * tq_per_psi;

        if (max_torque >= desired_torque) {
            return rpm;  // Found it
        }
    }

    // Desired torque exceeds capability - return max RPM
    return RPM_BIN_MAX;
}
```

---

## Worked Example

**Scenario:** Cruising at 2200 RPM, driver requests 520 lb-ft.

**Calibration data (example):**
```
RPM     Baseline    Torque/PSI    Max Torque (@ 7 PSI ceiling)
2000    280         32            280 + 7×32 = 504
2500    320         34            320 + 7×34 = 558  ← achievable here
3000    350         36            350 + 7×36 = 602
3500    375         37            375 + 7×37 = 634
```

**Step 1: Find target RPM**
- 520 lb-ft requested
- At 2000 RPM: max = 504 (not enough)
- At 2500 RPM: max = 558 (sufficient!)
- Target RPM = 2500

**Step 2: Calculate boost needed at target RPM**
- Baseline at 2500: 320 lb-ft
- Shortfall: 520 - 320 = 200 lb-ft
- Torque per PSI at 2500: 34
- Boost needed: 200 / 34 = 5.9 PSI

**Step 3: Cap at ceiling**
- Boost target: min(5.9, 7.0) = 5.9 PSI

**Step 4: Lookup duty**
- duty_for_boost[2500][5.9] = ~48%

**Step 5: Safety check**
- Boost actual (currently ~0) < 7.0 PSI ✓

**Output: 48% duty immediately**

**What happens next:**
- t=0: 2200 RPM, 0 boost, 48% duty commanded
- t=100ms: RPM rising, wastegate closing, boost starting
- t=300ms: 2400 RPM, ~3 PSI boost
- t=500ms: 2500 RPM, ~5.9 PSI boost, target achieved
- Duty was correct all along - no correction needed

---

## Boost Limiting: Three Layers

The system has three distinct layers of protection, each with different thresholds and behaviors.

### Thresholds

| Threshold | Example Value | Purpose |
|-----------|---------------|---------|
| **Boost target** | 0-7 PSI | What we're aiming for (from torque demand) |
| **Max boost (ceiling)** | 7 PSI | Operational limit - never target above this |
| **Overboost** | 9 PSI | Emergency - something went seriously wrong |

### Layer 1: Slow Trim Learning

When boost consistently exceeds target, accumulate a small duty trim. This is **not a PID loop** - it's slow adaptation that corrects for calibration drift over time.

```c
// Persistent trim value (per RPM bin, or global)
static float duty_trim = 0.0f;

// Only adjust when boost is stable (not during transients)
if (boost_stable_for > 0.5f) {  // Stable for 500ms
    if (boost_actual > boost_target + 0.3f) {
        // Consistently over target - nudge trim down
        duty_trim -= 0.001f;  // Very slow: 0.1% per second
    }
    if (boost_actual < boost_target - 0.5f && duty_trim < 0.0f) {
        // Under target and we have negative trim - relax slowly
        duty_trim += 0.0005f;  // Even slower relaxation
    }
}

// Clamp trim to reasonable range
duty_trim = clamp(duty_trim, -0.10f, 0.05f);  // -10% to +5%

// Apply trim to feedforward
duty = feedforward_duty + duty_trim;
```

**Key characteristics:**
- Very slow adjustment (0.1%/sec max)
- Only adjusts during steady-state, not transients
- Asymmetric: faster to reduce than to increase (safety bias)
- Small range: can't drift far from calibration

This handles: temperature changes, altitude, fuel differences, gradual sensor drift.

### Layer 2: Ceiling Protection

As boost approaches or exceeds the operational ceiling (max boost), actively back off duty. This is faster than trim but still proportional.

```c
#define MAX_BOOST_PSI       7.0f
#define BACKOFF_ZONE_PSI    0.5f  // Start backing off 0.5 PSI below ceiling

if (boost_actual > MAX_BOOST_PSI - BACKOFF_ZONE_PSI) {
    // In the backoff zone - reduce duty proportionally
    float overage = boost_actual - (MAX_BOOST_PSI - BACKOFF_ZONE_PSI);
    duty -= overage * 2.0f * dt_sec;  // 2%/sec per 0.1 PSI over
}

if (boost_actual > MAX_BOOST_PSI) {
    // Over ceiling - faster backoff
    duty -= 3.0f * dt_sec;  // 3%/sec constant reduction
}
```

**Behavior:**
- 6.5 PSI: No intervention (below backoff zone)
- 6.7 PSI: Gentle backoff starts
- 7.0 PSI: Faster backoff (3%/sec)
- 7.3 PSI: Still backing off, should recover

This is **not a hard cutoff** - it's proportional response that avoids bang-bang oscillation.

### Layer 3: Overboost Emergency

If boost exceeds the overboost threshold, something has gone wrong. Hard cutoff, no negotiation.

```c
#define OVERBOOST_PSI       9.0f
#define OVERBOOST_RECOVERY  4.0f  // Must drop to 4 PSI to resume

static bool in_overboost = false;

if (boost_actual > OVERBOOST_PSI) {
    in_overboost = true;
}

if (in_overboost) {
    duty = 0.0f;  // Full dump
    if (boost_actual < OVERBOOST_RECOVERY) {
        in_overboost = false;  // Resume normal operation
    }
}
```

**Characteristics:**
- Instant duty = 0 (no ramping)
- Large hysteresis (9 PSI to enter, 4 PSI to exit)
- Should **never trigger** if calibration is good
- Indicates a real problem: bad sensor, stuck wastegate, etc.

### Summary of Responses

| Condition | Response | Speed |
|-----------|----------|-------|
| Boost slightly over target | Trim learns | Very slow (0.1%/sec) |
| Boost in backoff zone (6.5-7.0) | Proportional reduction | Medium (scaled) |
| Boost over ceiling (7.0-9.0) | Faster reduction | Fast (3%/sec) |
| Boost over overboost (9.0+) | Emergency dump | Instant |

---

## Configuration Parameters

### User Settings

| Parameter | Default | Description |
|-----------|---------|-------------|
| `MAX_BOOST_PSI` | 7.0 | Operational ceiling - target never exceeds this |
| `OVERBOOST_PSI` | 9.0 | Emergency threshold - hard dump |
| `DUTY_MAX` | 0.65 | Maximum duty output |

### Calibration Data (Learned)

| Parameter | Size | Source |
|-----------|------|--------|
| `baseline_torque[11]` | 11 floats | Phase 1 |
| `baseline_boost[11]` | 11 floats | Phase 1 |
| `phase2_boost[11]` | 11 floats | Phase 2 |
| `phase3_boost[11]` | 11 floats | Phase 3 |
| `torque_per_psi[11]` | 11 floats | Calculated from Phase 2 & 3 |

### RPM Bins

```c
#define RPM_BIN_MIN     2000
#define RPM_BIN_MAX     7000
#define RPM_BIN_STEP    500
#define RPM_BIN_COUNT   11
```

---

## Comparison to Previous Approaches

| Aspect | Cascade PID | Ceiling State Machine | Feedforward |
|--------|-------------|----------------------|-------------|
| Oscillation risk | High | Medium | None |
| PID tuning required | Extensive | Moderate | None |
| Calibration | Complex | 2 phases | 3 phases |
| Response time | Slow (lag limited) | Slow (conservative) | Instant |
| Overshoot risk | High | Medium | Low |
| Complexity | High | Medium | Low |
| Lines of code | ~300 | ~150 | ~50 |

---

## Calibration Summary

**Total effort:** 6-9 WOT pulls on a quiet road

| Phase | Duty | Pulls | What You Learn |
|-------|------|-------|----------------|
| 1 | 0% | 2-3 | Baseline torque and boost by RPM |
| 2 | 50% | 2-3 | Spring-region duty point, torque per PSI |
| 3 | 60% | 2-3 | Operating-range duty point |

**That's it.** No dyno, no spreadsheets, no iterative tuning. Three duty points give accurate interpolation across the full operating range. The tables capture your specific engine, turbo, wastegate, and tune automatically.

---

## Why This Works on Any Engine

The calibration captures the real physics of your specific setup:

- **Different displacement?** Captured in baseline torque
- **Different turbo size?** Captured in duty-boost relationship
- **Different wastegate spring?** Captured in duty-boost relationship
- **Different tune?** Captured in torque per PSI
- **Altitude?** Captured in all tables (do cal at your altitude)

The controller doesn't assume anything about your engine. It learns from direct measurement.

---

## Document History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2026-02-01 | Initial ceiling controller (deprecated) |
| 2.0 | 2026-02-01 | Feedforward with target RPM lookup |

---

## References

- Previous design: `docs/ceiling_control_theory.md` (deprecated)
- Cascade design: `docs/cascade_control_theory.md` (deprecated)
- Simulator: `tools/simulator/`

---

**This document describes the recommended control architecture for SpoolTool.**
