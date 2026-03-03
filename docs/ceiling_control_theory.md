# SpoolTool Ceiling Controller - Technical Reference

**Version:** 1.0
**Last Updated:** 2026-02-01
**Status:** Design Complete, Pending Implementation

---

## Overview

The ceiling controller is a **safety-first** boost control architecture designed for street use with full-dome wastegate operation. Unlike traditional feedforward or PID controllers that chase a setpoint, the ceiling controller treats the boost target as an **absolute ceiling that must never be exceeded**.

### Design Philosophy

1. **Cannot overshoot on first use** - No learning required, no plant assumptions
2. **Boost target is a ceiling, not a setpoint** - React to measured boost, not predictions
3. **Works with ECU torque management** - Respects traction control, rev limiters, etc.
4. **Simple empirical calibration** - Two WOT pulls, done

### Why Not Traditional PID/Feedforward?

Traditional approaches fail for this application because:

- **Feedforward assumes plant knowledge** - Wrong assumptions cause overshoot before learning can help
- **PID chases setpoints** - Inherently tries to reach target, overshoots are "corrected after"
- **Model mismatch is dangerous** - Turbo systems have significant lag and nonlinearity

The ceiling controller inverts the problem: instead of "how do I reach target?", it asks "is it safe to increase duty right now?"

---

## Full-Dome Wastegate Operation

### The Problem with Half-Dome + EBoost2

With half-dome operation:
- Spring holds wastegate **closed** by default
- Boost builds immediately at any throttle
- Part-throttle is twitchy and uncomfortable

With EBoost2 on full-dome:
- Wastegate is **open** by default (exhaust pressure pushes it open)
- EBoost2 waits for manifold boost before enabling PWM
- But boost never appears until you close the wastegate
- **Chicken and egg: no duty → no boost → no duty**

### SpoolTool Solution

SpoolTool triggers on **torque demand** (from ECU), not manifold boost:

- **Part throttle**: Low torque demand → no duty → wastegate open → smooth, no twitchiness
- **WOT**: High torque demand → ramp duty → wastegate closes → boost builds
- **Boost feedback**: Only used to prevent overshoot, not as trigger

This enables full-dome comfort with responsive WOT performance.

---

## System Architecture

```
ECU (Ford PCM)
    │
    │ UDS over CAN
    │ Desired Torque, Actual Torque, RPM
    │
    ▼
┌─────────────────────────────────────────────────────────────────┐
│                    CEILING CONTROLLER                           │
│                                                                 │
│  ┌──────────────────┐    ┌──────────────────┐                   │
│  │ Desired Torque   │───>│ Boost Target     │                   │
│  │ (from ECU)       │    │ Calculation      │                   │
│  └──────────────────┘    └────────┬─────────┘                   │
│                                   │                             │
│  ┌──────────────────┐             │                             │
│  │ Baseline Torque  │─────────────┘                             │
│  │ Table [RPM]      │   boost_target = (desired - baseline)     │
│  └──────────────────┘                  / torque_per_psi         │
│                                   │                             │
│  ┌──────────────────┐             │                             │
│  │ Torque/PSI       │─────────────┘                             │
│  │ Table [RPM]      │                                           │
│  └──────────────────┘                                           │
│                                   │                             │
│                          boost_target (capped at ceiling)       │
│                                   │                             │
│                                   ▼                             │
│                     ┌─────────────────────────┐                 │
│                     │     STATE MACHINE       │                 │
│                     │                         │                 │
│  ┌──────────────┐   │  IDLE ──> RAMPING       │                 │
│  │ Boost Actual │──>│    │         │          │                 │
│  │ (MAP sensor) │   │    │    ┌────┴────┐     │                 │
│  └──────────────┘   │    │    ▼         ▼     │                 │
│                     │    │  HOLDING  BACKING  │                 │
│                     │    │    │      OFF      │                 │
│                     │    │    └────┬────┘     │                 │
│                     │    │         ▼          │                 │
│                     │    └──── EMERGENCY      │                 │
│                     └─────────────────────────┘                 │
│                                   │                             │
│                              duty_cycle                         │
│                                   │                             │
└───────────────────────────────────┼─────────────────────────────┘
                                    │
                                    ▼
                         ┌────────────────────┐
                         │  MAC Solenoid      │
                         │  (4-port valve)    │
                         └─────────┬──────────┘
                                   │
                                   ▼
                         ┌────────────────────┐
                         │  Wastegate         │
                         │  (full-dome)       │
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

## Calibration Process

The ceiling controller requires **two empirical calibration pulls** to characterize the engine. No dyno required - just WOT pulls on a safe road.

### Phase 1: Baseline Characterization (0% Duty)

**Purpose:** Measure torque and boost with wastegate fully open.

**Procedure:**
1. Enter calibration mode (Phase 1)
2. SpoolTool outputs 0% duty (wastegate fully open)
3. Perform 2-3 WOT pulls in 4th gear (or closest to 1:1)
4. SpoolTool logs RPM, actual_torque, and boost_actual

**Auto-detection logic:**
```c
bool in_pull = (throttle > 0.95f) && (rpm_rate > 100);  // WOT and accelerating
if (in_pull) {
    log_sample(rpm_bin, actual_torque, boost_actual);
}
```

**Output:**
```
RPM Bin    Baseline Torque    Baseline Boost
1500       185 lb-ft          0.2 PSI
2000       255 lb-ft          0.5 PSI
2500       310 lb-ft          0.8 PSI
3000       355 lb-ft          1.1 PSI
3500       385 lb-ft          1.4 PSI
4000       400 lb-ft          1.6 PSI
4500       405 lb-ft          1.8 PSI
5000       395 lb-ft          1.9 PSI
5500       380 lb-ft          1.8 PSI
6000       360 lb-ft          1.6 PSI
6500       335 lb-ft          1.4 PSI
7000       305 lb-ft          1.2 PSI
```

**Note:** This is NOT pure NA torque. With full-dome and wastegate open, some exhaust energy still drives the turbine, producing 1-2 PSI of incidental boost. This is the true "0% duty baseline" and should be treated as such.

### Phase 2: Boost Characterization (30% Duty)

**Purpose:** Measure torque gain per PSI of additional boost.

**Procedure:**
1. Enter calibration mode (Phase 2)
2. SpoolTool outputs fixed 30% duty
3. Perform 2-3 WOT pulls
4. SpoolTool logs RPM, actual_torque, and boost_actual

**Safety limits for Phase 2:**
```c
#define CALIBRATION_DUTY_MAX    0.35f   // Cannot exceed 35% during calibration
#define CALIBRATION_BOOST_ABORT 5.0f    // Abort if boost exceeds 5 PSI
```

**Calculation:**
```c
for (each rpm_bin) {
    delta_torque = phase2_torque[rpm] - baseline_torque[rpm];
    delta_boost  = phase2_boost[rpm] - baseline_boost[rpm];
    torque_per_psi[rpm] = delta_torque / delta_boost;
}
```

**Output:**
```
RPM Bin    Delta Torque    Delta Boost    Torque/PSI
1500       64 lb-ft        2.0 PSI        32.0 lb-ft/PSI
2000       75 lb-ft        2.2 PSI        34.1 lb-ft/PSI
2500       82 lb-ft        2.4 PSI        34.2 lb-ft/PSI
3000       89 lb-ft        2.5 PSI        35.6 lb-ft/PSI
3500       98 lb-ft        2.6 PSI        37.7 lb-ft/PSI
4000       105 lb-ft       2.8 PSI        37.5 lb-ft/PSI
4500       108 lb-ft       2.9 PSI        37.2 lb-ft/PSI
5000       112 lb-ft       3.0 PSI        37.3 lb-ft/PSI
5500       110 lb-ft       2.9 PSI        37.9 lb-ft/PSI
6000       104 lb-ft       2.7 PSI        38.5 lb-ft/PSI
6500       95 lb-ft        2.5 PSI        38.0 lb-ft/PSI
7000       85 lb-ft        2.3 PSI        37.0 lb-ft/PSI
```

### Calibration Summary

After both phases, SpoolTool has:

| Parameter | Source | Description |
|-----------|--------|-------------|
| `baseline_torque[12]` | Phase 1 | Torque at 0% duty by RPM |
| `baseline_boost[12]` | Phase 1 | Boost at 0% duty by RPM |
| `torque_per_psi[12]` | Phase 2 | Torque gain per PSI by RPM |

These are stored in persistent memory (EEPROM/flash) and used during normal operation.

---

## Boost Target Calculation

During normal operation, the boost target is calculated from ECU torque demand:

```c
float CalculateBoostTarget(float desired_torque, float rpm) {
    // Lookup baseline for this RPM
    float baseline = InterpolateTable(baseline_torque, rpm);
    float tq_per_psi = InterpolateTable(torque_per_psi, rpm);

    // Calculate shortfall
    float shortfall = desired_torque - baseline;

    if (shortfall <= 0.0f) {
        // No boost needed - NA capability exceeds demand
        return 0.0f;
    }

    // Convert shortfall to boost needed
    float boost_needed = shortfall / tq_per_psi;

    // Cap at ceiling
    if (boost_needed > BOOST_CEILING_PSI) {
        boost_needed = BOOST_CEILING_PSI;
    }

    return boost_needed;
}
```

### Why Desired Torque (Not Throttle Position)?

Using the ECU's desired torque signal instead of raw throttle position means SpoolTool automatically respects:

- **Traction control** - ECU cuts torque request → boost backs off
- **Rev limiter** - ECU cuts torque request → boost backs off
- **Transmission protection** - ECU limits torque → boost follows
- **Limp mode** - ECU caps torque → boost stays low

The ECU has already processed all safety logic. SpoolTool just provides the torque the ECU requests via boost.

### Partial Throttle Behavior

The math works at any throttle position:

- At 50% throttle, ECU requests ~300 lb-ft
- Baseline at 4000 RPM is ~400 lb-ft
- Shortfall = 300 - 400 = -100 (negative)
- boost_target = 0 (no boost needed)
- Wastegate stays open → smooth, no twitchiness

At WOT:
- ECU requests ~640 lb-ft (max boosted torque)
- Baseline at 4000 RPM is ~400 lb-ft
- Shortfall = 640 - 400 = 240 lb-ft
- boost_needed = 240 / 37.5 = 6.4 PSI
- Capped at ceiling → boost_target = 6.4 PSI (or 7.0 if higher)

---

## State Machine Control

The ceiling controller uses a state machine to safely manage duty output:

### States

```c
typedef enum {
    STATE_IDLE,         // No boost requested, duty = 0
    STATE_RAMPING,      // Increasing duty toward target
    STATE_HOLDING,      // At target, maintaining
    STATE_BACKING_OFF,  // Reducing duty (approaching ceiling)
    STATE_EMERGENCY     // Rapid dump (exceeded ceiling)
} CeilingState_t;
```

### State Diagram

```
                    boost_target > 0
           ┌────────────────────────────────┐
           │                                │
           ▼                                │
        ┌──────┐    headroom > backoff    ┌─────┐
   ┌───>│ IDLE │─────────────────────────>│RAMP │───┐
   │    └──────┘                          └─────┘   │
   │        ▲                                │      │
   │        │ boost_target = 0               │      │
   │        │                                │      │
   │    ┌───┴──┐    headroom < hold      ┌──┴──┐   │
   │    │ HOLD │<────────────────────────│BACK │<──┘
   │    └──────┘                         │ OFF │   headroom < backoff
   │        │                            └─────┘   OR rate > limit
   │        │ headroom > backoff             │
   │        └────────────────────────────────┘
   │
   │                  boost >= ceiling
   │    ┌─────────────────────────────────────────┐
   │    │                                         │
   │    ▼                                         │
   │ ┌───────┐                                    │
   └─│EMERGE │ (from any state)                   │
     │ NCY   │────────────────────────────────────┘
     └───────┘   boost < (ceiling - backoff)
```

### State Transitions

| From | To | Condition |
|------|-----|-----------|
| IDLE | RAMPING | boost_target > 0.5 AND headroom > backoff_margin |
| RAMPING | HOLDING | headroom < hold_margin |
| RAMPING | BACKING_OFF | headroom < backoff_margin OR boost_rate > limit |
| HOLDING | RAMPING | headroom > backoff_margin |
| HOLDING | BACKING_OFF | headroom < 0 (above target) |
| BACKING_OFF | RAMPING | headroom > backoff_margin AND rate < limit |
| BACKING_OFF | HOLDING | headroom > hold_margin AND rate low |
| * | EMERGENCY | boost >= ceiling |
| EMERGENCY | RAMPING/IDLE | boost < (ceiling - backoff_margin) |
| * | IDLE | boost_target < 0.5 |

### State Actions

```c
switch (state) {
    case STATE_IDLE:
        duty_delta = -DUTY_RAMP_DOWN_RATE * dt;  // Ensure duty = 0
        break;

    case STATE_RAMPING:
        if (boost_rate > BOOST_RISE_RATE_LIMIT) {
            duty_delta = 0;  // Hold, don't increase
        } else {
            duty_delta = +DUTY_RAMP_UP_RATE * dt;  // Safe to increase
        }
        break;

    case STATE_HOLDING:
        // Small corrections only
        if (headroom < 0) {
            duty_delta = -DUTY_BACKOFF_RATE * 0.5f * dt;
        } else if (headroom > HOLD_MARGIN) {
            duty_delta = +DUTY_RAMP_UP_RATE * 0.5f * dt;
        }
        break;

    case STATE_BACKING_OFF:
        duty_delta = -DUTY_BACKOFF_RATE * dt;  // Always decrease
        break;

    case STATE_EMERGENCY:
        duty_delta = -DUTY_RAMP_DOWN_RATE * dt;  // Maximum dump
        break;
}
```

---

## Aggression Parameter

The **aggression** setting (1-10 scale) controls how quickly the controller ramps toward the ceiling without affecting safety:

### Rate Scaling

```c
// Base rates (aggression = 5)
#define BASE_DUTY_RAMP_UP       0.5f    // duty/sec
#define BASE_BOOST_RATE_LIMIT   3.0f    // PSI/sec

// Scale by aggression
float aggression_scale = aggression / 5.0f;  // 1-10 → 0.2-2.0

duty_ramp_up_rate    = BASE_DUTY_RAMP_UP * aggression_scale;
boost_rate_limit     = BASE_BOOST_RATE_LIMIT * aggression_scale;
```

### Aggression Effects

| Aggression | Duty Ramp | Boost Rate Limit | Character |
|------------|-----------|------------------|-----------|
| 1 | 0.1/sec | 0.6 PSI/sec | Lazy, gentle build |
| 3 | 0.3/sec | 1.8 PSI/sec | Relaxed street |
| 5 | 0.5/sec | 3.0 PSI/sec | Balanced |
| 7 | 0.7/sec | 4.2 PSI/sec | Spirited |
| 10 | 1.0/sec | 6.0 PSI/sec | Track, maximum snap |

### What Aggression Does NOT Affect

- **Boost ceiling** - Always enforced regardless of aggression
- **Emergency dump rate** - Always maximum for safety
- **Backing off rate** - Always responsive when approaching ceiling
- **Duty absolute max** - Hardware limit never exceeded

**Aggression affects HOW FAST you approach the ceiling, not WHETHER you respect it.**

---

## Safety Mechanisms

### 1. Boost Ceiling (Primary)

```c
#define BOOST_CEILING_PSI       7.0f    // Never exceed
```

The ceiling is an absolute limit. The controller will dump duty before reaching it, not after.

### 2. Duty Absolute Maximum

```c
#define DUTY_ABSOLUTE_MAX       0.65f   // Hardware limit
```

Regardless of controller output, duty never exceeds this value.

### 3. Rate Monitoring

```c
#define BOOST_RISE_RATE_LIMIT   3.0f    // PSI/sec - stop increasing
#define BOOST_RISE_RATE_FAST    5.0f    // PSI/sec - actively back off
```

If boost is rising too fast, the controller backs off preemptively.

### 4. Emergency State

If boost ever reaches the ceiling, controller enters emergency dump:
- Duty forced toward 0%
- Fast ramp down rate
- Remains in emergency until boost falls well below ceiling (hysteresis)

### 5. Data Staleness

```c
if (torque_data_age_ms > 150) {
    // UDS data stale - enter safe mode
    duty = 0;
    state = STATE_IDLE;
}
```

### 6. Sensor Validation

- MAP sensor range check
- Stuck sensor detection
- Plausibility validation

---

## Configuration Parameters

### Safety Limits (Must Set Correctly)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `BOOST_CEILING_PSI` | 7.0 | Maximum safe boost for your engine |
| `DUTY_ABSOLUTE_MAX` | 0.65 | Maximum duty for your solenoid |

### Calibration Data (From Calibration Pulls)

| Parameter | Size | Description |
|-----------|------|-------------|
| `baseline_torque[12]` | 12 floats | Torque at 0% duty by RPM bin |
| `baseline_boost[12]` | 12 floats | Boost at 0% duty by RPM bin |
| `torque_per_psi[12]` | 12 floats | Torque gain per PSI by RPM bin |

### Tuning Parameters (Safe Defaults Work)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `BOOST_BACKOFF_MARGIN_PSI` | 1.0 | Start backing off this far below ceiling |
| `BOOST_HOLD_MARGIN_PSI` | 0.3 | Deadband for holding steady |
| `DUTY_RAMP_UP_RATE` | 0.5/sec | How fast to increase duty (at aggression=5) |
| `DUTY_RAMP_DOWN_RATE` | 5.0/sec | Emergency dump rate |
| `DUTY_BACKOFF_RATE` | 2.0/sec | Normal backoff rate |
| `BOOST_RISE_RATE_LIMIT` | 3.0 PSI/sec | Stop increasing if rising faster |
| `BOOST_RISE_RATE_FAST` | 5.0 PSI/sec | Actively back off if rising this fast |
| `AGGRESSION` | 5 | 1-10 scale for response speed |

### RPM Bins

```c
// 12 bins from 1500-7000 RPM in 500 RPM steps
#define RPM_BIN_MIN     1500
#define RPM_BIN_MAX     7000
#define RPM_BIN_STEP    500
#define RPM_BIN_COUNT   12
```

---

## Key Equations Reference

### Boost Target Calculation

```
shortfall = desired_torque - baseline_torque[rpm]
boost_target = shortfall / torque_per_psi[rpm]
boost_target = min(boost_target, BOOST_CEILING_PSI)
```

### Headroom Calculation

```
headroom = boost_target - boost_actual
```

- Positive headroom: Below target (safe to increase)
- Negative headroom: Above target (need to decrease)

### Duty Rate Limits

```
if (ramping up):
    duty = duty + (DUTY_RAMP_UP_RATE * aggression_scale * dt)

if (backing off):
    duty = duty - (DUTY_BACKOFF_RATE * dt)

if (emergency):
    duty = duty - (DUTY_RAMP_DOWN_RATE * dt)
```

### Aggression Scaling

```
aggression_scale = aggression / 5.0    // 1-10 → 0.2-2.0
effective_ramp_rate = BASE_RAMP_RATE * aggression_scale
effective_rate_limit = BASE_RATE_LIMIT * aggression_scale
```

---

## Comparison: Ceiling vs Cascade Controller

| Aspect | Cascade (Previous) | Ceiling (New) |
|--------|-------------------|---------------|
| **Goal** | Track setpoint | Never exceed ceiling |
| **Torque input** | Error feedback | Demand signal |
| **First WOT** | May overshoot (learning) | Cannot overshoot |
| **Calibration** | Complex tuning | Two pulls |
| **PID tuning** | Critical | Not needed |
| **Model accuracy** | Required | Not required |
| **Partial throttle** | Complex logic | Naturally smooth |
| **Full-dome support** | Problematic | Native |

---

## Implementation Checklist

### Phase 1: Simulator Validation

- [ ] State machine logic verified
- [ ] Cannot exceed ceiling in any test scenario
- [ ] First WOT behaves same as subsequent WOTs
- [ ] Partial throttle stays at zero duty
- [ ] Rapid throttle changes handled safely
- [ ] Aggression parameter affects response time

### Phase 2: Calibration Mode

- [ ] Phase 1 (baseline) captures data correctly
- [ ] Phase 2 (boost) captures data correctly
- [ ] Safety limits enforced during calibration
- [ ] Data stored to persistent memory
- [ ] Calibration can be repeated/updated

### Phase 3: Car Validation

- [ ] Smooth part-throttle operation (wastegate open)
- [ ] Responsive WOT (boost builds on demand)
- [ ] Never exceeds ceiling
- [ ] Works with traction control
- [ ] Works with rev limiter
- [ ] No oscillation or hunting

---

## Document Version History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2026-02-01 | Initial ceiling controller documentation |

---

## References

- **Previous Design:** `docs/cascade_control_theory.md` (deprecated approach)
- **Simulator:** `tools/simulator/sim_ceiling.c`
- **Plots:** `tools/simulator/plot_ceiling.gp`
- **Hardware:** `HARDWARE.md`

---

**This document describes the recommended control architecture for SpoolTool.**
