# SpoolTool Cascade Controller Simulator

**CRITICAL: Run this simulator BEFORE deploying controller to car.**

This simulator validates the Phase B cascade controller against a physics-based plant model. It catches stability issues, parameter errors, and unsafe behavior without risking the engine.

---

## Quick Start

```bash
cd tools/simulator
make run
```

This will:
1. Compile the simulator
2. Run test scenarios
3. Generate CSV logs in `out/` for each test:
   - `out/sim_gradual.csv`
   - `out/sim_stab.csv`
   - `out/sim_cruise.csv`

---

## Test Scenarios

The simulator runs three validation tests:

### 1. Gradual Throttle Increase
- **Purpose:** Validate torque-following logic
- **Test:** Slowly ramp throttle from 0% → 80% over 5 seconds
- **Expected:**
  - ✅ Stays NA (boost ≈ 0) when deficit < 10 lb-ft deadband
  - ✅ Smoothly engages boost when deficit exceeds deadband
  - ✅ Converges to steady-state without oscillation

### 2. Aggressive Throttle Stab
- **Purpose:** Test overshoot and overboost recovery
- **Test:** Snap throttle from idle → 100% → idle
- **Expected:**
  - ✅ Boost overshoot < 15% of target
  - ✅ If boost > 7.0 PSI, enters overboost recovery (dumps to 0%)
  - ✅ Recovers smoothly when boost < 2.5 PSI

### 3. Steady Cruise
- **Purpose:** Verify NA operation
- **Test:** Hold 30% throttle at 2000 RPM
- **Expected:**
  - ✅ Boost stays at 0 PSI (no unnecessary boost)
  - ✅ Torque deficit stays below deadband
  - ✅ No control activity (wastegates stay open)

---

## Validation Checklist

Before deploying to car, verify:

- [ ] **Stability:** No oscillation in any test scenario
- [ ] **Torque-following:** Stays NA when possible, boosts only when needed
- [ ] **Safety boundaries:** Never exceeds 7.0 PSI (conservative Phase B limit)
- [ ] **Overboost recovery:** Dumps boost immediately, recovers smoothly
- [ ] **Transient response:** Reasonable overshoot, settles within 1-2 seconds

---

## Interpreting Results

### CSV Columns

```
time            - Simulation time (seconds)
throttle        - Driver throttle position (0.0-1.0)
rpm             - Engine RPM
desired_torque  - ECU requested torque (lb-ft)
actual_torque   - Engine actual torque (lb-ft)
deficit         - Torque deficit after deadband (lb-ft)
boost_target    - Controller commanded boost (PSI)
boost_actual    - Actual manifold boost (PSI)
duty            - PWM duty cycle (0.0-1.0)
wastegate_pos   - Wastegate position (0=closed, 1=open)
overboost       - 1 if in overboost recovery, 0 otherwise
```

### Red Flags

**⚠️ STOP - Do NOT deploy if you see:**

1. **Oscillation:** Boost or duty cycle oscillating > 0.5 PSI or > 5% amplitude
2. **Overshoot > 20%:** Indicates PID tuning too aggressive
3. **Boost > 7.5 PSI:** Overboost recovery not working (critical safety failure)
4. **Slow convergence:** Takes > 3 seconds to settle (may be acceptable, but investigate)
5. **Negative boost during recovery:** Simulator artifact, but indicates logic error

---

## Tuning Parameters

If tests fail, adjust parameters in `include/config_common.h` (shared by firmware and simulator):

```c
// Inner loop (boost → PWM)
#define INNER_PID_KP    1.0f   // Higher = faster response, more overshoot
#define INNER_PID_KI    0.5f   // Higher = eliminates steady-state error faster

// Outer loop (torque → boost target)
#define OUTER_PID_KP    0.01f  // Higher = more aggressive torque-following
#define OUTER_PID_KI    0.001f // Higher = faster integral correction

// Torque-following
#define TORQUE_DEADBAND_LB_FT  10.0f  // Lower = more responsive, higher = less jitter
```

After changing parameters, re-run simulator:
```bash
make clean
make run
```

---

## Plant Model Parameters

The simulator uses physics parameters based on measured data (see `PlantSim_GetDefaultParams()`):

- **Turbo spool:** 250ms time constant (swag baseline)
- **ECU torque lag:** 160ms (from log 66.csv cross-correlation)
- **Wastegate lag:** 150ms (swag baseline)
- **NA torque:** 402.5 lb-ft (log 66.csv, 3500-5000 RPM, TPS≥50%, near 0 boost)
- **ECU max torque request:** 574 lb-ft (max desired torque in log 66.csv)
- **Torque per PSI:** 24.5 lb-ft/PSI (estimated from max boost ~7 psi in log 66.csv)
- **Exhaust energy model:** proportional to throttle only (RPM scaling removed)

**Note:** ECU response measured at idle/no-load. Under boost and drivetrain load, response may be slower. Simulator uses conservative first-order approximation.

These can be tuned in `plant_simulator.c` as better empirical data becomes available during testing.

---

## Next Steps

After successful simulation:

1. **Update BLOCKERS.md:** Mark simulator validation complete
2. **Bench test:** Run controller with actual hardware (no engine)
   - Verify PWM output
   - Verify sensor readings
   - Verify overboost recovery triggers correctly
3. **On-car validation:** Start with BOOST_ONLY mode (no torque-following)
   - Tune inner loop gains empirically
   - Validate safety limits (MAX_BOOST = 5.0 PSI initially)
4. **Enable CASCADE mode:** Full torque-following control
   - Monitor for stability
   - Log all events for post-analysis
5. **Gradual tuning:** Increase MAX_BOOST from 5.0 → 7.0 PSI in 0.5 PSI steps

---

## Known Limitations

This simulator does NOT model:

- **Real ECU behavior:** Assumes perfect MAF-based torque control
- **Turbo compressor surge:** Won't detect rapid on/off boost cycling issues
- **Thermal effects:** Intercooler heat soak, IAT effects on torque
- **Drivetrain load:** Assumes constant RPM, no transmission shifts
- **Sensor noise:** Perfect sensors, no drift or spikes

**These will be validated during on-car testing.**

---

## Troubleshooting

**Simulator won't compile:**
```bash
# Make sure you have gcc and make installed
gcc --version
make --version

# If missing, install (macOS):
xcode-select --install
```

**Simulation crashes:**
- Check for division by zero (FF_GAIN, regulator pressure)
- Check for NaN propagation (math.h functions)
- Add debug printf() statements

**Results look wrong:**
- Verify initial conditions in `PlantSim_Init()`
- Check time step `dt_sec` (should be 0.01s for 100 Hz)
- Verify plant parameters match real system

---

**Remember: The simulator is a safety tool, not a guarantee. Always start conservatively on the car.**
