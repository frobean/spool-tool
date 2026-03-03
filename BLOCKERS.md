# SpoolTool - Critical Blockers

Issues that MUST be resolved before proceeding to next phase.

---

## BLOCKER 1: UDS Timing Validation ✅

**Status:** RESOLVED - Validated at ~100 Hz sustained rate
**Blocks:** ~~Phase B (torque-following control)~~ UNBLOCKED
**Priority:** ~~MEDIUM~~ COMPLETE

### Resolution (2026-01-05)

**Validated via autonomous torquestream firmware:**
- ✅ Sustained polling rate: **~100 Hz** (10ms intervals)
- ✅ Response latency: Single-frame (minimal, <5ms)
- ✅ Session stability: 2-second keepalive prevents timeout
- ✅ Data quality: RPM + 2 torque values, accurate to ±0.3 lb-ft
- ✅ Autonomous operation: No HPTuners required

**Impact on Phase B design:**
- ✅ Outer loop can run at 10-30 Hz as designed
- ✅ Staleness threshold of 150ms is conservative (actual <15ms)
- ✅ No redesign needed - proceed as planned

**Production modules ready:**
- ✅ `canbus.c/h` - CAN hardware layer (500 kbps, STM32 HAL)
- ✅ `uds.c/h` - Ford UDS protocol (0x2C DID definitions, 0x2A periodic, keepalive)

### Validation Test Results

**Hardware:** STM32F103 Blue Pill + SN65HVD230 CAN transceiver
**Firmware:** `torque_stream_poc.c` with autonomous UDS initialization
**Test Duration:** Continuous streaming (idle conditions)

**Measured Performance:**
- Polling rate: ~100 Hz (frame every 10ms)
- RPM range: 1146-1168 (realistic idle variation)
- Desired torque: 2.82-3.10 lb-ft (varying appropriately)
- Engine torque: -0.25 to 1.10 lb-ft (negative = engine braking)
- Session uptime: Indefinite (2-second keepalive working)

**UDS Sequence:**
1. `0x10 0x03` - DiagnosticSessionControl (extended session)
2. `0x2C 0x03` - Clear all dynamic DIDs
3. `0x2C 0x01 0xF200 0xF40C` - Define DID 0xF200 from existing DID 0xF40C (RPM)
4. `0x2C 0x02 0xF200 0xD000B2` - Append desired torque from RAM 0xD000B2
5. `0x2C 0x02 0xF201 0xD000B3` - Define DID 0xF201 as engine torque from RAM 0xD000B3
6. `0x2A 0x03 0x00 0x01` - Start periodic broadcast
7. `0x3E` - Tester present (every 2 seconds)

**Conclusion:** Exceeds all Phase B requirements. No contingency plans needed.

---

## BLOCKER 2: Sensor Selection & Procurement ✅

**Status:** RESOLVED - All sensors in hand
**Blocks:** ~~Hardware integration and bench testing~~ UNBLOCKED
**Priority:** ~~HIGH~~ COMPLETE

### Required Sensors (4x Pressure)

**System Architecture:**
```
Intake Side:
  Manifold → [MAP Sensor PA0] → STM32 ADC (what we're controlling)

Pneumatic Control Side:
  Air tank (150 PSI) → Regulator (10 PSI) → [Sensor PA1] → MAC Solenoid → Wastegate Dome
                                                                              ├─ [Ptop PA2]
                                                                              └─ [Pbot PA3]
```

---

**1. Manifold Absolute Pressure (MAP) Sensor - PA0**
- ✅ **PURCHASED & IN HAND**
- GM ratiometric unit, mid-late 90s OEM stock (common aftermarket availability, cheap)
- Ratiometric output: 0.5–4.5V — compatible with existing 22k/10k voltage divider on schematic

---

**2. Regulator Output / Solenoid Input Pressure - PA1**
- ✅ **Purchased** (Walfront brand, 0-20 PSI)
- Purpose: Measures pneumatic supply pressure feeding solenoid (~10 PSI nominal)
- Accuracy: 2% (±0.2 PSI @ 10 PSI) - acceptable for control feedback
- Not safety-critical (MAP sensor catches overboost)
- Required for Phase A (validates pneumatic system health)
- Critical for Phase C feed-forward learning

**3. Dome Top Pressure - PA2**
- ✅ **Purchased** (same as PA1, Walfront brand)
- Purpose: Measures Ptop for ΔPdome calculation
- Control feedback sensor, not safety-critical

**4. Dome Bottom Pressure - PA3**
- ✅ **Purchased** (same as PA1, Walfront brand)
- Purpose: Measures Pbot for ΔPdome calculation
- Control feedback sensor, not safety-critical

---

### Why MAP Sensor Quality Matters

**Pneumatic sensors (PA1/PA2/PA3) can be Chinese/budget:**
- If they fail/drift → poor control, annoying
- MAP sensor still catches real overboost → engine protected
- Worst case: bad PID performance, not catastrophic

**MAP sensor MUST be OEM quality:**
- If it fails/reads wrong → NO PROTECTION
- Reads 5 PSI when actually 9 PSI → engine grenades
- Single point of failure for overboost detection
- This is NOT the place to save $30

---

### Voltage Divider Design

**If using 5V output sensors** (e.g., GM/Bosch MAP with 0.5-4.5V):

```
Sensor (4.5V max) → [10kΩ] → ADC Pin → [22kΩ] → GND

Vout = 4.5V × (22k / (10k + 22k)) = 3.09V ✓
```

**Parts needed (for MAP sensor only, assuming dome sensors are 0-5V):**
- 2x 10kΩ resistors (1% tolerance for accuracy)
- 2x 22kΩ resistors (1% tolerance)

**Note:** Ford OEM MAP sensors may output 0-5V directly - verify before ordering resistors.

---

### Action Items

- [x] ✅ MAP sensor — GM ratiometric OEM unit, in hand
- [x] ✅ Dome/pneumatic sensors (3x Walfront, purchased)
- [x] ✅ Voltage dividers on schematic (22k/10k, sized for 4.5V → 3.09V ADC)
- [ ] Verify MAP sensor fitting compatibility with vacuum line
- [ ] Verify dome sensor NPT thread size matches existing fittings

---

## BLOCKER 3: Feed-Forward Table Correction ✅

**Status:** RESOLVED - Design documentation corrected
**Blocks:** Phase C (learning/adaptation) implementation
**Priority:** LOW (Phases A and B not affected)

### The Issue

Design document Section 3.3 Phase C describes feed-forward table as:
```
FF_duty = FeedForwardTable[desired_delta_P][input_pressure]
```

**Problem:** This learns the FORWARD model `[Duty, InputP] → ΔPdome` but control needs the INVERSE `[Desired_ΔPdome, InputP] → Duty`.

### Correction Required

Learn the inverse mapping directly during steady-state operation:

```cpp
// When system is at steady-state (error small, duty stable)
if (abs(boost_error) < 0.2 && duty_stable_for(1000ms)) {
    // Bin the achieved pressure differential
    int dp_bin = quantize(achieved_delta_P, 0.5);  // 0.5 PSI bins
    int ip_bin = quantize(input_pressure, 1.0);    // 1.0 PSI bins

    // Record the duty that produced this ΔP
    FeedForwardTable[dp_bin][ip_bin] = current_duty;
    FeedForwardTable_confidence[dp_bin][ip_bin]++;
}

// Later, during control:
float ff_duty = FeedForwardTable[desired_dp_bin][current_ip_bin];
float pid_correction = PID_calculate(boost_error);
float final_duty = ff_duty + pid_correction;  // FF + PID trim
```

### Action Items

- [x] ✅ Update `DESIGN.md` Section 3.3 with corrected approach
- [x] ✅ Document binning strategy (0.5 PSI ΔP bins, 1.0 PSI input bins)
- [x] ✅ Add confidence tracking for learned cells (SampleCount array)
- [ ] Implement in code when Phase C begins (not blocking Phases A or B)

**Timeline:** Documentation fixed 2025-12-29, implement in Phase C (Month 3+)

**Resolution:** DESIGN.md now correctly specifies learning inverse model:
```cpp
// Bin the ACHIEVED ΔPdome, record the duty that produced it
int idx_deltaP = QuantizeDeltaP(achieved_delta_P, 0.5);
int idx_input = QuantizeInput(current_input_P, 1.0);
FeedForwardTable[idx_deltaP][idx_input] += alpha * (current_duty - ...);
```

Table is indexed as needed for control: `FeedForwardTable[desired_ΔP][inputP]` returns duty.

---

## BLOCKER 5: I2C/CAN Pin Conflict ✅

**Status:** RESOLVED - Fixed in HAL_STM32.c
**Blocks:** Phase A hardware integration
**Priority:** CRITICAL

### The Issue

HAL_STM32.c was still configured for STM32F411 platform and had I2C configured on PB8/PB9, which conflicts with CAN remap.

**Pin conflict:**
- CAN sniffer correctly uses PB8/PB9 (remapped from PA11/PA12)
- Main HAL was using PB8/PB9 for I2C ❌
- Both peripherals would fight for same pins

**Additional issues:**
- HAL was still F411-based (not F103)
- Clock config for wrong platform (100 MHz vs 72 MHz)
- GPIO configs using F4-style alternate function mapping

### Resolution

**Fixed 2025-12-29:**
- ✅ Converted entire HAL_STM32.c from F411 → F103
- ✅ Moved I2C from PB8/PB9 → PB6/PB7 (per HARDWARE.md)
- ✅ Updated clock config for F103 (72 MHz from 8 MHz HSE)
- ✅ Fixed all peripheral configs for F1 architecture
- ✅ Both firmwares compile cleanly

**Final pin assignments:**
```
PB8/PB9  → CAN (remapped, freeing USB)
PB6/PB7  → I2C (FRAM)
PA11/PA12 → USB (serial debug)
```

No conflicts. CAN and I2C can operate simultaneously.

---

## Summary - Blocking Status

| Blocker | Blocks What | Status | Priority | Resolution Date |
|---------|-------------|--------|----------|-----------------|
| **Sensor Selection** | Hardware integration | ✅ Resolved | - | 2026-02-28 |
| **UDS Timing** | Phase B implementation | ✅ Resolved | - | 2026-01-05 |
| **Feed-Forward Fix** | Phase C implementation | ✅ Resolved (design doc) | - | 2025-12-29 |
| **I2C/CAN Pin Conflict** | Phase A baseline | ✅ Resolved (HAL fixed) | - | 2025-12-29 |

**Current Phase Status:**
- **Phase A Baseline:** ✅ COMPLETE (inner loop, safety, terminal UI)
- **Phase A Hardware Integration:** ✅ UNBLOCKED — all sensors in hand
- **Phase B (Torque-Following):** ✅ UNBLOCKED - UDS validated, modules ready
- **Phase C (Learning/Adaptation):** Not started (deferred)

**Active blockers:** 0
**Resolved blockers:** 4 (UDS Timing, Feed-Forward Fix, I2C/CAN Pin Conflict, Sensor Selection)

**Next milestone:** Phase A hardware integration → Bench testing → On-car validation (BOOST_ONLY mode) → Phase B integration (torque-following)

---

**Last Updated:** 2026-02-28 (MAP sensor in hand — all blockers resolved)
**Review Frequency:** Update after each blocker resolution or phase milestone
