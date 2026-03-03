# SpoolTool Phase A - Minimal Viable System

**STATUS:** ✅ **PHASE A BASELINE COMPLETE** (December 2024)

## Phase A Deliverables

**What Was Built:**
- ✅ Complete inner loop boost controller (100 Hz)
- ✅ Physics-based dynamic duty limiting
- ✅ Slew rate limiting for pneumatic lag
- ✅ Comprehensive safety system (8 layers of protection)
- ✅ Interactive terminal UI (25+ commands)
- ✅ Four control modes: OFF, MANUAL, BOOST_ONLY, CASCADE
- ✅ ~50% flash, ~7% RAM - plenty of headroom for Phase B

**What's Deferred to Phase B:**
- ❌ OBD2/UDS communication (blocked on hardware setup)
- ❌ Torque data acquisition
- ❌ Outer loop (torque → boost target)
- ❌ Full cascade torque-following control

**Current Capability:**
Can run in **BOOST_ONLY mode** with manually-set boost targets. This proves the inner loop control, safety systems, and allows on-car PID tuning before adding torque-following complexity.

## Original Scope

**Original Goal**: Prove basic torque-following boost control works with fixed-gain PID.

**Revised Approach**: Split into phases - prove inner loop first (Phase A), add torque-following second (Phase B). Reduces risk and allows iterative validation.

**Explicitly OUT OF SCOPE for Phase A**:
- Display / UI (deferred to future phase when funded)
- Rotary encoder
- Ambient light sensor
- OBD2/UDS communication (Phase B)
- Torque-following control (Phase B)
- Feed-forward learning tables (Phase C)
- Gain scheduling (Phase C)
- Color themes / visual polish

## Minimal Hardware (Phase A)

### Required Components

**Microcontroller:**
- STM32F103C8T6 Blue Pill (HiLetgo) - $2-3

**CAN Interface:**
- SN65HVD230 CAN transceiver module - $2
- Wiring: PB8 (RX), PB9 (TX), 3V3, GND

**Pressure Sensors (4x):**
- ⚠️ **MAP sensor (PA0)** - OEM quality (Ford/GM/Bosch) - **$40-80** - CRITICAL SAFETY SENSOR
- ✅ **Regulator output (PA1)** - Walfront 0-20 PSI - Already purchased
- ✅ **Dome top (PA2)** - Walfront 0-20 PSI - Already purchased
- ✅ **Dome bottom (PA3)** - Walfront 0-20 PSI - Already purchased
- Voltage dividers for MAP sensor if needed (5V → 3.3V scaling)

**Solenoid Control:**
- MAC 4-port boost control solenoid - Already owned
- MOSFET driver circuit (IRL540N or similar)
- Flyback diode (1N5819)
- 10kΩ pull-down resistor

**Power Supply:**
- 12V → 3.3V automotive buck converter (RECOM R-78E3.3-0.5) - $10
- TVS diode (SMBJ18CA) for load dump protection - $1
- Bulk capacitor (220µF/35V) and bypass caps (10µF + 0.1µF) - $2

**Optional (Recommended):**
- FRAM module (MB85RC256V) for fault logging - $5
- ST-Link V2 programmer - $10

**Total estimated cost (excluding sensors)**: ~$30

### Pin Assignments (Minimal)

```
Function              Pin        Notes
--------------------------------------------------
CAN RX                PB8        Remapped from PA11
CAN TX                PB9        Remapped from PA12
USB Serial (debug)    PA11/PA12  Built-in USB CDC

MAP sensor ADC        PA0        ⚠️ CRITICAL - manifold pressure (with voltage divider if needed)
Regulator out ADC     PA1        Pneumatic supply pressure (~10 PSI)
Dome top ADC          PA2        Ptop pressure
Dome bottom ADC       PA3        Pbot pressure

PWM solenoid          PA6        TIM3_CH1, 25-30 Hz
Status LED            PC13       Built-in LED

I2C SCL (FRAM)        PB6        Optional for logging
I2C SDA (FRAM)        PB7        Optional for logging
```

**All other pins unused - reserved for future expansion.**

## User Interface (Phase A)

**Interactive serial terminal via USB (115200 baud):**

```
========================================
   SpoolTool Boost Controller v0.1
   Phase A: Safety + PID Baseline
========================================

WARNING: 700 whp on STOCK INTERNALS
Max boost: 7 PSI | Fault threshold: 9 PSI

Type 'help' for commands

> status
State: STANDBY
Mode: BOOST_ONLY
MAP: 0.00 PSI | Reg: 10.05 | Dome: 3.21/6.79
Target: 5.0 PSI | Duty: 50.2%
Total Faults: 0

> help
System:
  help              - Show this help
  status            - Print system status
  version           - Print firmware version

Control:
  mode <off|manual|boost|cascade>
  duty <0-100>      - Set manual duty (%)
  target <psi>      - Set boost target

Safety:
  faults            - List active faults
  clear             - Clear faults
  limits            - Show safety limits
  maxduty <0-100>   - Set max duty (%)

PID Tuning:
  inner <kp> <ki> <kd>
  outer <kp> <ki> <kd>
  reset_pid         - Reset PID state

Sensors:
  sensors           - Print sensor readings
  selftest          - Run sensor test

Telemetry:
  telem             - Print telemetry
  stream <on|off>   - Stream data @ 10 Hz
```

**Configuration:**
- Via terminal commands (runtime)
- Edit `src/config.h` for defaults (compile-time)

## Software Scope (Phase A Baseline)

### ✅ Implemented and Working

**Safety System** (src/safety/):
- ✅ Sensor validation (range, stuck detection, cross-check)
- ✅ Fault state machine (OFF → INIT → STANDBY → ACTIVE → FAULT → LOCKOUT)
- ✅ 13 fault types (critical + warning)
- ✅ Overboost detection (9 PSI threshold, 100ms sustained)
- ✅ Watchdog timer (50ms timeout, STM32 IWDG)
- ✅ Fault logging with timestamps

**Sensor Module** (src/sensors/):
- ✅ 4-channel ADC reading with averaging
- ✅ Voltage → PSI calibration (supports voltage dividers)
- ✅ Self-test function (detect stuck/dead sensors)
- ✅ Runtime calibration updates

**PID Control** (src/control/):
- ✅ Generic PID controller with anti-windup
- ✅ Inner loop @ 100 Hz (boost → duty)
- ✅ **Dynamic duty cycle limiting** (physics-based, adapts to regulator pressure)
- ✅ **Slew rate limiting** (pneumatic lag compensation)
- ✅ Four control modes: OFF, MANUAL, BOOST_ONLY, CASCADE
- ✅ Runtime PID gain tuning

**Terminal UI** (src/ui/):
- ✅ Interactive command-line interface (25+ commands)
- ✅ Live telemetry streaming @ 10 Hz
- ✅ Mode control, duty setting, target adjustment
- ✅ Fault management, sensor diagnostics
- ✅ PID tuning, max duty updates

**Main Application** (src/main.c):
- ✅ 100 Hz control loop
- ✅ Integrated safety monitoring
- ✅ Non-blocking terminal processing

### ❌ NOT Implemented (Phase B/C/D)

**Phase B - Torque Following:**
- ❌ OBD2/UDS communication stack
- ❌ Torque data acquisition (DIDs)
- ❌ Outer loop (torque → boost target)
- ❌ Asynchronous torque handling

**Phase C - Learning/Adaptation:**
- ❌ Feed-forward learning tables
- ❌ Gain scheduling
- ❌ FRAM data persistence
- ❌ Adaptive safety margins

**Phase D - Physical UI:**
- ❌ Display rendering (OLED)
- ❌ Rotary encoder input
- ❌ Menu system
- ❌ Real-time graphs
- ❌ Auto-dimming

## ⚠️ CRITICAL SAFETY: 4-Port Solenoid Physics & Duty Limiting

**DO NOT SKIP THIS SECTION. Engine damage risk is real.**

### Understanding Your Control System

**Your MAC 4-port solenoid is a PROPORTIONAL VALVE:**

```
Duty    Top Dome    Bottom Dome    Net Force       Boost Cracking
0%      0 PSI       10 PSI         5+0-10 = -5     Can't make boost
30%     3 PSI       7 PSI          5+3-7 = 1       ~1 PSI
50%     5 PSI       5 PSI          5+5-5 = 5       ~5 PSI
60%     6 PSI       4 PSI          5+6-4 = 7       ~7 PSI (TARGET!)
70%     7 PSI       3 PSI          5+7-3 = 9       ~9 PSI (FAULT!)
100%    10 PSI      0 PSI          5+10-0 = 15     ~15 PSI (DANGER!)

Formula: Boost_cracking = Spring + (Duty × Reg) - ((1-Duty) × Reg)
                        = 5 + Reg × (2×Duty - 1)
```

**CRITICAL:** Only **10% duty margin** between 7 PSI target and 9 PSI fault threshold!

### Dual-Layer Safety System

**Layer 1: Dynamic Duty Limiting (Automatic)**

System calculates maximum safe duty based on measured regulator pressure:

```c
// Runs every control loop iteration
Duty_max = (8.5 - 5.0 + Regulator_PSI) / (2 × Regulator_PSI)

Example with 10 PSI regulator:
Duty_max = (8.5 - 5.0 + 10.0) / 20.0 = 0.675 = 67.5%
```

**This prevents PID saturation at unsafe boost levels - even if PID wants 100%, hardware limits to 67.5%.**

**Layer 2: User Tuning Limit (Manual)**

```cpp
#define MAX_DUTY_CYCLE_INITIAL  0.30f  // START HERE
float g_max_duty_cycle = 0.30f;        // Raised gradually via terminal
```

System uses **minimum of dynamic limit and user limit**.

### The Stakes

- Intake piping failure: ~$1,000
- Overboost → detonation → engine damage: **$15,000-20,000**
- Extra tuning time: 30 minutes
- **700 whp on STOCK INTERNALS = ZERO margin for error**

**Conservative tuning >>> engine rebuild.**

### Incremental Tuning Procedure

**NEVER skip steps to "save time."**

**Setup:**
- Connect laptop via USB serial (115200 baud)
- Stream telemetry: `stream on`
- Watch: `Regulator | Dynamic Duty Limit | User Limit | Actual Duty`

1. **Initial Testing (User Limit = 30%):**
   - System starts at 30% limit (g_max_duty_cycle)
   - Mode: `mode boost`
   - Target: `target 5.0`  (start conservative)
   - Perform 3-5 pulls at moderate throttle
   - Watch telemetry for achieved boost vs. target
   - If NOT reaching 5 PSI target, proceed to step 2

2. **Raise Limit by 5%:**
   - Via terminal: `maxduty 35`  (NO recompile needed!)
   - Repeat pulls at 5 PSI target
   - Monitor for overshoot or excessive boost
   - If stable, raise target: `target 6.0`

3. **Iterate Until Target Achieved:**
   - Keep raising in **5% increments only**
   - Gradually increase target: 5 → 6 → 7 PSI
   - Stop when you can reliably hit 7 PSI
   - Example: If 60% achieves 7 PSI reliably, stop at 65%

4. **Add Safety Margin:**
   - If 60% is sufficient, set final: `maxduty 65`
   - Gives PID headroom without risk
   - Should see duty hover at 55-60% during steady 7 PSI

5. **Document Final Value:**
   - Record final user limit in logbook
   - Note conditions (temperature, altitude, fuel)
   - Save to FRAM (Phase C feature) or update config.h

### Safety Rules

- ✅ **DO:** Start at 30%, raise slowly
- ✅ **DO:** Perform multiple validation pulls at each level
- ✅ **DO:** Stop immediately if boost exceeds 8 PSI
- ✅ **DO:** Monitor serial output during ALL pulls
- ❌ **DON'T:** Jump from 30% to 60% "to save time"
- ❌ **DON'T:** Remove the clamp until Phase C is proven
- ❌ **DON'T:** Tune on the street - use controlled conditions

### What This Protects Against

**Transport delay / inertia overshoot:**
- PID commands duty increase
- Pressure wave takes 100-200ms to propagate
- Boost continues rising even after PID backs off
- Without clamp, could hit 9+ PSI before correction

**Clamp prevents runaway:**
- Even if PID saturates (wants 100% duty), hardware limits to safe max
- Slower tuning, but **guaranteed no catastrophic overshoot**

### Phase C Migration

Once feed-forward learning is active (Phase C), the learned table will provide ~90% of required duty, reducing reliance on the clamp. You can then raise or remove it after the system proves stable over 100+ miles.

**Until then: Keep the clamp. Protect the engine.**

---

## Testing Strategy (No Display)

### Bench Testing
1. **Solenoid Response**
   - Sweep PWM duty 0-100%
   - Measure Ptop, Pbot, ΔPdome
   - Verify linear relationship
   - Log to serial terminal

2. **PID Auto-Tune**
   - Engine off, apply 20% duty step
   - Measure ΔPdome rise time, overshoot
   - Calculate Kp/Ki from IMC method
   - Verify stability in simulation

### On-Car Testing (Serial Monitoring)

**PREREQUISITE:** Read and follow "⚠️ CRITICAL SAFETY: Duty Cycle Tuning" section above.

1. **Phase 1: Duty Cycle Clamp Tuning** ⚠️ **CRITICAL - DO FIRST**
   - Start with MAX_DUTY_CYCLE = 0.30
   - Perform controlled pulls at moderate throttle
   - Incrementally raise clamp in 5% steps
   - Stop when 7 PSI target achievable
   - Add 5-10% safety margin
   - **DO NOT proceed to Phase 2 until this is complete**

2. **Phase 2: Manual Mode Validation**
   - Drive with fixed duty cycles (10%, 20%, 30%)
   - Log: boost achieved, engine response, no faults
   - Verify safe operation across RPM range
   - Confirm no sensor faults or plausibility errors

3. **Phase 3: Closed-Loop Boost**
   - Disable torque following (outer loop off)
   - Command fixed boost targets (2, 4, 6 PSI)
   - Verify inner PID tracks setpoint
   - Tune Kp/Ki for minimal overshoot
   - Ensure duty never hits clamp during steady-state

4. **Phase 4: Torque Following**
   - Enable full cascade control
   - Normal driving, log torque request vs actual
   - Verify boost increases when torque needed
   - Tune outer loop gains
   - Monitor for excessive boost transients

**All diagnostics via serial terminal + laptop in passenger seat.**

## Success Criteria

### ✅ Phase A Baseline (COMPLETE)

- [x] Firmware compiles and runs on STM32F103C8T6
- [x] 100 Hz control loop executes reliably
- [x] Sensor reading with calibration and validation
- [x] PID controller with anti-windup implemented
- [x] Dynamic duty cycle limiting (physics-based)
- [x] Slew rate limiting (pneumatic lag compensation)
- [x] Safety system with fault detection and watchdog
- [x] Interactive terminal UI with 25+ commands
- [x] Four control modes: OFF, MANUAL, BOOST_ONLY, CASCADE
- [x] Telemetry streaming @ 10 Hz
- [x] Flash usage <60%, RAM usage <10%

### 🔄 Phase A Validation (PENDING - Hardware Integration)

**Bench Testing:**
- [ ] Solenoid characterization (verify proportional behavior)
- [ ] Dynamic duty limit calculation validated
- [ ] Slew rate tuning for actual pneumatic response
- [ ] Wastegate force balance measured

**On-Car Testing (BOOST_ONLY mode):**
- [ ] System safely controls boost to within ±0.5 PSI of target
- [ ] No overboost faults during spool-up transients
- [ ] User limit raised from 30% to final value (expected ~60-65%)
- [ ] Sensor plausibility checks catch simulated faults
- [ ] Fail-safe triggers on power loss (wastegates forced open)
- [ ] PID gains provide stable control across RPM range

**When these are proven, proceed to Phase B (OBD2 + torque-following).**

### ❌ Phase B (NOT STARTED)

- [ ] OBD2/UDS communication stack
- [ ] Torque data acquisition (>10 Hz sustained)
- [ ] Outer loop implementation (torque → boost target)
- [ ] Asynchronous torque handling with staleness detection
- [ ] Full cascade control validation
- [ ] Torque-following reduces boost when engine meets demand naturally

## Migration Path to Full System

**Phase B** (after Phase A stable):
- Add OBD2/UDS communication stack
- Implement torque data acquisition (Ford DIDs)
- Add outer loop PID (torque error → boost target)
- Validate cascade control (torque-following boost)

**Phase C** (after Phase B stable):
- Add feed-forward learning tables to FRAM
- Reduce PID activity (coast on learned feed-forward)
- Add gain scheduling if needed for different boost levels
- Optimize for transient response vs steady-state accuracy

**Phase D** (when funded):
- Add display hardware (monochrome OLED recommended)
- Implement UI (boost gauge, fault viewer, config menu)
- Add rotary encoder for menu navigation
- Polish user experience

## Resource Budget (Actual Build Stats)

**STM32F103C8T6 - Phase A Baseline Complete:**
- **Flash: 50.4%** (33,004 bytes / 64 KB) - 49.6% free for OBD2 + learning
- **RAM: 6.8%** (1,396 bytes / 20 KB) - 93.2% free for data logging
- **CPU: ~20-30%** estimated @ 72 MHz (100 Hz control loop + terminal)

**Headroom Available:**
- ✅ 32 KB flash remaining for Phase B (OBD2 stack, outer loop)
- ✅ 19 KB RAM for FRAM buffers, learning maps, data logging
- ✅ Sufficient CPU for UDS periodic broadcast + cascade control

---

**Bottom line**: Phase A is streamlined, achievable, and proves the core concept without UI complexity or resource constraints. Display can be added later when system is proven and budget allows.
