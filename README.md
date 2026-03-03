# SpoolTool - Intelligent Boost Controller

Advanced torque-following boost controller for twin-turbo Ford Mustang GT (2016).

**Current Phase:** Phase A Baseline - Proving core control concept without display

---

## ⚠️ Vehicle & Safety Context - READ THIS FIRST

**Critical Context for Understanding This Project's Design Philosophy:**

### The Vehicle
- **2016 Ford Mustang GT (S550)** - Twin-turbo Coyote 5.0L V8
- **Stock engine internals** (non-built motor)
- **Power Output:**
  - Naturally aspirated: 430+ hp (baseline/"limp mode")
  - With boost (7 PSI): **~700 hp at the wheels** (~850 hp crank)
- **Currently Controlled By:** eBoost2 electronic boost controller (proven safe on this setup)

### Why This Matters

**This engine is at the absolute limit of what stock internals can safely handle.**

- **No forged pistons** - Stock cast pistons can't tolerate detonation
- **No upgraded connecting rods** - Stock rods at their pressure limit
- **No built bottom end** - One overboost event = catastrophic engine failure
- **Replacement cost:** $15,000-20,000 (money not currently available)

**The boost limits are not conservative - they are survival boundaries:**
- **7 PSI** = Maximum safe boost (operational limit)
- **9 PSI** = Overboost fault threshold (2 PSI margin, validated by eBoost2)
- **8.5 PSI** = Dynamic duty limit target (0.5 PSI below fault threshold)
- **10.5 PSI** = Intake piping mechanical failure point (intentional weakest link)

### Design Implications

**Every design decision prioritizes safety over performance:**

1. **Why 7/9 PSI limits are non-negotiable:**
   - eBoost2 has proven these limits safe on this exact setup
   - 10.5 PSI would destroy intake piping (preferred failure mode vs. engine damage)
   - Stock internals have zero margin for detonation

2. **Why we start duty cycle tuning at 30%:**
   - Transport delay + pneumatic inertia can cause overshoot
   - Can't afford to "learn by breaking things"
   - 30 minutes of conservative tuning >>> $15K engine rebuild

3. **Why the design review was so thorough:**
   - Pin conflicts → CAN failure → no torque data → PID saturates → overboost → engine failure
   - Feed-forward errors → wrong duty cycle → overshoot → engine failure
   - Every detail matters when there's zero margin for error

4. **Why SpoolTool must be MORE intelligent than eBoost2:**
   - eBoost2 uses fixed duty tables (safe but requires manual tuning)
   - SpoolTool uses torque-following + learning (adapts to conditions)
   - Must match eBoost2's proven safety while exceeding its intelligence

### The Goal

**Build a boost controller that:**
- ✅ Never exceeds 9 PSI under any circumstances
- ✅ Adapts to changing conditions (temp, altitude, fuel) automatically
- ✅ Reduces boost when engine meets torque demand naturally
- ✅ Learns optimal control without risking the motor during tuning
- ✅ Provides better performance than eBoost2 within the same safe envelope

**We are threading a needle: 700 whp on parts designed for 435 hp NA.**

**Precision is not perfectionism here - it's survival.**

---

## Project Status

**Hardware Platform:** STM32F103C8T6 Blue Pill (HiLetgo)
**Development Stage:** Phase A baseline complete, awaiting hardware integration
**User Interface:** Serial terminal only (display deferred to Phase D)

### What Works Now (Phase A Baseline Complete)
- ✅ Inner loop boost controller (100 Hz, pressure-domain PID)
- ✅ Physics-based dynamic duty limiting (regulator-invariant)
- ✅ Asymmetric slew rate limiting (fast dump, slow build)
- ✅ Comprehensive safety system (8 protection layers)
- ✅ Interactive terminal UI (25+ commands, live telemetry)
- ✅ Four control modes: OFF, MANUAL, BOOST_ONLY, CASCADE (outer loop stub)
- ✅ 50% flash, 7% RAM - plenty of headroom for Phase B
- ✅ Complete design documentation (4700+ lines)
- ✅ Hardware pinouts and wiring diagrams

### Next Steps
1. **Immediate**: Hardware integration (sensors, solenoid, wiring)
2. **Week 1**: Bench testing - solenoid characterization, PID tuning
3. **Week 2-3**: On-car testing - BOOST_ONLY mode validation, user limit tuning
4. **Month 2**: Phase B implementation (OBD2/UDS + torque-following)
5. **Future**: Add feed-forward learning (Phase C) and display (Phase D when funded)

## Quick Start

### Hardware Requirements (Phase A - Inner Loop Only)

**Microcontroller:**
- STM32F103C8T6 Blue Pill (HiLetgo) - $2-3
- ST-Link V2 programmer (optional; USB bootloader only if installed) - $10

**Sensors (4x required):**
- MAP sensor (PA0) - OEM quality (Ford/GM/Bosch) - $40-80
- Regulator pressure (PA1) - Walfront 0-20 PSI - $15
- Dome top (PA2) - Walfront 0-20 PSI - $15
- Dome bottom (PA3) - Walfront 0-20 PSI - $15
- Voltage dividers if needed (5V → 3.3V scaling) - $2

**Solenoid Control:**
- MAC 4-port boost control solenoid - Already owned
- MOSFET driver circuit (IRLZ44N, flyback diode, resistors) - $5

**Power Supply:**
- 12V→3.3V automotive buck (RECOM R-78E3.3-0.5) - $10
- TVS diode for load dump protection (SMBJ18CA) - $1
- Bulk capacitor and bypass caps - $2

**Optional:**
- FRAM module (MB85RC256V) for fault logging - $5

**Total Phase A cost:** ~$120-160

**Phase B Addition (CAN communication):**
- SN65HVD230 CAN transceiver module - $2

### Build Commands

```bash
# Build and upload Phase A boost controller
python3 -m platformio run -e stm32_bluepill --target upload

# Open serial terminal for interactive control
python3 -m platformio device monitor -e stm32_bluepill

# Common terminal commands:
#   help       - Show all commands
#   status     - System status
#   mode boost - Enable BOOST_ONLY mode
#   target 5.0 - Set boost target to 5 PSI
#   stream on  - Live telemetry @ 10 Hz
```

**Phase B (CAN sniffer for UDS reverse engineering):**
```bash
# Build and upload CAN sniffer
python3 -m platformio run -e can_sniffer --target upload
python3 -m platformio device monitor -e can_sniffer

# Capture and analyze CAN traffic
node tools/scripts/capture.js /dev/tty.usbmodem* uds_capture.csv
python3 tools/scripts/analyze_dids.py uds_capture.csv
```

## Project Structure

```
SpoolTool/
├── DESIGN.md                   # Complete 4700-line design spec
├── HARDWARE.md                 # Pin assignments and wiring diagrams
├── PHASE_A_MINIMAL.md          # Phase A scope and testing strategy
├── README.md                   # This file
├── platformio.ini              # Build configuration
│
├── src/
│   ├── main.c                  # STM32F103 entry point (72 MHz, native HAL)
│   └── hal/
│       ├── HAL.h               # Platform-independent interface
│       └── HAL_STM32.c         # STM32F1 HAL implementation (600+ lines)
│
├── tools/
│   ├── sniffer/
│   │   └── src/sniffer.c       # CAN sniffer firmware (UART output, PB8/PB9 CAN)
│   ├── scripts/
│   │   ├── capture.js          # Node.js CAN traffic logger
│   │   └── analyze_dids.py     # Torque channel analysis
│   ├── README.md               # Sniffer setup guide
│   ├── PREFLIGHT.md            # Hardware checklist
│   └── QUICK_REFERENCE.txt     # Pinout cheat sheet for workbench
│
└── include/
    └── stm32f1xx_hal_conf.h    # STM32F1 HAL configuration
```

## Development Phases

### Phase A: Inner Loop Baseline (COMPLETE)
**Goal:** Prove core boost control works with fixed-gain PID before adding torque-following

**Scope:**
- ✅ Sensor reading (4x pressure sensors via ADC)
- ✅ Inner loop PID control (boost→duty @ 100 Hz)
- ✅ Physics-based dynamic duty limiting
- ✅ Slew rate limiting (pneumatic lag compensation)
- ✅ Safety monitoring (overboost, sensor faults, stuck sensors)
- ✅ Hardware fail-safe (power loss forces wastegates open)
- ✅ Serial terminal UI with 25+ commands
- ✅ BOOST_ONLY mode (manually-set boost targets)

**NOT in Phase A (Deferred to Phase B):**
- ❌ OBD2/UDS communication
- ❌ Torque data acquisition
- ❌ Outer loop (torque→boost target)
- ❌ Cascade torque-following control

**NOT in Later Phases:**
- ❌ Display / UI (Phase D - when funded)
- ❌ Feed-forward learning (Phase C)
- ❌ Gain scheduling (Phase C)

**Success Criteria (Hardware Integration Pending):**
- Boost control within ±0.5 PSI of manually-set target
- No false overboost faults during spool-up transients
- Fail-safe triggers correctly on power loss
- PID stable across RPM range in BOOST_ONLY mode
- User duty limit tuned from 30% to final value (~60-65%)

### Phase B: Torque-Following Control
**Goal:** Add OBD2/UDS communication and cascade control for torque-based boost demand

**Adds:**
- OBD2/UDS communication stack
- Periodic broadcast setup (desired brake torque + engine brake torque + RPM)
- Outer loop PID (torque error → boost target @ ~100 Hz async)
- Asynchronous torque data handling with staleness detection
- Full cascade control (torque-following boost)

### Phase C: Feed-Forward Learning & Gain Scheduling
**Goal:** Optimize control through learning and adaptation

**Adds:**
- 2D lookup table: `[Desired_ΔPdome, InputPressure] → PWM_Duty`
- Automatic table population during steady-state operation
- FRAM storage for learned parameters
- Gain scheduling for different boost levels
- Smooth gain transitions to prevent discontinuities

### Phase D: Display & UI (Future - When Funded)
**Goal:** Add professional user interface

**Adds:**
- Monochrome OLED display (128x64 SSD1306) - recommended
- Real-time boost gauge
- Fault viewer and diagnostics
- Configuration menu
- Optional: Color OLED (requires STM32F411 upgrade for more RAM)

## Key Technical Details

**Control Architecture (Phase A - Inner Loop):**
- **Fixed-Gain PID Control**
  - Inner loop only (100 Hz): `BoostError → PWM_Duty`
  - Operates in pressure domain (PSI → PSI)
  - Physics model converts commanded cracking pressure to duty cycle
  - Regulator-invariant (same gains work across 9-13 PSI regulator pressure)
- **Pneumatic System:** Full dome control via 4-port MAC solenoid
  - Complementary control: ΔPdome = Ptop - Pbot
  - Fail-safe: Power loss → wastegates forced open (no boost)

**Phase B Addition - Torque-Following:**
- Outer loop (async ~100 Hz input): `TorqueError → BoostTarget`
- Periodic identifiers for "Desired Brake Torque" and "Engine Brake Torque" (source of truth: `docs/ford_torque_did.md`)
- Asynchronous broadcast listener (non-blocking CAN)
- UDS session + periodic enable (see `docs/ford_torque_did.md`)
- Target: ~100 Hz periodic stream once enabled

**Safety Systems:**
- MAX_BOOST enforcement (7 PSI operational limit)
- OVERBOOST_THRESHOLD (9 PSI critical fault, 2 PSI margin above max)
- Dynamic duty limiting (8.5 PSI target, 0.5 PSI below fault threshold)
- Sensor plausibility checks (range, stuck, cross-validation)
- Watchdog timer (50 ms timeout)
- Brown-out reset (BOR)
- Hardware fail-safe on MOSFET driver

**Hardware Platform:**
- STM32F103C8T6: 72 MHz Cortex-M3, 64KB flash, 20KB RAM
- No hardware FPU (use fixed-point math if float performance insufficient)
- CAN remapped to PB8/PB9; sniffer outputs via UART (PA9/PA10)
- Resource budget (Phase A): 40KB flash / 8KB RAM (plenty of headroom)

## Documentation

- **`DESIGN.md`**: Complete engineering specification
  - System architecture and control theory
  - Hardware design and safety systems
  - Pneumatic physics and force balance
  - Software architecture and state machines
  - UDS reverse engineering procedure

- **`HARDWARE.md`**: Pin assignments and wiring
  - Complete pinout table
  - CAN transceiver wiring diagram
  - Voltage dividers for ADC protection
  - Power supply design

- **`PHASE_A_MINIMAL.md`**: Phase A scope and testing
  - Minimal viable system definition
  - Serial terminal UI commands
  - Bench testing procedures
  - On-car testing strategy
  - Success criteria

- **`tools/QUICK_REFERENCE.txt`**: Workbench cheat sheet
  - CAN sniffer wiring
  - Programming commands
  - Troubleshooting guide

## Engineering Design Review Summary

A comprehensive third-party design review identified:

**Strengths:**
- ✅ Cascade control architecture is textbook-correct
- ✅ Hardware fail-safe design is bulletproof
- ✅ Comprehensive safety systems with defense-in-depth
- ✅ HAL abstraction enables portability and testing
- ✅ Incremental development phases reduce risk

**Critical Fixes Applied:**
- ✅ Removed color display (RAM constraint) → Serial terminal for Phase A
- ✅ Documented resource constraints and mitigation
- ✅ Emphasized UDS timing validation as blocker
- ✅ Noted feed-forward table needs inverse mapping
- ✅ Added pressure-domain PID for regulator-invariant control
- ✅ Implemented asymmetric slew rate limiting (safety-critical)

**Design Review Recommendations Considered:**
- Overboost margin increase to 3-4 PSI: **Not adopted** - retained 2 PSI margin (9 PSI threshold) as validated by eBoost2 on this exact setup. Higher threshold would exceed intake piping mechanical limits (~10.5 PSI).

**Status:** Design approved to proceed with Phase A baseline.

## License

Personal project - not for commercial use.

## Author

Built for a 2016 Ford Mustang GT twin-turbo build.
Developed with Claude Code assistance.

---

**Last Updated:** 2025-12-30
**Project Stage:** Phase A Baseline Complete
**Hardware Status:** Firmware ready for integration testing
