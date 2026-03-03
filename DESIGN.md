# Twin Turbo Boost Controller - Design Document

## 1. System Overview

### 1.1 Purpose
Torque-following boost controller for 2016 Mustang GT twin turbo setup using full dome control and compressed air actuation.

### 1.2 Key Design Principles
- **Torque-following control**: Only produce boost when engine cannot meet torque demand naturally
- **User-friendly configuration**: All parameters expressed in boost pressure (PSI), never duty cycle
- **Self-learning**: Automatically adapts to varying input air pressures
- **Fail-safe design**: Default state forces wastegates open (no boost) on power loss or fault
- **Safety-first**: Hard limits on maximum boost with recoverable overboost fault handling

### 1.3 Control Philosophy
The controller monitors the delta between driver torque demand and actual engine torque output. When the engine cannot produce the requested torque naturally aspirated, the controller progressively closes the wastegates to allow boost buildup. The "aggression" setting controls how quickly the system responds to torque deficits.

---

## 2. Hardware Architecture

### 2.1 Microcontroller
- **Platform**: STM32 Blue Pill
- **Part Number**: STM32F103C8T6
- **Processor**: ARM Cortex-M3 @ 72 MHz
- **Flash**: 64KB (many clones have 128KB)
- **RAM**: 20KB
- **Key Peripherals**:
  - **Hardware CAN controller** (bxCAN) - built-in, requires external transceiver (defaults to PA11/PA12; sniffer remaps to PB8/PB9)
  - **UART** for debug output (PA9/PA10) - sniffer uses UART for reliable logging
  - **12-bit ADC** (up to 16 channels) - adequate for pressure sensors
  - **Multiple hardware timers** for PWM generation
  - **I2C** (2x) - for FRAM and display
  - **SPI** (2x) - for display (alternative to I2C)
  - **USB CDC** - built-in USB serial for debugging (PA11/PA12)
- **Operating Temperature**: -40°C to +85°C (standard grade)
  - Adequate for PNW climate in dash-mounted gauge pod
  - Higher temp-rated versions (-40°C to +105°C) available for future upgrade
- **Advantages**: Very cost-effective ($2-3), automotive-grade rugged, sufficient performance for 100 Hz control loop with fixed-point math, built-in CAN controller
- **Note**: No hardware FPU - use fixed-point arithmetic for PID (Q16.16 format recommended)

### 2.2 Turbo System Configuration

#### Engine Configuration
- V8 engine (2016 Mustang GT 5.0L Coyote)
- Twin turbo setup: one turbo per cylinder bank (4 cylinders each)
- Mid-mount turbo kit

#### Exhaust Path
- Custom turbo manifolds (one per bank)
- External wastegates (not integrated into turbo housing)
- Wastegate dumps plumbed back into exhaust downstream of turbos

#### Intake Path
- Compressed air from each turbo → intercooler (dual inlet, single outlet)
- Intercooler outlet → engine intake manifold
- Blow-off valves (BOV) between turbos and intercooler with manifold vacuum reference

### 2.3 Pneumatic Control System

#### Air Supply
- Source: Air suspension tank and compressor (trunk-mounted)
- Tank pressure: ~150 PSI
- Pressure line routed to front of car
- Regulator: Steps down to ~10 PSI before boost control solenoid

#### 4-Port Boost Control Solenoid (MAC Valve)

**Port Configuration:**
- **Port 1 (Inlet)**: Regulated air supply (~10 PSI)
- **Port 2 (Normally Open)**: Wastegate dome bottom
  - **FAIL-SAFE**: Connected to inlet when de-energized → forces wastegates OPEN
  - No power/fault = wastegates open = no boost
- **Port 3 (Normally Closed)**: Wastegate dome top
  - Connected to inlet when energized → forces wastegates CLOSED
  - Allows boost buildup
- **Port 4 (Exhaust/Vent)**: Atmospheric vent

**PWM Control Behavior (Proportional Valve):**
```
Duty Cycle    Top Dome (Port 3)    Bottom Dome (Port 2)    Net Force*         Boost Cracking**
─────────────────────────────────────────────────────────────────────────────────────────────
0% (OFF)      0 PSI                Reg (10 PSI)            5+0-10 = -5        Forced OPEN
30%           3 PSI                7 PSI                   5+3-7 = 1          ~1 PSI
50%           5 PSI                5 PSI                   5+5-5 = 5          ~5 PSI
60%           6 PSI                4 PSI                   5+6-4 = 7          ~7 PSI
70%           7 PSI                3 PSI                   5+7-3 = 9          ~9 PSI (fault!)
100% (ON)     Reg (10 PSI)         0 PSI                   5+10-0 = 15        ~15 PSI

*Net Force = Spring + Top - Bottom (5 PSI spring, CompGate 40)
**Approximate boost cracking pressure (equal-area diaphragm assumed)

Formula: Top = Duty × Regulator_PSI
         Bottom = (1 - Duty) × Regulator_PSI
         Boost_cracking = Spring + Reg × (2×Duty - 1)
```

**CRITICAL: This is PROPORTIONAL PRESSURE DIVISION, not independent control:**
- The solenoid divides input pressure proportionally across top and bottom domes
- As duty increases: Ptop ↑, Pbot ↓ (inverse, complementary relationship)
- Top + Bottom ≈ Regulator pressure (constant)
- **Very narrow operating window**: Only 10% duty margin between 7 PSI target and 9 PSI fault
- Cannot independently set arbitrary (Ptop, Pbot) combinations

#### CRITICAL PHYSICS GOTCHA: The Knife-Edge Effect

**The fundamental issue with 4-port proportional control:**

At 50% duty, you're at the **neutral point** where dome forces cancel:
```
Duty = 50%
  Top dome:    0.50 × 10 PSI = 5 PSI
  Bottom dome: 0.50 × 10 PSI = 5 PSI
  Net ΔPdome:  5 - 5 = 0 PSI

Wastegate cracking = Spring + ΔPdome = 5 + 0 = 5 PSI
```

**This creates a "knife-edge" control region:**

| Duty Range | Top Dome | Bottom Dome | ΔPdome | Effect on Wastegate | Control Authority |
|------------|----------|-------------|--------|---------------------|-------------------|
| **< 50%** | < 5 PSI | > 5 PSI | **Negative** | Actively helping gate OPEN (fighting spring) | High gain |
| **= 50%** | 5 PSI | 5 PSI | **Zero** | Spring only (neutral point) | Maximum sensitivity |
| **> 50%** | > 5 PSI | < 5 PSI | **Positive** | Actively helping gate CLOSE (adding to spring) | High gain |

**Operating Point Analysis:**
```
Target: 7 PSI boost @ 60% duty
  Top:    6 PSI
  Bottom: 4 PSI
  ΔPdome: +2 PSI (above knife-edge)
  Boost:  5 + 2 = 7 PSI ✓

Fault:  9 PSI boost @ 70% duty
  Top:    7 PSI
  Bottom: 3 PSI
  ΔPdome: +4 PSI
  Boost:  5 + 4 = 9 PSI ✗ FAULT

Margin: Only 10% duty = 2 PSI ΔPdome between target and fault
```

**Why This Makes Safety Mechanisms STRUCTURAL, Not Optional:**

1. **Dynamic Duty Limiting is NECESSARY:**
   - Without it, PID saturation at high duty (>70%) puts you far above the knife-edge
   - Small disturbances create large boost swings
   - Physics-based limit ensures you never exceed safe ΔPdome even if PID saturates
   - **This is not a nice-to-have - it's the only thing preventing runaway boost**

2. **Slew Rate Limiting is NECESSARY:**
   - Crossing through 50% duty rapidly causes control reversal
   - Fast duty changes near knife-edge → massive boost rate-of-change
   - Pneumatic lag + high gain region = guaranteed overshoot without slew limiting
   - **Asymmetric slew is critical: dumping boost fast is safe, building boost fast is not**

3. **PID Anti-Windup is NECESSARY:**
   - High gain region means integrator can wind up quickly
   - Saturated integrator + knife-edge sensitivity = overshoot disaster
   - **Conditional integration prevents windup in high-sensitivity region**

**This architecture is inherently "knife-edge"** - small duty errors near your operating point (60-70%) have amplified effects. The safety layers aren't paranoia, they're **structural requirements** to make proportional valve control work safely.

**Alternative architectures that avoid knife-edge:**
- Independent top/bottom pressure regulators (eliminates complementary constraint)
- 3-port solenoid with boost reference to bottom dome (traditional approach)
- Electronic wastegate (servo-controlled, no pneumatics)

**Why we chose this anyway:** Simplicity, fail-safe behavior (0% duty = gates open), no boost reference plumbing.

#### Full Dome Control Physics

Unlike traditional boost controllers that reference manifold pressure to the wastegate actuator, this system uses compressed air to control both sides of the wastegate diaphragm via a single 4-port solenoid in complementary mode.

**Wastegate Force Balance:**
```
Closing Forces (keep wastegate valve closed):
  - Spring preload (constant, ~5-10 PSI equivalent)
  - Ptop × Diaphragm_Area (pneumatic assist to close)

Opening Forces (push wastegate valve open):
  - Pbot × Diaphragm_Area (pneumatic force to open)
  - Exhaust backpressure × Valve_Area (exhaust pushes valve open)

Net Closing Force = Spring_Preload + (Ptop × Area) - (Pbot × Area) - Exhaust_Force
                  = Spring_Preload + (ΔPdome × Area) - Exhaust_Force

Where: ΔPdome = Ptop - Pbot (our control variable)

Wastegate state:
  - ΔPdome > (Exhaust_Force - Spring_Preload) / Area → CLOSED (boost)
  - ΔPdome < (Exhaust_Force - Spring_Preload) / Area → OPEN (no boost)
```

**Key insight:** Spring preload is a constant CLOSING force. To open wastegates against the spring, we need Pbot > Ptop + Spring_equivalent.

**Why Measure Both Top AND Bottom?**

Even though control is complementary (not independent), measuring both pressures provides:

1. **Direct ΔPdome calculation**: `ΔPdome = Ptop - Pbot`
   - This is the actual control variable affecting wastegate position
   - Feed-forward targets ΔPdome, not absolute pressures

2. **Input pressure monitoring**: `Pavg = (Ptop + Pbot) / 2`
   - Detect regulator failure or air supply loss
   - Both pressures low → lost input air

3. **Solenoid fault detection**:
   - Expected: Ptop + Pbot ≈ constant (≈ input pressure)
   - Both high → solenoid stuck
   - Both low → lost input or stuck venting
   - Ptop > Input → impossible, sensor fault
   - Pbot > Input → impossible, sensor fault

4. **Calibration/learning**:
   - Learn relationship: [Duty%, InputPressure] → ΔPdome
   - Compensate for solenoid non-linearities and flow restrictions

**Key Capabilities:**
- **Pre-spool**: Can close wastegates (ΔPdome > threshold) before engine generates boost
- **Position control**: ΔPdome directly controls wastegate position, independent of manifold pressure
- **Fail-safe**: Power loss → duty=0% → Pbot=max, Ptop=0 → ΔPdome large negative → wastegate forced OPEN

### 2.4 Sensors

**Physical Sensors:**

| Sensor | Type | Range | Location | Purpose |
|--------|------|-------|----------|---------|
| Input Pressure | Gauge | 0-15 PSI | Between regulator and solenoid | Monitor available control air pressure |
| Dome Top Pressure | Gauge | 0-15 PSI | Solenoid to wastegate dome top | Closing force component (with spring) |
| Dome Bottom Pressure | Gauge | 0-15 PSI | Solenoid to wastegate dome bottom | Opening force component |
| Manifold Pressure | Absolute | -14.7 to +14.7 PSIG (0-30 PSIA) | Intake manifold | Primary safety limit, boost measurement |

**Derived Measurements (calculated in firmware):**

| Variable | Formula | Purpose |
|----------|---------|---------|
| **ΔPdome** | `Ptop - Pbot` | **PRIMARY CONTROL VARIABLE**: Wastegate position control |
| Boost (gauge) | `MAP - 14.7 PSIA` | Convert absolute pressure to gauge pressure (PSI boost) |
| Dome Average | `(Ptop + Pbot) / 2` | Input pressure health check, solenoid fault detection |

**Critical Design Point:**
- **ΔPdome is the actual control variable**, not Ptop or Pbot individually
- Feed-forward, PID, and learning all operate on ΔPdome
- Wastegate position ≈ f(ΔPdome, Spring_Preload, Exhaust_Pressure)

**Sensor Interface:**
- **Output**: Generic 5V analog sensors (0-5V output proportional to pressure)
- **ADC Input**: STM32F103C8T6 uses 3.3V logic, ADC range is 0-3.3V
- **Voltage Divider**: Required to step down 5V sensor output to safe 3.3V max
  - Typical: 2kΩ / 3.3kΩ resistor divider (or similar ratio)
  - Formula: V_out = V_in × (R2 / (R1 + R2))
  - 5V input → 3.09V output with 2k/3.3k divider
- **ADC Resolution**: STM32F103 has 12-bit ADC (4096 counts, ~0.8mV resolution)
- **Calibration**: Map ADC counts to PSI via lookup table or linear equation
  - Store calibration offsets and gains in FRAM
  - Support for zero-point and span calibration

**Note**: Gauge pressure sensors read zero at atmospheric pressure. Absolute pressure sensor reads actual pressure (vacuum = below 14.7 PSIA, boost = above 14.7 PSIA).

### 2.5 CAN Transceiver
- **Part Number**: SN65HVD230
- **Type**: 3.3V CAN transceiver (TI/Texas Instruments)
- **Interface**: Connects STM32's bxCAN peripheral to physical CAN bus
- **Speed**: Supports up to 1 Mbps (automotive HS-CAN is 500 kbps)
- **Protection**: Built-in ESD protection, thermal shutdown, bus fault protection
- **Power**: 3.3V logic (matches STM32), low standby current
- **Pinout**:
  - **TXD** → STM32 CAN_TX (PB9, remapped)
  - **RXD** → STM32 CAN_RX (PB8, remapped)
  - **CANH** → OBD2 Pin 6 (CAN High)
  - **CANL** → OBD2 Pin 14 (CAN Low)
  - **VCC** → 3.3V
  - **GND** → Ground
- **Termination**:
  - **OBD2 Port Connection (Typical):** DO NOT terminate - automotive CAN bus is already terminated by ECU (typically 120Ω)
  - **Harness Splice (Advanced):** May need termination if tapping mid-harness and positioned at bus endpoint - consult wiring diagram
  - **Default:** Leave termination jumper DISABLED on SN65HVD230 module for OBD2 connection
- **Module**: Pre-made SN65HVD230 breakout boards available (~$2-3) or design into custom PCB

### 2.6 Non-Volatile Storage (FRAM)
- **Part Number**: MB85RC256V
- **Type**: 32KB (256 Kbit) Ferroelectric RAM
- **Interface**: I2C (400 kHz Fast Mode supported)
- **I2C Address**: 0x50 (factory default, configurable via address pins)
- **Key Advantages over EEPROM/Flash**:
  - **Unlimited write endurance**: No wear-out (vs. 100K-1M cycles for EEPROM)
  - **Fast writes**: ~150µs per byte (vs. 5-10ms for EEPROM)
  - **Symmetric read/write**: No erase cycles needed
  - **Low power**: Minimal standby current
  - **Data retention**: 10+ years without power
- **Use Cases**:
  - Adaptive PID gain lookup tables (frequently updated)
  - Feed-forward compensation tables (continuous learning)
  - Calibration data (sensor offsets, PWM mappings)
  - User configuration (MAX_BOOST, aggression, thresholds)
  - Fault logs and event history
  - Overboost learning corrections (safety margins, gain detuning)
- **Memory Map** (preliminary):
  ```
  Address Range    | Size    | Contents
  -----------------|---------|------------------------------------------
  0x0000 - 0x00FF  | 256 B   | Configuration (boost limits, aggression, flags)
  0x0100 - 0x01FF  | 256 B   | Sensor calibration (offsets, gains, zero-points)
  0x0200 - 0x02FF  | 256 B   | System characterization data (time constants, dynamics)
  0x0300 - 0x1FFF  | 7.25 KB | Adaptive PID gain tables (3D lookup: [Pressure, RPM, Boost])
  0x2000 - 0x3FFF  | 8 KB    | Feed-forward compensation table (2D: [Desired, Input])
  0x4000 - 0x5FFF  | 8 KB    | Overboost learning data (safety margins, rate limits)
  0x6000 - 0x7FFF  | 8 KB    | Fault log circular buffer (timestamps, conditions, actions)
  ```
- **Write Strategy**:
  - Configuration: Write immediately on user change
  - Learning tables: Batch updates every 5-10 seconds during operation
  - Fault logs: Write immediately on fault detection
  - Wear leveling not required (FRAM has no write limit)

### 2.7 OBD2 Interface
- **Connection**: OBD2 port (2016 Mustang GT has high-speed CAN bus)
- **Verified from HPTuners Logs**:
  - HPTuners achieves ~15 Hz polling 60+ channels simultaneously
  - Polling only 2-3 critical parameters should achieve higher rates
  - Torque data confirmed available and updates continuously
  - **Source of truth for torque data format/scaling**: `docs/ford_torque_did.md`

- **Critical Parameters** (minimum required):
  - **Desired Brake Torque**: ECU target torque after traction/stability interventions
  - **Engine Brake Torque**: ECU model-based estimate of flywheel torque (HPTuners channel 19057)
  - **Engine RPM**: For learning tables and operating point determination
  - **Units**: lb·ft (pound-feet) for torque values
  - **Reference**: `docs/ford_torque_did.md` for latest mapping and validation

  **Control Logic**: `TorqueError = DesiredBrake - EngineBrake`
  - If positive: Engine cannot meet ECU's target → Enable boost
  - If zero/negative: Engine meeting or exceeding target → No boost needed
  - **Critical**: Using Desired Brake Torque (not raw driver demand) means we work WITH factory traction/stability control, not against it

- **Additional Parameters** (if polling budget allows):
  - Throttle position (for diagnostics)
  - MAF (mass airflow) - backup torque estimation
  - Engine coolant temperature (cold-start safety limits)
  - Intake air temperature (air density correction)

- **UDS Periodic Broadcast - ASYNCHRONOUS DESIGN**:
  - **Reference**: `docs/ford_torque_did.md` for the current UDS sequence and CAN IDs

  **Realistic Timing Expectations:**
  - **Observed rate**: ~100 Hz (10 ms) once periodic stream is enabled
  - **Degraded acceptable**: 20-50 Hz; plan for jitter and dropouts
  - **Constraint**: ECU periodic stream timing, not CAN bandwidth
  - Startup depends on diagnostic session + periodic enable sequence (0x10/0x2C/0x2A)

  **Asynchronous State Estimation:**
  - Torque data is an **asynchronous setpoint input**, not synchronous feedback
  - OBD2Manager runs non-blocking session setup then listens for broadcasts
  - Control loop (100 Hz) consumes torque updates when available
  - Timestamped torque data with staleness detection

  **Staleness Handling:**
  - Track timestamp of last valid torque update
  - If age > 150ms: Enter conservative fallback mode
    - Option 1: Exponential decay of torque error (τ = 50ms)
    - Option 2: Switch to MAP-based proxy setpoint
    - Option 3: Hold last value with reduced aggression
  - If age > 500ms: Fault condition, disable torque-following

  **Implementation Pattern:**
  ```cpp
  struct TorqueData {
      float desiredTorque;
      float actualTorque;
      uint32_t timestamp;  // micros()
      bool valid;
  };

  // OBD task: session setup + periodic enable, then listen for broadcasts
  // Control loop: consumes latest when available, handles staleness
  ```

  **Why This Works:**
  - Pneumatic plant time constant: 200-500ms
  - Turbo spool dynamics: 500ms-2s
  - Torque setpoint updates at ~100 Hz are adequate for a system that can't respond faster than ~5 Hz
  - Control loop runs 100 Hz on pressure sensors (fast feedback)
  - Torque error updates asynchronously (slow setpoint)

- **Critical Implementation Task**:
  - **Phase 1: Characterize periodic stream timing in vehicle** (see `docs/ford_torque_did.md`)
  - Measure effective broadcast rate and jitter under realistic bus load
  - Test with HVAC, audio, instrument cluster active
  - Verify sustained periodic broadcast rate achievable
  - Determine if diagnostic session 0x03 required and overhead
  - **Phase 2: Verify decoding + scaling**
  - Validate 0x6A0/0x6A1 decoding and scaling against HPTuners logs
  - See `docs/ford_torque_did.md` for the current mapping and validation data

### 2.8 Output
- **PWM Signal**: STM32 → 4-port boost control solenoid
- **Solenoid**: MAC 4-port pneumatic valve
- **PWM Frequency**: 25-30 Hz (configurable, 30 Hz default)
  - Standard for MAC solenoids used in boost control
  - Fast enough for responsive control
  - Slow enough to minimize solenoid wear and heat
- **Duty Cycle Range**: 0-100%
  - 0% = Fully de-energized = Dome bottom pressurized = Wastegates OPEN
  - 100% = Fully energized = Dome top pressurized = Wastegates CLOSED
- **Implementation**: STM32 hardware timer (TIM2/TIM3/TIM4) for precise PWM generation
  - STM32F103 has multiple 16/32-bit timers capable of PWM output
  - Frequency and duty cycle fully configurable via timer registers
- **Driver Circuit**: Logic-level N-channel MOSFET (IRLZ44N) for **low-side switching**
  - PWM signal from STM32 GPIO → Gate resistor (220Ω) → MOSFET gate
  - 10kΩ pull-down resistor on gate (fail-safe: OFF when MCU resets)
  - Solenoid between 12V supply and MOSFET drain
  - MOSFET source connected to ground
  - Flyback diode across solenoid coil for inductive spike protection

### 2.9 Power Supply

#### Power Source
- **Source**: Ignition-switched 12V from power distribution panel (rear seat area)
  - Automatically powers up when ignition is on
  - Automatically shuts down when car is off (no battery drain)
  - Dedicated circuit, does not share OBD2 fuse
- **Input Voltage Range**: Must handle automotive transients
  - Normal operation: 12-14.5V (engine running)
  - Cranking sag: 6-9V (starter motor load)
  - Load dump: Up to 100V+ (alternator disconnects under load)
  - ISO 7637-2 and ISO 16750-2 compliance recommended

#### 3.3V DC/DC Converter (STM32 and Peripherals)

**Automotive-Rated Options:**

1. **RECOM R-78E3.3-0.5** (Recommended)
   - Input: 6.5-42V (handles crank brownout and load dump)
   - Output: 3.3V, 500mA
   - Efficiency: 91% typical
   - Protection: Thermal shutdown, short-circuit, over-current
   - Automotive qualification: AEC-Q200 compliant
   - Dropout: Operates down to 6.5V input
   - Pin-compatible with LM78xx footprint
   - Cost: ~$10-15

2. **TRACO POWER TSR 1-2433** (Alternative)
   - Input: 6-36V
   - Output: 3.3V, 1A
   - Efficiency: 96% typical
   - Protection: Short-circuit, thermal shutdown
   - Low ripple and noise
   - SIP-3 package
   - Cost: ~$8-12

3. **Texas Instruments LMR33630** (IC-based, highest performance)
   - Input: 3.8-36V (requires pre-regulation for load dump)
   - Output: 3.3V, 3A capability
   - Efficiency: 95%+ across load range
   - Protection: Overcurrent, thermal shutdown, UVLO
   - Requires external components (inductor, caps)
   - Cost: ~$2-3 (IC only, add $5 for passives)

**NOT Recommended:**
- ❌ LM2596 hobby modules (not automotive-qualified, unknown PCB quality)
- ❌ AMS1117 linear regulators (cannot handle 6V crank brownout)
- ❌ Generic eBay/Amazon buck converters (no thermal protection, EMI issues)

**Selected Solution: RECOM R-78E3.3-0.5**
- Drop-in replacement for linear regulators
- Wide input range handles all automotive transients
- AEC-Q200 automotive qualification
- No external components needed beyond input/output caps

#### STM32 Brown-Out Reset (BOR) Configuration

**Critical Requirement**: Ensure clean reset during voltage sags to prevent undefined behavior.

```cpp
// STM32F103 BOR Configuration (set via option bytes)
// BOR Level 3: Reset if VDD < 2.7V (recommended)
// BOR Level 2: Reset if VDD < 2.4V
// BOR Level 1: Reset if VDD < 2.1V
// BOR OFF: No brown-out detection (DANGEROUS - DO NOT USE)

// PlatformIO configuration in platformio.ini:
board_fuses.BOR_LEVEL = 3

// Or set via STM32CubeProgrammer / st-flash
```

**Brownout Behavior:**
- If 12V input sags below RECOM's 6.5V threshold during cranking:
  - 3.3V output will dropout (RECOM can't regulate)
  - VDD will fall below 2.7V → BOR triggers hard reset
  - **CRITICAL**: All GPIO default to high-impedance on reset
  - PWM output goes to 0% (MOSFET gate pulled low via 10kΩ resistor)
  - Solenoid de-energizes → wastegates forced open (fail-safe)

**Testable Requirement:**
```
REQUIREMENT: Brownout Fail-Safe
- Condition: Input voltage drops to 6V for 100ms
- Expected: STM32 resets cleanly within 50ms, PWM = 0%, solenoid OFF
- Test: Variable power supply, scope on PWM pin and RESET pin
- Pass criteria: No glitches on PWM, clean reset pulse, solenoid current = 0A
```

#### Display Power
- **SSD1351 OLED**: Requires 3.3V logic and power (compatible with STM32 rail)
- **No separate 5V rail needed** (SSD1351 is 3.3V native)

#### MAC Solenoid Power
- **Source**: 12V direct from power distribution panel (before buck converter)
- **Switched via**: Logic-level N-channel MOSFET (IRLZ44N)
- **PWM Control**: STM32 GPIO → Gate resistor (220Ω) → MOSFET gate
- **Fail-Safe**: 10kΩ pull-down resistor on gate ensures OFF state during reset/brownout
- **Typical Current**: 0.5-2A (PWM averaged, depends on duty cycle and valve impedance)
- **Flyback Protection**: 1N5819 Schottky diode (cathode to +12V, anode to drain)

#### Total Current Budget
- STM32 + peripherals: ~150mA @ 3.3V
- SSD1351 OLED: ~100mA @ 3.3V (max brightness)
- MAC Solenoid: 0-2A @ 12V (PWM, directly from 12V rail)
- **3.3V Rail Total**: 250mA (well within RECOM R-78E's 500mA capability)
- **12V Rail Total**: 0.5-2.5A (5A fuse provides adequate headroom)

#### Fusing and Protection
- **Main Fuse**: 5A ATO/ATC blade fuse in distribution panel
- **Protects against**: Wiring shorts, solenoid fault, MOSFET failure
- **Coordination**: Fuse blows before wiring harness damage (~10-15A trip current)

### 2.10 Electrical Protection Circuits

Automotive electrical systems are harsh environments with voltage transients, EMI noise, and extreme conditions. Multiple layers of protection are essential. All protection must meet ISO 7637-2 (transient immunity) and ISO 16750-2 (electrical loads) requirements.

#### Power Input Protection (12V from Distribution Panel)

**Automotive Electrical Hazards:**

| Event | Voltage | Duration | Cause |
|-------|---------|----------|-------|
| Normal operation | 12-14.5V | Continuous | Battery + alternator |
| Cranking brownout | 6-9V | 0.5-3s | Starter motor inrush (200-400A) |
| Cranking recovery surge | 18-24V | 50-200ms | Alternator regulation overshoot |
| Load dump (worst case) | 60-120V | 100-400ms | Battery disconnects while alternator charging |
| Relay/solenoid transients | ±50-100V | <10µs | Inductive spike from nearby loads |
| Jump-start reverse polarity | -12V | Until noticed | User error |

**ISO 7637-2 Test Pulses Required:**
- **Pulse 1**: -100V for 2ms (inductive switching, negative spike)
- **Pulse 2a**: +50V for 50ms (relay opening while energized)
- **Pulse 3a/3b**: ±100V for 90µs (inductive switching)
- **Pulse 4**: -7V for 100ms (starter motor dropout)
- **Pulse 5a**: +87V for 400ms (load dump, 12V system)

**Multi-Layer Protection Circuit:**
```
12V Supply from Distribution Panel
    ↓
[Fuse: 5A ATO] ← Primary overcurrent protection
    ↓
[TVS Diode: SMBJ18CA] ← FIRST LINE: Clamps load dump to 18V
    ↓ (suppressed to max 18V)
[Reverse Polarity: P6KE18CA] ← Bidirectional TVS handles both polarities
    ↓
[Bulk Capacitor: 220µF/35V low-ESR] ← Energy storage for cranking sag
    ↓
[RECOM R-78E3.3-0.5] ← Automotive buck converter (see Section 2.9)
    ↓ (regulated 3.3V)
[Ceramic Bypass: 10µF + 0.1µF] ← HF noise filtering
    ↓
STM32 VDD (3.3V power pin)

[MAC Solenoid Branch]
12V Supply (before TVS) → [MOSFET Driver Circuit] → Solenoid
```

**Component Specifications:**

1. **TVS Diode - SMBJ18CA** (Bidirectional, DO-214AA SMB package)
   - **Standoff voltage**: 18V (allows normal 12-14.5V operation)
   - **Breakdown voltage**: 20V minimum
   - **Clamping voltage**: 29V @ 17.8A peak current (well below RECOM's 42V max)
   - **Peak pulse power**: 600W for 10/1000µs waveform
   - **Handles**: ISO 7637-2 Pulse 5a (load dump) by clamping 100V+ down to 29V
   - **Bidirectional**: Also clamps negative spikes (Pulse 1, reverse polarity transients)
   - **Placement**: As close to power input connector as possible
   - Cost: ~$0.50-1.00

   **Why this works:**
   - Load dump (100V) → TVS conducts heavily → clamps to 29V
   - RECOM R-78E input max is 42V → 29V is safe with margin
   - Normal 14.5V operation → TVS off (standoff = 18V > 14.5V)

2. **Bulk Capacitor - 220µF/35V Electrolytic** (low-ESR aluminum or polymer)
   - **Voltage rating**: 35V minimum (handles clamped transients with margin)
   - **Capacitance**: 220µF (provides ~3ms hold-up at 250mA during cranking sag)
   - **ESR**: <100mΩ preferred (better transient response)
   - **Type**: Low-ESR aluminum polymer or Panasonic FM/FR series
   - **Purpose**:
     - Smooths cranking brownout (6V input → slower dropout)
     - Provides inrush current for RECOM startup
     - Filters low-frequency alternator ripple (~100-400Hz)
   - **Placement**: Within 1" of RECOM input pins
   - Cost: ~$1-2

3. **Ceramic Bypass Capacitors**
   - **10µF/16V X7R** on RECOM output (bulk decoupling)
   - **0.1µF/25V X7R** on STM32 VDD pins (high-frequency decoupling)
   - **Placement**:
     - 10µF within 0.5" of RECOM output
     - 0.1µF within 0.1" of each STM32 VDD pin (distributed across all power pins)
   - **Purpose**: Filter switching noise from buck converter

4. **Fuse - 5A ATO Blade Fuse**
   - **Type**: Automotive blade fuse (ATO or ATC standard)
   - **Rating**: 5A nominal
   - **Blow characteristics**: ~15A for 1 second, ~10A for 10 seconds
   - **Purpose**: Protects wiring harness from shorts, solenoid faults, MOSFET failure
   - **Coordination**: Sized to protect 14-18 AWG wiring (30A+ capacity)

**Alternative: Ideal Diode for Reverse Polarity Protection**

For zero voltage drop and better efficiency:

```
P-Channel MOSFET Circuit (Optional Advanced Protection):

12V Supply ────┬──── [Zener 15V] ────┐
               │                     │
          [Gate] P-FET (SQJ407EP)    │
               │                     │
          [Source]                   │
               ↓                     │
         Protected 12V ──────────────┘
         (to TVS and rest of circuit)

- Normal polarity: Gate pulled low via Zener, FET ON, ~0V drop
- Reverse polarity: FET body diode blocks, gate-source protected by Zener
- Zero voltage drop vs 0.4V for Schottky
```

**Cost/Complexity Trade-off:**
- **Schottky diode (SS34)**: $0.50, simple, 0.4V drop acceptable for this application
- **P-FET ideal diode**: $2-3 (FET + Zener + resistors), complex, saves 0.4V
- **Recommendation**: Use Schottky unless every milliwatt counts

**Testable Requirements:**

```
REQUIREMENT 1: Load Dump Survival
- Test: Apply ISO 7637-2 Pulse 5a (100V, 400ms) to 12V input
- Expected: System continues operating, no damage, 3.3V rail stable
- Measurement: Scope shows voltage clamped to <30V at input, 3.3V rail <±5% ripple

REQUIREMENT 2: Cranking Brownout Operation
- Test: Drop 12V input to 6V for 2 seconds, then return to 14V
- Expected: System resets cleanly via BOR, PWM = 0% during brownout, resumes after
- Measurement: STM32 resets at VDD ~2.7V, PWM stays 0%, solenoid current = 0A

REQUIREMENT 3: Reverse Polarity Protection
- Test: Apply -12V to input for 10 seconds
- Expected: No damage, no current flow, system does not operate
- Measurement: Input current <1mA (TVS leakage only), no smoke, no component heating

REQUIREMENT 4: Fuse Coordination
- Test: Short solenoid output to ground
- Expected: 5A fuse blows within 1 second, no wiring damage
- Measurement: Fuse blows, wiring temperature <80°C
```

#### MOSFET Driver Circuit Protection

**The Problem:**
- Solenoid is inductive load → generates voltage spike when turned off
- Can destroy MOSFET if not protected
- PWM switching can cause gate ringing/oscillation
- **CRITICAL**: Must fail-safe (solenoid OFF) during brownout, reset, or MCU fault

**Fail-Safe Protection Circuit:**
```
                                    12V Supply (Raw, before buck converter)
                                         ↓
                                    [Solenoid Coil]
                                         ↓
                                    [Flyback Diode: 1N5819]
                                    (Cathode to 12V,
                                     Anode to Drain)
                                         ↓
STM32 GPIO (3.3V PWM, 30 Hz) ───> [Gate Resistor: 220Ω] ──┬──> MOSFET Gate (IRLZ44N)
                                                           │         ↓
                                    [Pull-Down: 10kΩ] ────┘    MOSFET Drain
                                    (to Ground)                      ↓
                                                              MOSFET Source
                                                                     ↓
                                                                  Ground

FAIL-SAFE LOGIC:
- Normal: GPIO drives gate HIGH (3.3V) → MOSFET ON → Solenoid energized
- Reset/Brownout: GPIO high-impedance → 10kΩ pulls gate LOW → MOSFET OFF → Solenoid de-energized
- Fault/Crash: GPIO stuck/floating → 10kΩ pulls gate LOW → MOSFET OFF → Solenoid de-energized
```

**Component Specifications:**

1. **Logic-Level N-Channel MOSFET**: IRLZ44N (Infineon/International Rectifier)
   - **Type**: Enhancement mode, logic-level threshold
   - **Vgs(th)**: 1-2V (fully enhanced at 3.3V gate drive)
   - **Vds**: 55V (handles automotive transients with margin)
   - **Id**: 47A continuous (massive overkill for 2A solenoid, ensures cool operation)
   - **Rds(on)**: 0.022Ω @ Vgs=5V, ~0.035Ω @ Vgs=3.3V
   - **Power dissipation**: P = I²R = (2A)² × 0.035Ω = 0.14W (no heatsink needed)
   - **Package**: TO-220 (easy to solder, robust)
   - Cost: ~$1-2

   **Alternative**: IRL540N (100V Vds, more margin for transients, same logic-level performance)

2. **Gate Series Resistor**: 220Ω, 1/4W metal film
   - **Primary purpose**: Limits STM32 GPIO current during gate charging
   - **Secondary purpose**: Dampens gate ringing/oscillation (RLC damping)
   - **EMI benefit**: Slows rise/fall time to ~500ns (reduces high-frequency switching noise)
   - **Placement**: Within 0.5" of STM32 GPIO pin
   - **GPIO current**: ~(3.3V - 2V) / 220Ω = 6mA (well within STM32's 25mA limit)

3. **Gate Pull-Down Resistor**: 10kΩ, 1/4W (CRITICAL - NOT OPTIONAL)
   - **Function**: **SAFETY-CRITICAL FAIL-SAFE COMPONENT**
   - **Normal operation**: GPIO drives 3.3V → current through 10kΩ is 0.33mA (negligible)
   - **Brownout/Reset**: GPIO goes high-impedance → 10kΩ pulls gate to 0V → MOSFET OFF
   - **MCU crash/fault**: GPIO stuck/floating → 10kΩ pulls gate to 0V → MOSFET OFF
   - **Power-up**: Gate starts at 0V (MOSFET OFF) until firmware initializes GPIO
   - **Discharge time**: Gate capacitance (~1nF) × 10kΩ = 10µs time constant (very fast turn-off)
   - **This resistor ensures solenoid CANNOT energize unless firmware actively commands it**
   - **Placement**: Within 0.5" of MOSFET gate pin, direct path to ground

   **Why 10kΩ value:**
   - Low enough: Pulls gate firmly to ground against noise (10kΩ vs gate impedance ~100MΩ)
   - High enough: Doesn't load GPIO when driving high (0.33mA negligible vs 220Ω series current)
   - Standard value: E12 series, readily available

4. **Flyback Diode**: 1N5819 (Schottky, DO-41 package)
   - **Type**: Schottky (fast recovery, low forward drop)
   - **Forward current**: 1A continuous (matches solenoid current)
   - **Reverse voltage**: 40V (handles 12V system with margin)
   - **Forward drop**: 0.6V @ 1A (vs 0.7V for standard diode, less power dissipation)
   - **Recovery time**: <10ns (Schottky advantage over 1N4004's ~µs recovery)
   - **Critical orientation**: Cathode to +12V supply, Anode to MOSFET drain
   - **Function**: When MOSFET turns OFF, solenoid inductance tries to maintain current
     - Current flows through diode back to +12V supply (energy recirculation)
     - Without diode: Inductive spike can reach hundreds of volts → destroys MOSFET
   - **Placement**: Physically close to solenoid terminals (<2" wire length)

   **Alternative**: 1N4004 (slower, but adequate for 30 Hz PWM; Schottky preferred)

**Brownout Fail-Safe Verification:**

The combination of pull-down resistor + hardware design ensures solenoid CANNOT be energized unless:
1. 12V supply is present (solenoid needs power)
2. 3.3V rail is stable (STM32 operating normally)
3. STM32 firmware actively drives GPIO HIGH

**Failure modes that result in SAFE STATE (solenoid OFF):**
- ✓ Power loss → 12V and 3.3V both drop → Solenoid de-energizes (no power)
- ✓ Brownout → 3.3V drops → STM32 resets → GPIO high-Z → Pull-down activates → MOSFET OFF
- ✓ Firmware crash → GPIO stops toggling → Pull-down keeps MOSFET OFF (or last state)
- ✓ GPIO stuck LOW → MOSFET OFF (safe)
- ✓ GPIO stuck HIGH → MOSFET ON (not safe, but requires active drive failure)

**Additional Safety in Firmware:**
```cpp
// In STM32 initialization (before main loop):
void HAL_InitPWM(uint8_t pin, uint16_t freq) {
    // CRITICAL: Set output LOW before configuring as output
    // This prevents glitch during pinMode() call
    digitalWrite(pin, LOW);      // Ensure LOW state first
    pinMode(pin, OUTPUT);         // Then configure as output
    digitalWrite(pin, LOW);       // Redundant safety write
    analogWriteFrequency(freq);
    analogWrite(pin, 0);          // Start with 0% duty
}

// In watchdog reset handler:
void HAL_WatchdogReset() {
    // Force PWM to 0% before reset
    digitalWrite(PWM_PIN, LOW);
    analogWrite(PWM_PIN, 0);
    // Then trigger watchdog reset
}
```

**Testable Requirements:**

```
REQUIREMENT 1: Power-Up Safe State
- Test: Apply 12V power, monitor solenoid current before firmware starts
- Expected: Solenoid current = 0A until firmware initializes and commands duty >0%
- Measurement: Scope on gate voltage shows 0V until firmware init (~50-100ms)

REQUIREMENT 2: Brownout Fail-Safe
- Test: Drop 3.3V rail to 2.5V while 12V remains present
- Expected: STM32 resets via BOR, GPIO goes high-Z, gate pulled to 0V, solenoid OFF
- Measurement: Gate voltage <0.3V within 50µs of BOR trigger, solenoid current = 0A

REQUIREMENT 3: Watchdog Reset Behavior
- Test: Inject infinite loop in firmware, trigger watchdog timeout
- Expected: Watchdog resets MCU, GPIO goes high-Z, gate pulled to 0V, solenoid OFF
- Measurement: Gate voltage drops to 0V within 10µs of reset, no glitches

REQUIREMENT 4: Inductive Spike Protection
- Test: Drive solenoid with 100% duty, then hard switch to 0%
- Expected: Drain voltage spikes to 12V + diode drop (~12.6V), then decays
- Measurement: No voltage spike above 20V on MOSFET drain (flyback diode clamps)
```

#### OBD2/CAN Bus Protection

**The Problem:**
- CAN bus is differential signaling, but still susceptible to transients
- ESD (Electrostatic Discharge) from technicians touching connectors
- Bus voltage variations

**Protection:**
- **CAN transceiver with built-in protection**: SN65HVD230 (already specified)
  - Built-in ESD protection (±8kV IEC 61000-4-2)
  - Handles bus voltage variations
  - Thermal shutdown protection
  - Bus fault protection (dominant timeout)
  - Short-circuit protection on CAN bus pins
  - Low electromagnetic emissions

- **120Ω Termination Resistor**:
  - **OBD2 Port:** DO NOT enable (ECU already terminates the bus)
  - **Harness Splice:** Only if at physical end of bus topology
  - **Verification:** Multimeter between CAN-H and CAN-L should read ~60Ω (two 120Ω in parallel from ECU and other modules)
  - **Default:** Leave termination DISABLED for OBD2 connection

#### Sensor Input Protection

**The Problem:**
- Sensors are 5V output, STM32F103 ADC is 3.3V max
- Overvoltage can damage ADC inputs
- Sensor wiring may pick up noise

**Protection:**

1. **Voltage Divider** (already planned):
   - R1 = 2kΩ, R2 = 3.3kΩ (or similar ratio)
   - 5V max input → 3.09V max to ADC (safe margin)

2. **Optional - Schottky Clamp Diodes**:
   - If sensor can exceed 5V (unlikely), add BAT85 from ADC pin to 3.3V rail
   - Clamps any overvoltage to 3.3V + 0.3V = 3.6V (safe)

3. **Optional - RC Filter on ADC Inputs**:
   - 1kΩ resistor + 0.1µF capacitor to ground
   - Filters noise on sensor wiring
   - Creates ~1.6kHz low-pass filter (more than adequate for pressure signals)

#### EMI/RFI Mitigation

**Wiring Best Practices:**

1. **Separation**:
   - Keep STM32 and sensor wiring away from high-current paths (solenoid, injectors, ignition)
   - Minimum 6" separation if possible
   - Cross at 90° angles if wires must intersect

2. **Shielding**:
   - Use shielded cable for sensors if noise issues arise
   - Connect shield to ground at ONE end only (STM32 side) to avoid ground loops

3. **CAN Bus Wiring**:
   - **Twist CAN-H and CAN-L wires together** (reduces differential EMI pickup)
   - Keep wire length as short as practical
   - Avoid running parallel to noisy wires

4. **Grounding**:
   - Single-point ground preferred (all grounds to same chassis point)
   - Use star topology, not daisy-chain
   - Keep ground wires short and thick

5. **Enclosure**:
   - Mount STM32 in metal enclosure if possible (acts as Faraday cage)
   - Ensure proper grounding of enclosure

#### Testing Under Harsh Conditions

**Critical Test Scenarios:**

1. **Engine Cranking**: Worst-case voltage sag (down to 6-9V)
   - Verify STM32 doesn't brown-out and reset
   - Verify solenoid fails safe (wastegates open) during reset

2. **Alternator Load Dump**: Simulate with voltage spike generator
   - TVS diode should clamp transients
   - Buck converter should not latch into fault

3. **Solenoid Switching**: Scope the MOSFET drain voltage
   - Should see clean switching with flyback diode clamping inductive spike
   - No excessive ringing or oscillation

4. **EMI Testing**: Engine running, all accessories on
   - Monitor ADC readings for noise
   - Check CAN bus communication for errors
   - Look for random resets or glitches

#### Summary: Defense in Depth

| Threat | Protection Layer |
|--------|------------------|
| Voltage spikes (load dump) | TVS diode |
| Reverse polarity | Schottky diode |
| Voltage sag (cranking) | Bulk capacitor |
| High-frequency noise | Ceramic bypass capacitor |
| Inductive kickback (solenoid) | Flyback diode |
| MOSFET gate oscillation | Gate resistor |
| ADC overvoltage | Voltage divider + optional clamp |
| CAN bus transients | CAN transceiver with ESD protection |
| EMI/RFI | Twisted pair, shielding, separation |

**Cost of Protection**: ~$5-10 in components, but prevents hundreds of dollars in damaged STM32 boards and debugging headaches.

---

## 3. Control Algorithm

### 3.1 Cascade Control Architecture

**Fundamental Design Pattern**: The system uses **cascade control** with two nested loops operating at different rates on different signals.

#### Why Cascade Control?

**The Problem with Single-Loop Control:**
```
Torque Error → [PID] → Duty Cycle
```
This spans 6+ dynamic stages with massive delays:
1. Duty → dome pressure (pneumatic, ~50ms)
2. Dome → wastegate position (mechanical, ~20ms)
3. Wastegate → exhaust flow (fluid, ~30ms)
4. Exhaust → turbine speed (inertia, ~100ms)
5. Turbine → boost (compressor map, ~100ms)
6. Boost → torque (engine breathing, ~50ms)

**Plus:**
- "Brake torque" is ECU's **model estimate** (not measured)
- Subject to filtering, limiting, calibration differences
- Torque error = `model_error - model_error` = noisy virtual signal
- Hard to stabilize, fragile to transients (shifts, traction cuts)

**Solution: Cascade Control**
```
┌────────────────────────────────────────────────────┐
│ OUTER LOOP: Torque Supervisor (async ~100 Hz)     │
│                                                    │
│ Input:   Torque error (DesiredBrake - EngineBrake) │
│ Output:  Boost target (PSI)                       │
│ Method:  Learned map or proportional gain         │
│                                                    │
│ Question: "How much boost do I need to close      │
│            this torque deficit?"                   │
└────────────────────────────────────────────────────┘
                       ↓
              Boost Setpoint (PSI)
                       ↓
┌────────────────────────────────────────────────────┐
│ INNER LOOP: Boost Controller (100 Hz, Fast)       │
│                                                    │
│ Input:   Boost target vs actual MAP               │
│ Output:  Solenoid duty cycle                      │
│ Method:  PID + Fuzzy + Feed-Forward + Dome ΔP     │
│                                                    │
│ Question: "Achieve this boost target safely       │
│            using dome pressure control"            │
└────────────────────────────────────────────────────┘
```

#### Benefits of Cascade Design

**1. Separates Abstraction Layers:**
- Outer loop: High-level strategy (torque → boost relationship)
- Inner loop: Low-level actuator control (boost → valve duty)

**2. Handles Different Time Scales:**
- Outer loop: Async (consumes ~100 Hz torque broadcasts; tolerant to jitter)
- Inner loop: Fast (directly measured MAP/dome pressures, 100 Hz)

**3. Robust to Transients:**
- **Gear shift**: Torque plummets → outer reduces boost target → inner tracks smoothly
- **Traction cut**: Desired brake torque drops → outer backs off → inner follows
- **Hard tip-in**: Outer saturates at MAX_BOOST, inner enforces limit

**4. Robust to Model Errors:**
- If brake torque model is biased/wrong, outer requests incorrect boost target
- But inner loop still **achieves that target safely and stably**
- System degrades gracefully (doesn't oscillate or diverge)

**5. Easier to Tune and Debug:**
- Inner loop: Classic boost control (well-understood, directly measurable)
- Outer loop: Simple gain/map (can start with unity, tune from logs)
- Can test each loop independently

**6. Inherent Safety:**
- Outer loop can request anything, inner loop enforces MAX_BOOST/OVERBOOST limits
- If UDS data fails (torque = 0), outer requests zero boost → safe
- Inner loop always has fast pressure feedback for stability

#### Key Design Decision

Using "Desired Brake Torque" (ECU target) instead of raw driver demand means the boost controller respects factory safety systems:
- When traction control cuts power, Desired Brake Torque drops → outer loop backs off
- When stability control intervenes, Desired Brake Torque reduced → outer follows
- We work **WITH** the factory ECU, not against it
- Driver retains full control when nannies don't intervene

### 3.2 Outer Loop: Torque Supervisor

**Purpose:** Translate torque deficit into boost target request.

**Architecture:**
```
Task 1: OBD2Manager (non-blocking setup + listen)
  - Enables UDS periodic broadcast and listens for torque data
  - No blocking waits in control loop
  - Updates shared TorqueData structure with timestamp
  - Target rate: ~100 Hz periodic broadcast (10ms nominal)
  - Degraded acceptable: 20-50 Hz with jitter

Task 2: Torque Supervisor (consumes async torque data)
  - Checks for fresh torque data
  - Handles staleness via state estimation
  - Maps torque error → boost target (PSI)
  - Outputs boost setpoint to inner loop
```

#### Torque Data Handling (Asynchronous)

**Critical Pattern**: Torque data is an **asynchronous setpoint input** with irregular updates, NOT a synchronous feedback signal.

```
1. Check for fresh torque data from OBD2Manager:
   - If new data available (timestamp > last_update):
     * Update torque error: ΔTorque = DesiredBrake - EngineBrake
     * Record timestamp
   - Else if data age < 150ms:
     * Hold last torque error value (valid)
   - Else if data age 150-500ms:
     * Apply staleness compensation:
       - Option A: Exponential decay (τ = 50ms)
       - Option B: Switch to MAP-based proxy
       - Option C: Reduce aggression, hold value
   - Else if data age > 500ms:
     * FAULT: Disable torque-following, set boost target = 0

2. Apply torque error threshold:
   - If |ΔTorque| < TORQUE_THRESHOLD:
     * No boost needed, set target = 0 PSI
   - Else:
     * Calculate boost target from torque error
```

**Why Asynchronous Works:**
- Pneumatic + turbo plant is SLOW (200-500ms time constant)
- Even 20-50 Hz torque updates adequate for system with 5 Hz bandwidth
- Inner loop runs 100 Hz on pressure sensors for fast stabilization

#### Torque-to-Boost Mapping

**Option 1: Simple Proportional (Initial Implementation)**
```cpp
// Conservative starting point
float torqueToBoost(float torqueError) {
    if (fabs(torqueError) < TORQUE_ERROR_THRESHOLD) {
        return 0.0;  // No boost needed
    }

    // Simple linear mapping with saturation
    // Typical Mustang GT: ~30 lb·ft per 1 PSI boost (rough estimate)
    const float LB_FT_PER_PSI = 30.0;
    float boostTarget = torqueError / LB_FT_PER_PSI;

    // Apply user's MAX_BOOST limit
    boostTarget = clamp(boostTarget, 0.0, MAX_BOOST);

    return boostTarget;
}
```

**Option 2: Learned Lookup Table (Adaptive)**
```cpp
// 2D table: [TorqueError, RPM] → BoostTarget
// Populated during operation via learning
struct BoostMap {
    float table[TORQUE_BINS][RPM_BINS];
};

float torqueToBoostLearned(float torqueError, float rpm) {
    // Interpolate from learned table
    return interpolate2D(boostMap.table, torqueError, rpm);
}
```

**Option 3: Hybrid (Recommended)**
```cpp
// Start with proportional, blend in learned corrections
float boostTarget = torqueError / LB_FT_PER_PSI;  // Base estimate
float learnedCorrection = lookupLearned(torqueError, rpm);
boostTarget += learnedCorrection;

// Enforce limits
boostTarget = clamp(boostTarget, 0.0, MAX_BOOST);
```

**Learning Process:**
- During operation, observe: [TorqueError, RPM, BoostActual] → Did we close the error?
- Update table to correlate torque deficits with boost needed
- Accounts for variations in air density, engine efficiency, etc.

#### Aggression Scaling

User's "aggression" setting affects outer loop response rate:

- **Low Aggression (1-3)**:
  - Slow slew rate on boost target changes
  - Gentle ramp: `target += 0.1 PSI per iteration`
  - Takes 1-2 seconds to reach full boost request

- **Medium Aggression (4-7)**:
  - Moderate slew rate
  - Balanced ramp: `target += 0.3 PSI per iteration`

- **High Aggression (8-10)**:
  - Fast slew rate on boost target
  - Aggressive ramp: `target += 0.5 PSI per iteration`
  - Reaches full boost request quickly

**Implementation:**
```cpp
// Rate-limit boost target changes based on aggression
float slew_rate = aggressionToSlewRate(user_aggression);  // PSI/iteration
boost_target_filtered += clamp(boost_target_desired - boost_target_filtered,
                                -slew_rate, slew_rate);
```

### 3.3 Inner Loop: Boost Controller

**Purpose:** Achieve the boost target (from outer loop) safely and quickly using dome pressure control.

**Inputs:**
- Boost target (PSI) from outer loop
- Actual boost (MAP sensor, 100 Hz)
- Dome pressures (top/bottom, 100 Hz) → ΔPdome
- Input air pressure (100 Hz)

**Output:**
- Solenoid duty cycle (0-100%)

**Self-Adapting Strategy:**

The system achieves "self-adapting" behavior through multiple complementary mechanisms:

1. **Default Gains (Out-of-Box):** Conservative PID gains work for 90% of configurations
2. **Optional Auto-Tune (One-Time):** Safe offline characterization optimizes gains for specific setup
3. **Feed-Forward Learning (Automatic):** Continuously adapts to input pressure variations and solenoid characteristics
4. **Overboost Learning (Automatic):** Adapts safety margins based on operating experience

**User sets MAX_BOOST → system handles the rest.**

**CRITICAL: Incremental development strategy**

The full control system described below is the **end goal**, but attempting all features simultaneously is high-risk. Follow this incremental approach:

**Phase A (Baseline - COMPLETE):**
- ✅ Fixed-gain PID on boost error (inner loop @ 100 Hz)
- ✅ Physics-based dynamic duty limiting (safety)
- ✅ Slew rate limiting (pneumatic lag compensation)
- ✅ Four control modes: OFF, MANUAL, BOOST_ONLY, CASCADE
- ✅ Comprehensive safety system (8 layers)
- ✅ Interactive terminal UI (25+ commands)
- ❌ Outer loop deferred (requires OBD2/UDS stack)
- **Status:** Inner loop complete, ready for hardware integration

**Phase B (OBD2 + Torque Following - NOT STARTED):**
- ❌ OBD2/UDS communication stack
- ❌ Torque data acquisition
- ❌ Outer loop: torque error → boost target
- ❌ Asynchronous torque handling
- **Goal:** Full cascade control with torque-following

**Phase C (Learning & Adaptation):**
- Add feed-forward learning: [Desired_ΔPdome, InputP] → Required_Duty (inverse model)
- FRAM data persistence
- Well-defined objective: minimize PID corrections
- Passive learning during normal operation
- **Goal:** Reduce PID workload, improve transient response

**Phase D (Optional Refinement):**
- Display / UI polish (no control logic changes)
- Physical display hardware (OLED)
- Menu system and user interface
- Real-time graphs and visualization
- **Goal:** Polish user experience

**Method (End Goal):** Feed-forward + PID trim with optional gain scheduling.

#### Phase A: Fixed-Gain PID Controller (Baseline)

**CRITICAL ARCHITECTURE CHANGE (Regulator-Invariant Control):**

The PID controller operates in **PRESSURE DOMAIN**, not duty cycle domain:

```
Inner Loop Flow:
  Boost Error (PSI) → PID → Commanded Cracking Pressure (PSI) → Physics Model → Duty Cycle

Equations:
  Error(t) = BoostTarget - BoostActual            // PSI → PSI
  P_term = Kp × Error(t)                          // Dimensionless gain
  I_term = Ki × ∫Error(t)dt                       // 1/s gain
  D_term = Kd × dError/dt                         // s gain

  commanded_cracking_psi = P_term + I_term + D_term  // PID output (PSI)

  Duty = (commanded_cracking_psi - Spring + Regulator) / (2 × Regulator)  // Physics
```

**IMPORTANT TERMINOLOGY:**
- PID output is **commanded wastegate cracking pressure**
- This equals boost pressure (if wastegate dynamics are ideal)
- Named explicitly as `commanded_cracking_psi` to avoid confusion with boost target
- At steady state: integral ≈ target, proportional ≈ 0, output ≈ target cracking pressure
- Variable naming prevents sign errors in future cascade work (Phase B)

**Why This Architecture?**

The proportional 4-port solenoid creates a **regulator-dependent relationship**:
- Same duty cycle produces different boost at different regulator pressures
- Example: 60% duty @ 10 PSI reg → 7 PSI boost, but 60% duty @ 9.5 PSI reg → 6.5 PSI boost

**OLD approach (duty-domain PID):**
- PID gains would need retuning if regulator pressure varied
- Integral windup compensates for regulator variation (slow, reactive)
- Feed-forward learning would be regulator-specific

**NEW approach (pressure-domain PID):**
- ✓ **Regulator-invariant:** Same gains work at any regulator pressure (8-12 PSI range)
- ✓ **Instant compensation:** Physics model adjusts duty immediately, no integral lag
- ✓ **Cleaner feed-forward:** Learning happens in pressure space, not duty space
- ✓ **Physical intuition:** PID commands "I want 7 PSI", physics figures out "how"

**Default Gains (No User Tuning Required):**

Starting with simple proportional-integral control in pressure domain:

```cpp
// Conservative defaults for pressure-domain PID:
//   - Works across 5-15 PSI boost targets
//   - Regulator-invariant (8-12 PSI input range)
//   - Stable with different turbo sizes and line lengths

float Kp_default = 1.0;   // 1 PSI error → 1 PSI command (unity feedback)
float Ki_default = 0.5;   // Integrator accumulates at 0.5 PSI per second
float Kd_default = 0.0;   // Not needed for slow pneumatic systems
float I_max = 2.0;        // Limit integrator to ±2 PSI
```

**Why These Gains Work:**

1. **Kp = 1.0 (Unity Gain):**
   - Simple, intuitive starting point
   - 1 PSI error → 1 PSI correction command
   - Physics model handles the nonlinear duty conversion

2. **Ki = 0.5 (Slow Integral):**
   - Eliminates steady-state error without overshoot
   - Accumulates slowly to prevent windup during transients

3. **Kd = 0.0 (No Derivative):**
   - Pneumatic systems are slow, derivative adds noise
   - Can add later if needed for faster response

**Tuning is simpler in pressure domain:**
- Gains have physical meaning (PSI/PSI, not duty/PSI)
- Same gains work regardless of regulator pressure variation
- No need to retune if regulator sags or you change spring force

**User Experience:** System works immediately after setting MAX_BOOST. No tuning required.

**Optional: One-Time Auto-Characterization (Better Performance):**

For optimized performance, user can run a **safe, controlled auto-tune procedure** (one-time, 5 minutes):

```cpp
// Menu Option: "Auto-Tune PID Gains"
// Runs ONCE with engine OFF or at idle
// Stores optimized gains in FRAM

void AutoCharacterizePneumaticPlant() {
    // Safety checks
    if (boost_actual > 0.5 PSI) {
        Error("Auto-tune requires engine OFF or at idle (no boost)");
        return;
    }

    Display("Starting auto-tune...");
    Display("Testing pneumatic response...");
    Display("DO NOT start engine during test.");

    // Step 1: Apply small step input to solenoid
    float duty_step = 20%;  // Small, safe step
    SetDuty(duty_step);

    uint32_t start_time = millis();
    float delta_P_initial = Ptop - Pbot;
    float delta_P_final = 0;
    float time_63_percent = 0;  // Time to reach 63% of final value

    // Step 2: Measure ΔPdome response over 10 seconds
    for (int i = 0; i < 100; i++) {
        delay(100);
        float delta_P_current = Ptop - Pbot;

        // Estimate final value (converging)
        delta_P_final = delta_P_current;

        // Detect 63% rise time (time constant)
        if (time_63_percent == 0) {
            float rise = delta_P_current - delta_P_initial;
            float final_rise_estimate = delta_P_final - delta_P_initial;

            if (rise > 0.63 * final_rise_estimate) {
                time_63_percent = (millis() - start_time) / 1000.0;  // seconds
            }
        }
    }

    // Step 3: Calculate plant characteristics
    float plant_gain = (delta_P_final - delta_P_initial) / duty_step;  // ΔP per duty%
    float time_constant = time_63_percent;  // tau (seconds)

    // Step 4: Calculate optimal PID gains using IMC tuning method
    // (Internal Model Control - guarantees stability)
    float lambda = 3.0 * time_constant;  // Desired closed-loop response (conservative)

    Kp = 1.0 / (plant_gain * lambda);
    Ki = Kp / time_constant;
    Kd = 0.0;  // Not needed for first-order plant

    // Step 5: Return to safe state
    SetDuty(0);

    // Step 6: Store optimized gains in FRAM
    SaveGainsToFRAM(Kp, Ki, Kd);

    Display("Auto-tune complete!");
    Display("Kp=%.2f, Ki=%.2f", Kp, Ki);
    Display("Gains stored. Restart to use.");
}
```

**Why This Is Safe:**
- Runs with engine OFF or at idle (no boost generated)
- Small step input (20% duty cycle max)
- Measures actual plant response (ΔPdome)
- Uses proven IMC tuning formula (guarantees stability)
- One-time procedure, not online learning
- Results stored in FRAM, used until re-run

**When to Use Auto-Tune:**
- First-time setup for optimized performance
- After changing pneumatic line routing
- After changing solenoid or regulator
- After changing wastegate actuators
- If default gains feel too slow

**Manual Tuning (Optional, for Enthusiasts):**

For users who want to manually tune:

1. Start with auto-tune results (or defaults)
2. Increase Kp until system oscillates slightly
3. Back off Kp by 30-50%
4. Adjust Ki to eliminate steady-state error
5. Add Kd ONLY if needed (usually not for pneumatic systems)

**Anti-Windup (MANDATORY):**
```cpp
// Clamp integrator when at duty cycle limits
if (duty_output >= 100% || duty_output <= 0%) {
    // Don't accumulate more integral error
    if (sign(error) == sign(integral_sum)) {
        // Back-calculation method
        integral_sum -= error * dt;
    }
}

// Reset integrator on mode changes or faults
if (fault_detected || mode_changed) {
    integral_sum = 0;
}
```

**Dynamic Duty Cycle Limiting (Phase A - CRITICAL SAFETY):**

Due to proportional valve physics and narrow operating window (10% margin between 7 PSI target and 9 PSI fault), Phase A implements **physics-based dynamic duty limiting** AFTER PID computation.

**SINGLE SOURCE OF TRUTH - CalculateMaxSafeDuty():**

This function encapsulates the complete safety calculation in one place (code and docs must match):

```cpp
/**
 * Calculate maximum safe duty cycle
 * Formula: Duty_max = (OVERBOOST_THRESHOLD - MARGIN - Spring + Reg) / (2 × Reg)
 */
float CalculateMaxSafeDuty(float regulator_psi) {
    // 1. Back off from fault threshold by safety margin
    float max_safe_boost = OVERBOOST_THRESHOLD_PSI - DUTY_LIMIT_SAFETY_MARGIN_PSI;
    //                    = 9.0 PSI - 0.5 PSI = 8.5 PSI

    // 2. Convert to duty using physics model (same as BoostToDuty)
    float duty_max = (max_safe_boost - WASTEGATE_SPRING_PSI + regulator_psi) / (2.0 * regulator_psi);
    //              = (8.5 - 5.0 + 10.0) / (2 × 10.0)
    //              = 13.5 / 20.0 = 0.675 = 67.5%

    // 3. Clamp to hardware limits
    return clamp(duty_max, MIN_DUTY_CYCLE_ACTIVE, MAX_DUTY_CYCLE_ABSOLUTE);
}
```

**Application in control loop:**

```cpp
// 1. PID operates in pressure domain (output is commanded cracking pressure)
float commanded_cracking_psi = PID_Update(&inner_pid, boost_target, boost_actual);

// 2. Convert commanded cracking pressure to duty via physics model (regulator-invariant)
duty = BoostToDuty(commanded_cracking_psi, regulator_psi, spring_psi);

// 3. Calculate dynamic safety limit (SINGLE SOURCE OF TRUTH)
float dynamic_limit = CalculateMaxSafeDuty(regulator_psi);

// 4. Take minimum of physics limit and user tuning limit
float effective_limit = min(dynamic_limit, g_max_duty_cycle);

// 5. Clamp duty to safety limits
duty = clamp(duty, 0.0, effective_limit);
```

**Configuration (src/config.h):**
```cpp
#define OVERBOOST_THRESHOLD_PSI      9.0f   // Fault threshold
#define DUTY_LIMIT_SAFETY_MARGIN_PSI 0.5f   // Back off from threshold
#define WASTEGATE_SPRING_PSI         5.0f   // CompGate 40 spring
#define MIN_DUTY_CYCLE_ACTIVE        0.30f  // Below this = forced open
#define MAX_DUTY_CYCLE_ABSOLUTE      0.95f  // Hardware limit
```

**Benefits:**
- Even if PID saturates, physically cannot exceed 8.5 PSI boost cracking
- Adapts to regulator pressure variation automatically (10 PSI → 67.5%, 9.5 PSI → 68.4%)
- PID operates in physical units (PSI), not actuator units (duty)
- **Single calculation** - tweak constants in config.h, both code and safety limit update together

**Backpressure Note (Conservative by Design):**
- Force balance is 1:1: `P_exhaust = Spring_PSI + ΔPdome` at cracking.
- The uncertainty is mapping exhaust pressure to boost (turbine/compressor flow), not the wastegate force balance.
- Assuming `P_boost ≈ P_exhaust` is a reasonable, conservative Phase A approximation; deviations typically reduce achieved boost (safe).
- In many aftermarket turbo kits, turbine sizing is chosen so exhaust pressure roughly tracks boost in the operating range, which is why spring ratings often approximate boost.

**Slew Rate Limiting (Phase A - Pneumatic Lag Compensation):**

Prevents commanding changes faster than pneumatics can respond, reducing overshoot from transport delay.

**CRITICAL: Asymmetric rates for safety**

```cpp
// ASYMMETRIC slew rates - faster to dump boost, slower to build boost
#define MAX_DUTY_SLEW_RATE_INCREASE_PER_SEC  2.0f   // 200%/sec - building boost (slow)
#define MAX_DUTY_SLEW_RATE_DECREASE_PER_SEC  5.0f   // 500%/sec - dumping boost (fast)

float ApplySlewLimit(float commanded, float current, float dt) {
    float delta = commanded - current;

    if (delta > 0.0f) {
        // INCREASING duty (closing wastegates, building boost) - SLOW
        float max_step = MAX_DUTY_SLEW_RATE_INCREASE_PER_SEC * dt;
        if (delta > max_step) return current + max_step;
    } else if (delta < 0.0f) {
        // DECREASING duty (opening wastegates, dumping boost) - FAST
        float max_step = MAX_DUTY_SLEW_RATE_DECREASE_PER_SEC * dt;
        if (-delta > max_step) return current - max_step;
    }

    return commanded;  // Within slew limit
}
```

**Why Asymmetric?**

"Open wastegates NOW" is safer than "close wastegates now":
- **Fast decrease (5.0):** Rapid fault response, quick boost dump if PID commands lower boost
  - 100% → 0% in 200ms (5 loops @ 100 Hz)
  - Critical for overboost protection
- **Slow increase (2.0):** Prevents overshoot during spool-up
  - 0% → 100% in 500ms (50 loops @ 100 Hz)
  - Gentler boost build, less likely to overshoot target

**Empirical Tuning Required:**

These are **starting values only**. Actual pneumatic delay includes:

| Delay Source | Impact | How to Measure |
|--------------|--------|----------------|
| **Solenoid flow** | Valve opening time, coil energization lag | Apply step duty change, watch dome pressure response |
| **Hose length/diameter** | Pressure wave propagation speed | Longer/smaller = slower (√(bulk modulus / density)) |
| **Restrictors/orifices** | Flow limitation in pneumatic path | Measure dome pressure rise time |
| **Dome volume** | Larger volume = more air to move | Check wastegate actuator specs |
| **Diaphragm dynamics** | Spring rate, friction, hysteresis | Watch wastegate physical movement vs. dome pressure |
| **Mechanical linkage** | Pivot friction, binding, compliance | Measure wastegate valve position lag |

**Bench Test Procedure:**
1. Apply step duty change (e.g., 30% → 60%)
2. Log dome pressure vs. time
3. Measure 10-90% rise time
4. Set slew rate to match or slightly exceed measured response
5. Verify no overshoot during actual boost control

**On-Car Tuning:**
- If boost overshoots target during spool-up: **decrease** INCREASE rate (slower)
- If boost drops too slowly during fault: **increase** DECREASE rate (faster)
- Monitor telemetry: `Commanded Duty | Slew-Limited Duty | Actual Boost`

```cpp
// After physics conversion, apply asymmetric slew limiting
duty = BoostToDuty(commanded_cracking_psi, regulator_psi, spring_psi);
duty = ApplySlewLimit(duty, prev_duty, 0.01);  // Asymmetric: slow up, fast down
```

**Phase A Summary - User Experience:**

| Approach | User Effort | Performance | When to Use |
|----------|-------------|-------------|-------------|
| **Default Gains** | Zero - just set MAX_BOOST | Adequate, stable, slow | Out-of-box, just want it to work |
| **Auto-Tune** | 5 minutes, one-time procedure | Optimized for your setup | First-time setup or after hardware changes |
| **Manual Tune** | 30-60 minutes on dyno/road | Enthusiast-level optimization | Want absolute best performance |

**Key Point:** System is **self-adapting** via default gains + Phase C feed-forward learning. Auto-tune is **optional improvement**, not required.

#### Phase B: Torque-Following Control (OBD2/UDS Integration)

**Status:** NOT STARTED - deferred until Phase A validated on hardware

**Purpose:** Add cascade control with torque-based boost demand from factory ECU.

**Adds:**
- OBD2/UDS communication stack (session setup + periodic broadcast)
- Torque data acquisition (requested torque + actual torque)
- Outer loop PID: Torque error → Boost target (async ~100 Hz)
- Asynchronous torque handling with staleness detection
- Full cascade control (outer + inner loops)

**Implementation:** See Section 4 (OBD2/UDS Communication) for details.

**Validation requirement:** UDS periodic broadcast must sustain ~100 Hz under realistic bus load (see BLOCKERS.md).

---

#### Phase C: Feed-Forward Learning & Gain Scheduling (Optimization Layer)

**Purpose:** Optimize control through learning and adaptation to reduce PID workload and improve transient response.

**SIMPLIFIED with Pressure-Domain PID:**

With Phase A's physics-based duty conversion already handling regulator variation, feed-forward learning becomes **simpler and more intuitive**:

**Feed-Forward Model:**
```
Boost_FF = f(Boost_Target, d(Boost_Target)/dt, Regulator_Pressure)
```

**What it learns:**
- **Relationship: [Target Boost, Rate of Change] → Feed-Forward Correction (PSI)**
- Anticipates how much boost overshoot/undershoot to expect during transients
- Compensates for:
  - Pneumatic transport delay (pressure propagation time)
  - Wastegate actuator lag (mechanical response time)
  - Non-linearities in boost vs. dome pressure relationship
  - Exhaust flow dynamics (backpressure effects)
- Stored as 2D lookup table indexed by [Boost_Target, dBoost/dt]

**Application (Phase C architecture):**
```cpp
// 1. PID generates commanded cracking pressure based on current error
float pid_cracking = PID_Update(&inner_pid, boost_target, boost_actual);  // PSI

// 2. Feed-forward anticipates cracking pressure correction based on target and rate
float ff_cracking = FeedForwardTable[boost_target][rate_of_change];       // PSI

// 3. Combine in pressure domain (additive)
float commanded_cracking_psi = pid_cracking + ff_cracking;                 // PSI

// 4. Physics model converts to duty (regulator-invariant)
float duty = BoostToDuty(commanded_cracking_psi, regulator_psi, spring_psi);

// 5. Safety limits and slew rate
duty = clamp(duty, 0.0, dynamic_limit);
duty = ApplySlewLimit(duty, prev_duty, 0.01);
```

**Why This Is Better Than Duty-Domain Feed-Forward:**
- ✓ **Physical units:** Learning happens in PSI, not abstract duty percentages
- ✓ **Regulator-invariant:** Learned map works regardless of regulator variation
- ✓ **Portable:** Same feed-forward map transfers if you change spring force
- ✓ **Composable:** PID + FF both operate in same domain (simple addition)
- ✓ **Interpretable:** Can visualize "how much boost to add" during transients

**Well-Defined Learning Process:**

**Objective:** Learn what duty cycle produces each ΔPdome at each input pressure (INVERSE mapping).

**When to learn (all conditions must be met):**
```cpp
bool should_learn =
    (abs(boost_error) < 0.5 PSI) &&        // Near steady-state
    (abs(d_boost/dt) < 0.2 PSI/s) &&       // Not in transient
    (abs(torque_error_change) < 10 lb·ft) && // No gear shift/traction event
    (duty_cycle > 10% && duty_cycle < 90%) && // Not saturated
    (input_pressure > 8 PSI) &&             // Air supply healthy
    (no_fault_flags);                       // System healthy
```

**Learning algorithm (CORRECTED - learns inverse):**
```cpp
if (should_learn) {
    // Observe current operating point
    float achieved_delta_P = Ptop - Pbot;  // What ΔP did we actually achieve?
    float current_duty = GetCurrentDutyCycle();  // With what duty cycle?
    float current_input_P = GetInputPressure();  // At what input pressure?

    // Bin the ACHIEVED ΔPdome (not the duty!)
    int idx_deltaP = QuantizeDeltaP(achieved_delta_P, 0.5);  // 0.5 PSI bins
    int idx_input = QuantizeInput(current_input_P, 1.0);     // 1.0 PSI bins

    // Record the duty that produced this ΔP (inverse mapping)
    // Exponential moving average update (slow, stable)
    float alpha = 0.001;  // Very slow learning rate
    FeedForwardTable[idx_deltaP][idx_input] +=
        alpha * (current_duty - FeedForwardTable[idx_deltaP][idx_input]);

    // Increment sample count for this cell (for confidence tracking)
    SampleCount[idx_deltaP][idx_input]++;
}
```

**Key Difference from Common Mistake:**
- ❌ **WRONG:** Learn [Duty, InputP] → ΔPdome, then try to invert at runtime
- ✅ **CORRECT:** Learn [Achieved_ΔPdome, InputP] → Duty_that_produced_it directly

This directly populates the table in the form needed for control (inverse model).

**Excitation strategy:**
- Passive learning during normal driving (no active excitation initially)
- Table cells fill in over time as different operating points are visited
- Optional: Manual calibration mode (future) - sweeps duty at fixed boost target

**Stability constraints:**
- Learning rate α = 0.001 (very slow, 1000 samples to converge)
- Only learn at steady-state (no transients)
- Never learn during disturbances (gear shifts, traction events)
- Minimum sample count before trusting table entry (e.g., 50 samples)
- Sanity checks: ΔPdome must be physically plausible

**Why this works:**
- **Feed-forward** provides baseline duty for desired ΔPdome (open-loop, fast)
- **PID** corrects for unmodeled dynamics and disturbances (closed-loop, precise)
- Learning is passive, slow, and conservative
- Converges over many drive cycles (10-20 hours typical)
- PID keeps system stable even with incomplete FF table

**Gain Scheduling (Optional - Only If Needed)**

**When to consider gain scheduling:**
- Phase A + Phase C feed-forward work well BUT
- PID performance degrades significantly across operating range
- Example: Good at 5 PSI, oscillates at 10 PSI
- Different behavior at different RPMs or input pressures

**Approach: Simple gain scheduling (NOT adaptive learning):**

```cpp
// Lookup table populated by MANUAL tuning, NOT automatic learning
struct GainSet {
    float Kp, Ki, Kd;
};

// 2D table: [Boost_Region, RPM_Region] → Fixed gains
GainSet gain_table[3][3] = {
    // Low RPM    Mid RPM    High RPM
    {{0.5,0.1,0}, {0.6,0.12,0}, {0.7,0.15,0}},  // Low boost (0-5 PSI)
    {{0.4,0.08,0},{0.5,0.10,0}, {0.6,0.12,0}},  // Mid boost (5-10 PSI)
    {{0.3,0.05,0},{0.4,0.08,0}, {0.5,0.10,0}}   // High boost (10+ PSI)
};

// Use interpolation to avoid jumps
GainSet gains = Interpolate2D(gain_table, current_boost, current_rpm);
```

**Population method:**
1. Start with Phase A fixed gains everywhere
2. If specific region has poor performance:
   - Manually tune gains for that region
   - Update table entry
3. Test stability across region boundaries
4. Repeat for other regions as needed

**CRITICAL: Do NOT attempt automatic gain adaptation**
- No "learning" of gains during operation
- All gain changes via manual tuning and testing
- Reason: Stability is hard to guarantee with adaptive gains

**Why this is safer than adaptive gains:**
- Gains are fixed (deterministic)
- Can be tested offline
- No risk of learning instability
- Simple interpolation between known-good regions

#### Inner Loop Integration: Phased Implementation

**Phase A Baseline (Fixed Gains, No FF):**

Runs at 100 Hz on directly measured signals.

```
1. Receive boost target from outer loop (PSI)

2. Read sensors:
   - MAP sensor → BoostActual
   - Dome top → Ptop (for diagnostics)
   - Dome bottom → Pbot (for diagnostics)
   - Input pressure → Pinput (for fault detection)

3. Calculate boost error:
   BoostError = BoostTarget - BoostActual

4. PID controller (FIXED GAINS):
   P_term = Kp × BoostError
   I_term += Ki × BoostError × dt
   D_term = Kd × (BoostError - PrevError) / dt

   // Anti-windup
   if (duty_saturated && same_sign(BoostError, I_term)) {
       I_term -= Ki × BoostError × dt  // Back-calculation
   }

   TargetDutyCycle = P_term + I_term + D_term

5. Safety limits (ALWAYS enforced):
   FinalDutyCycle = clamp(TargetDutyCycle, 0%, 100%)
   if (BoostActual > OVERBOOST_THRESHOLD):
       FinalDutyCycle = 0%  // Emergency: force WG open
       I_term = 0           // Reset integrator

6. Output PWM to solenoid
```

**Phase C: Add Feed-Forward Learning (after Phases A & B are stable):**

```
... steps 1-3 same as Phase A ...

4. Calculate ΔPdome for diagnostics and learning:
   ΔPdome_actual = Ptop - Pbot

5. Feed-forward lookup (if table populated):
   // Estimate what ΔPdome we need (can start with fixed relationship)
   Desired_ΔPdome = EstimateRequiredDeltaP(BoostTarget, RPM)

   // Look up learned duty for that ΔPdome
   if (TableCellValid[Desired_ΔPdome][Pinput]) {
       FF_duty = FFTable[Desired_ΔPdome][Pinput]
   } else {
       FF_duty = 0  // No learned data yet, rely on PID
   }

6. PID controller (same as Phase A):
   PID_duty = Kp×e + Ki×∫e + Kd×de/dt

7. Combine:
   TargetDutyCycle = FF_duty + PID_duty

8. Learning update (if should_learn conditions met):
   UpdateFFTable(current_duty, Pinput, ΔPdome_actual)

9. Safety limits (same as Phase A)

10. Output PWM
```

**Phase C (continued): Add Gain Scheduling (optional, if needed):**

```
... steps 1-8 same as Phase C feed-forward ...

9. Look up gains from schedule (if using gain scheduling):
   [Kp, Ki, Kd] = GainTable[BoostRegion][RPMRegion]

10. PID controller (with scheduled gains):
    PID_duty = Kp×e + Ki×∫e + Kd×de/dt

... steps 11-13 same as Phase C feed-forward ...
```

#### Why This Incremental Approach Works

**Phase A gets you a working, safe inner loop:**
- Fixed-gain PID with physics-based duty conversion
- BOOST_ONLY mode proves control algorithm works
- All safety features active from day one
- Can validate on hardware without OBD2 complexity
- Deterministic, testable behavior

**Phase B adds torque-following intelligence:**
- OBD2/UDS integration for factory ECU communication
- Cascade control: Torque error → Boost target → Duty
- Adapts boost to actual engine demand (not just driver demand)
- Reduces boost when engine meets torque naturally
- Requires UDS timing validation (see BLOCKERS.md)

**Phase C adds optimization (optional):**
- Feed-forward learning has well-defined objective (minimize PID effort)
- Learns passively during normal operation
- Very slow learning rate (α = 0.001) prevents instability
- PID keeps system stable even with empty/incomplete FF table
- Gain scheduling only if needed for multi-region performance

**Key insight from incremental approach:**
- You can stop at Phase A if BOOST_ONLY mode works well enough
- You can stop at Phase B if torque-following meets goals
- You only build Phase C if optimization is needed for performance
- Each phase is independently valuable
- No "big bang" integration risk

### 3.4 Complete Cascade Integration

**How Outer and Inner Loops Work Together:**

```
┌──────────────────────────────────────────────────────────────┐
│                    OUTER LOOP (async ~100 Hz)                │
│                                                              │
│  1. OBD2Manager receives fresh torque data (async)          │
│  2. Calculate torque error: ΔTorque = DesiredBrake - EngineBrake |
│  3. Handle staleness (if age > 150ms, compensate)           │
│  4. Map torque error → boost target:                        │
│     BoostTarget = ΔTorque / LB_FT_PER_PSI                   │
│  5. Apply aggression slew rate limiting                     │
│  6. Clamp to MAX_BOOST                                      │
│                                                              │
│  Output: BoostTarget (PSI)                                  │
└──────────────────────────────────────────────────────────────┘
                            ↓
                    Boost Setpoint
                            ↓
┌──────────────────────────────────────────────────────────────┐
│                    INNER LOOP (100 Hz)                       │
│                                                              │
│  1. Read MAP sensor → BoostActual                           │
│  2. Calculate boost error: e = BoostTarget - BoostActual    │
│  3. Lookup adaptive PID gains [InputP, RPM, Boost]          │
│  4. Apply fuzzy aggression multipliers                      │
│  5. Calculate PID output: Kp×e + Ki×∫e + Kd×de/dt          │
│  6. Add feed-forward compensation for dome ΔP               │
│  7. Combine: DutyCycle = FF + PID                           │
│  8. Safety checks (MAX_BOOST, OVERBOOST_THRESHOLD)          │
│  9. Clamp output: [0%, 100%]                                │
│ 10. Output PWM to solenoid                                  │
│                                                              │
└──────────────────────────────────────────────────────────────┘
```

**Key Interactions:**

1. **Outer loop can be slow and noisy:**
   - Torque data updates with jitter (~100 Hz nominal)
   - Model-based signals (not measured)
   - BUT: Doesn't directly control actuator

2. **Inner loop is fast and stable:**
   - Runs 100 Hz on measured pressures
   - Classic boost control (well-understood)
   - Enforces all safety limits

3. **Decoupling benefits:**
   - Gear shift: Torque drops → outer requests 0 boost → inner smoothly reduces duty
- Traction cut: Desired brake torque reduced → outer backs off → inner follows
   - UDS dropout: Torque goes stale → outer holds/decays → inner maintains safe boost
   - Overboost: Inner loop clamps regardless of outer loop request

4. **Tuning strategy:**
   - **Phase 1**: Implement inner loop only (manual boost target)
   - **Phase 2**: Add outer loop with simple proportional gain
   - **Phase 3**: Add learning/adaptation to both loops

**Example Scenario: Gear Shift**

```
Time  Event               Outer Loop              Inner Loop
────────────────────────────────────────────────────────────────
0.0s  WOT in 2nd gear    Torque error = +50 lb·ft  Boost = 7 PSI
                         Target = 7 PSI             Tracking target

0.1s  Clutch in          Desired brake drops       Boost = 7 PSI
                         Torque error = -100 lb·ft  Still tracking
                         Target = 0 PSI             old target

0.2s  (shifting)         Target = 0 PSI            Boost = 5 PSI
                                                    Reducing to
                                                    new target

0.4s  Clutch out, 3rd    Torque error = +50 lb·ft  Boost = 2 PSI
                         Target = 7 PSI             Ramping back up

0.8s  Back on boost      Torque error = +10 lb·ft  Boost = 7 PSI
                         Target = 7 PSI             Tracking target
```

**Note:** Inner loop smoothly tracks changing boost targets, no torque signal instability affects actuator.

### 3.5 Safety Override Loop

The safety loop ALWAYS takes precedence over torque-following:

```
1. Read manifold pressure (absolute sensor)
2. Convert to gauge pressure: BoostPSI = ManifoldPSIA - 14.7

3. If BoostPSI > MAX_BOOST:
   - Controller actively works to reduce boost
   - Increase wastegate opening proportionally to overshoot
   - Small transient excursions expected and handled gracefully

4. If BoostPSI > OVERBOOST_THRESHOLD:
   - **CRITICAL FAULT**: Immediately slam wastegates wide open (0% duty cycle)
   - Enter fault state, disable torque-following control
   - Log fault event with timestamp and conditions
   - **Automatic recovery**: Resume normal operation when BoostPSI < (MAX_BOOST / 2)
   - Fault remains in history log for user review
```

**Note**: The distinction between MAX_BOOST and OVERBOOST_THRESHOLD provides defense-in-depth:
- MAX_BOOST = normal operational limit (controller corrects excursions)
- OVERBOOST_THRESHOLD = hard safety limit (fault condition, emergency shutdown)

### 3.6 Self-Learning and Adaptation

The hybrid control algorithm learns and adapts automatically:

#### Feed-Forward Table Learning
- Continuously observe: `[DutyCycle, InputPressure] → Actual ΔPdome`
- Calculate: `ΔPdome = Ptop - Pbot` (measured directly, 100 Hz)
- Update 2D lookup table using exponential moving average
- Learn relationship: What duty cycle produces what ΔPdome for given input pressure
- Compensates for:
  - Solenoid non-linearities (not linear duty → pressure mapping)
  - Varying input air pressure (regulator not perfectly constant)
  - Pneumatic line pressure drops
  - Temperature effects on flow characteristics

#### Adaptive PID Gain Tables
- Build 3D lookup table: `[InputPressure, RPM, CurrentBoost] → [Kp, Ki, Kd]`
- Start with conservative default gains
- Refine gains based on observed system response over time
- Account for non-linearities in turbo response

#### Learning Modes
- **Background learning**: Continuous during normal operation
- **Manual calibration**: Optional user-initiated sweep (future enhancement)
- **Storage**: Save learned parameters to FRAM (fast, unlimited writes)
- **Reset**: User can clear learned data and restart from defaults

#### Initial System Characterization (Mandatory First-Time Calibration)

**Purpose**: Automatically measure pneumatic system response characteristics to calculate optimal initial control parameters.

**When**:
- Mandatory on first startup (no stored calibration data)
- User-initiated recalibration after hardware changes (new solenoid, different line routing, etc.)
- Periodic diagnostics to detect system degradation

**Requirements**:
- Engine OFF (safe environment)
- Air suspension tank pressurized to normal operating pressure
- All sensors functional

**Calibration Procedure**:
```
1. System pressurizes control lines to baseline
2. Run step response tests at multiple amplitudes:
   - 0% → 25% duty cycle
   - 0% → 50% duty cycle
   - 0% → 75% duty cycle
   - 0% → 100% duty cycle
   - Reverse tests: 100% → 75%, 100% → 50%, 100% → 0%
3. For each test, measure dome pressure response over time:
   - Rise time (time to reach 90% of final value)
   - Settling time (time to stabilize within 2% of final)
   - Overshoot (if any)
   - Dead time / transport delay
   - Time constant (τ) of exponential response
4. Analyze non-linearities:
   - Does response scale linearly? (0→50% same shape as 50→100%?)
   - Asymmetry between opening/closing?
   - Input pressure dependency
5. Calculate initial control parameters:
   - PID gains using Ziegler-Nichols or Cohen-Coon tuning rules
   - Maximum slew rate = 1/(2 × settling_time)
   - Derivative time constant matched to system dynamics
   - Learning rate for feed-forward = 0.001 (base), up to 0.01 only when stable
   - Learning rate for adaptive gains = 0.01 to 0.05
6. Store baseline response data in FRAM
7. Display summary to user (rise time, recommended settings)
```

**What We Learn**:

1. **Initial PID Gains** (data-driven, not guessed)
   - Proportional gain (Kp) based on process gain
   - Integral time (Ti) based on dominant time constant
   - Derivative time (Td) based on system lag

2. **Maximum Safe Slew Rate**
   - Don't command changes faster than pneumatics can respond
   - Prevents controller from "fighting" system delays

3. **Learning Rates**
   - Fast dynamics → higher learning rates acceptable
   - Slow dynamics → conservative learning needed
   - Matched to measured system bandwidth
   - Only raise α when stable: low error, low dBoost/dt, no faults, high confidence

4. **System Health Baseline**
   - Future calibrations can detect degradation
   - Warning if response slows significantly (leak detection)
   - Solenoid wear indication

**Benefits**:
- Works with ANY pneumatic configuration (line lengths, solenoid types, etc.)
- Portable across different hardware setups
- Self-diagnosing (detects problems during calibration)
- Removes guesswork from initial tuning
- Provides actual system transfer function for advanced users

**Calibration Time**: 60-120 seconds (automated, no user intervention)

#### Convergence
- Feed-forward table: Typically converges within 2-3 drive cycles
- Adaptive gains: May take 5-10 drive cycles for full optimization
- Initial calibration provides safe starting point for learning

#### Learning from Overboost Events

**Philosophy**: The system should NEVER hit overboost. If it does, the controller failed and must learn to prevent recurrence.

**Overboost Analysis:**
When an overboost fault occurs, the system records:
- Operating conditions: RPM, torque demand, boost trajectory, aggression setting
- Control state: Current PID gains, duty cycle, dome pressures, input air pressure
- Fault severity: How far above threshold (barely vs. severely overboost)
- Rate of change: How quickly boost was rising (dBoost/dt)

**Learning Strategies:**

1. **Adaptive Gain Detuning** (Primary response)
   - Reduce PID gains in the region where overboost occurred
   - Update adaptive gain table: `LookupTable[InputPressure, RPM, CurrentBoost] → reduced [Kp, Ki, Kd]`
   - Severity-based reduction:
     - Minor overboost (< 0.5 PSI over threshold): Reduce gains by 10-15%
     - Moderate overboost (0.5-1.0 PSI): Reduce gains by 20-30%
     - Severe overboost (> 1.0 PSI): Reduce gains by 40-50%
   - Apply reduction in a gradient around the operating point (not just single point)

2. **Feed-Forward Table Bias** (Secondary response)
   - Add negative bias to feed-forward table in the overboost region
   - Reduces baseline duty cycle before PID even acts
   - Prevents controller from starting at too aggressive a position
   - Bias decays slowly over time if no recurrence (forgetting factor)

3. **Learned Safety Margin** (Tertiary response)
   - Create context-specific safety margins stored as: `[RPM, Aggression, InputPressure] → MarginReduction`
   - Effectively reduces MAX_BOOST in regions where overboost has occurred
   - Example: If overboost occurred at 5000 RPM, high aggression, reduce effective max boost at that operating point from 7.0 to 6.5 PSI
   - Provides early warning to back off before approaching OVERBOOST_THRESHOLD again

4. **Rate Limiting** (Protective response)
   - If overboost occurred due to rapid boost rise, implement learned rate limits
   - Track maximum safe dBoost/dt for different operating conditions
   - Limit how fast wastegates can close in regions prone to overshoot

**Multi-Event Learning:**
- **Single event**: Apply moderate corrections (might be external factor/fluke)
- **Repeated events** (2+ times in same region): Apply aggressive corrections
- **Pattern detection**: If overboost occurs repeatedly at specific conditions (e.g., high RPM + high aggression), permanently detune that region

**Recovery and Forgetting:**
- Learned corrections persist across power cycles (stored in FRAM)
- Gradual "forgetting" of corrections if region operates successfully for extended period
  - After N successful operations in a detuned region, slowly restore gains (5-10% per drive cycle)
  - Prevents permanent over-conservative behavior if mechanical issue was fixed
- User can manually reset learned safety data if they modify hardware (new turbos, etc.)

**User Notification:**
- After overboost event, inform user: "Overboost detected at [conditions]. Controller has learned to prevent recurrence in this region."
- Display affected operating regions and applied corrections
- Allow user to review and optionally override (with warnings)

**Interaction with Aggression Setting:**
- If user experiences overboost at high aggression (8-10), suggest trying lower aggression
- Learned safety margins are aggression-specific (high aggression gets more conservative corrections)
- System may automatically cap maximum effective aggression in problematic regions

### 3.7 Complete Control Loop Structure

**Three-Task Cascade Architecture (Sections 2.7, 3.1-3.4):**

```
┌─────────────────────────────────────────────────────────────┐
│ TASK 1: OBD2Manager (non-blocking, async)                  │
├─────────────────────────────────────────────────────────────┤
│ ├─ Run session setup + periodic enable sequence            │
│ ├─ Listen for periodic torque broadcasts                   │
│ ├─ Parse torque data and update TorqueData w/ timestamp    │
│ ├─ Mark valid flag                                          │
│ └─ Target: ~100 Hz periodic broadcast                      │
└─────────────────────────────────────────────────────────────┘
                           ↓
                  TorqueData (async)
                           ↓
┌─────────────────────────────────────────────────────────────┐
│ TASK 2: Outer Loop - Torque Supervisor (async ~100 Hz)     │
├─────────────────────────────────────────────────────────────┤
│ ├─ Check for fresh torque data from OBD2Manager            │
│ │  ├─ If new data (timestamp > last_update):               │
│ │  │  └─ Update torque error: ΔTorque = DesiredBrake - EngineBrake |
│ │  ├─ Else if data age < 150ms:                            │
│ │  │  └─ Hold last torque error (valid)                    │
│ │  ├─ Else if data age 150-500ms:                          │
│ │  │  └─ Staleness compensation (decay/proxy/reduce)       │
│ │  └─ Else if age > 500ms:                                 │
│ │     └─ FAULT: Set boost target = 0                       │
│ ├─ Map torque error → boost target:                        │
│ │  └─ BoostTarget = ΔTorque / LB_FT_PER_PSI                │
│ ├─ Apply aggression slew rate limiting                     │
│ └─ Clamp to MAX_BOOST                                      │
│                                                             │
│ Output: BoostTarget (PSI) → Inner Loop                     │
└─────────────────────────────────────────────────────────────┘
                           ↓
                  Boost Setpoint (PSI)
                           ↓
┌─────────────────────────────────────────────────────────────┐
│ TASK 3: Inner Loop - Boost Controller (100 Hz fixed)       │
├─────────────────────────────────────────────────────────────┤
│ ├─ Read all sensors (dome, MAP, input pressure, RPM)       │
│ ├─ Safety checks (HIGHEST PRIORITY - executes first)       │
│ │  ├─ Check MAP vs OVERBOOST_THRESHOLD (critical fault)    │
│ │  ├─ If overboost: force duty=0%, enter fault state       │
│ │  ├─ Check sensor health and plausibility                 │
│ │  └─ Monitor MAX_BOOST for limiting (not fault)           │
│ ├─ Receive boost target from outer loop                    │
│ ├─ Calculate boost error:                                  │
│ │  └─ BoostError = BoostTarget - BoostActual (from MAP)    │
│ ├─ Calculate ΔPdome = Ptop - Pbot (for diagnostics)        │
│ ├─ Control algorithm (if safety passes):                   │
│ │  ├─ Phase A: Fixed-gain PID on boost error              │
│ │  │   └─ PID = Kp×e + Ki×∫e + Kd×de/dt (anti-windup)     │
│ │  ├─ Phase C (optional): Add feed-forward                │
│ │  │   ├─ FF = Table[Desired_ΔPdome, InputP] (if learned) │
│ │  │   └─ Output = FF + PID                               │
│ │  └─ Phase C (optional): Gain scheduling                 │
│ │      └─ [Kp,Ki,Kd] = GainTable[Boost,RPM] (if needed)   │
│ ├─ Safety clamp: [0%, 100%]                                │
│ ├─ Learning updates (Phase C, background, if enabled):     │
│ │  ├─ Feed-forward table updates (steady-state only)      │
│ │  └─ Overboost fault learning (if occurred)               │
│ └─ Output PWM to solenoid                                  │
└─────────────────────────────────────────────────────────────┘
```

**Key Architectural Points:**

**Cascade Control:**
- **Outer loop** (slow, noisy): Torque error → Boost target
- **Inner loop** (fast, stable): Boost error → Duty cycle
- Decouples high-level strategy from low-level actuation

**Incremental Development (CRITICAL):**
- **Phase A baseline**: Inner loop only - fixed-gain PID (✅ COMPLETE)
- **Phase B add-on**: Torque-following - OBD2/UDS + cascade control (next milestone)
- **Phase C optimization**: Feed-forward learning + gain scheduling (if needed for performance)
- Each phase independently valuable, can stop whenever performance is adequate

**Asynchronous Design:**
- OBD2 periodic broadcast never blocks control loops
- Torque data is asynchronous setpoint (~100 Hz nominal), not feedback
- Pressure sensors provide synchronous feedback (100 Hz)
- Staleness detection ensures graceful degradation

**Safety:**
- Inner loop enforces all hard limits (MAX_BOOST, OVERBOOST)
- Outer loop can be slow/wrong, inner loop keeps system safe
- UDS dropout → boost target decays to zero → safe

**Performance:**
- Inner loop: 100 Hz fixed rate (10ms deterministic)
- Outer loop: Async ~100 Hz input (best effort, not critical)
- Learning updates (Phase C): 0.001-0.01 Hz (very slow, background only)

---

## 4. Safety Systems

### 4.1 Fail-Safe Design

#### Hardware Fail-Safe
- **4-port solenoid normally open path → wastegate dome bottom**
- Loss of power/signal = solenoid de-energized = wastegates forced OPEN = zero boost
- Cannot fail into overboost condition

#### Software Fail-Safe Invariants (Testable Requirements)

**INVARIANT 1: Safe PWM on Reset**
- **Requirement**: On any reset (power-on, watchdog, fault), PWM output must be 0% within 50ms
- **Implementation**:
  - Hardware timer default state is 0% duty
  - Firmware initializes PWM to 0% before any other init
  - Watchdog reset triggers immediate PWM disable
- **Test**: Trigger watchdog, measure PWM output with scope → must be 0% within 50ms

**INVARIANT 2: Safe State on MAP Sensor Failure**
- **Requirement**: If MAP sensor invalid or out of range, boost control disabled (duty = 0%) immediately
- **Implementation**: MAP sensor validation every control loop iteration (100 Hz)
- **Test**: Disconnect MAP sensor → duty must go to 0% within 10ms

**INVARIANT 3: Graceful Degradation on OBD Staleness**
- **Requirement**: If OBD torque data stale (>500ms), boost target must decay to 0 over 2 seconds (not instantly)
- **Reason**: Avoid jerk/lurch from instant boost removal
- **Exception**: If currently in overboost, go to 0% duty immediately (safety override)
- **Implementation**: Exponential decay with τ = 666ms (reaches <5% in 2 seconds)
- **Test**: Disconnect OBD → boost target decays smoothly to 0 over 2s

**INVARIANT 4: Watchdog Coverage**
- **Requirement**: Main control loop must pet watchdog every 50ms or system resets
- **Implementation**: STM32 Independent Watchdog (IWDG) with 100ms timeout
- **Test**: Inject infinite loop in code → system must reset within 100ms

### 4.2 Fault Detection and Handling

#### Maximum Boost Limit (Operational Target)
- **User Setting**: `MAX_BOOST` (example: 7 PSI for mild build)
- **Purpose**: "How much boost do I WANT under normal conditions?"
- **Action**: Controller actively works to stay at or below this limit
  - Proportional correction when exceeded
  - Temporarily reduce aggression to prevent oscillation
  - Small transient excursions handled gracefully
- **Recovery**: Continuous, automatic correction
- **Not a fault condition**: Normal control operation

#### Overboost Threshold (Critical Safety Limit)
- **User Setting**: `OVERBOOST_THRESHOLD` (example: 9 PSI for mild build)
- **Purpose**: "How much boost can I HANDLE before engine damage?"
- **Action**:
  - **CRITICAL FAULT**: Immediately slam wastegates wide open (0% duty cycle)
  - Disable torque-following control
  - Enter fault state
  - Log fault event with timestamp and sensor readings
- **Recovery**: Automatic when boost pressure drops below `MAX_BOOST / 2`
  - Resumes normal torque-following operation
  - Fault event remains in log for user review
  - Optional: Reduce max boost temporarily after recovery (configurable)

#### Sensor Plausibility Checks (Rigorous Definitions)

**All checks run at 100 Hz (every control loop iteration). Any failure triggers safe mode.**

**1. MAP Sensor Plausibility:**

```cpp
// Physical constraints
const float BARO_ESTIMATE = 14.7;  // PSIA at sea level (update for altitude)
const float MAP_MIN = 0.0;         // Perfect vacuum (impossible)
const float MAP_MAX = 30.0;        // 15 PSI boost (sensor range)

bool ValidateMAP(float map_reading) {
    // Range check
    if (map_reading < MAP_MIN || map_reading > MAP_MAX) {
        Fault("MAP out of range");
        return false;
    }

    // Physical plausibility vs barometric pressure
    // Vacuum can't be below 0 PSIA, boost can't exceed realistic limits
    if (map_reading < 5.0) {  // Deeper than -9.7 PSI vacuum (unlikely)
        Fault("MAP unrealistic vacuum");
        return false;
    }

    // Stuck sensor detection (no change over 5 seconds)
    static float last_map = 0;
    static uint32_t stuck_timer = 0;

    if (fabs(map_reading - last_map) < 0.1) {  // No change in 0.1 PSI
        stuck_timer += 10;  // Increment by 10ms
        if (stuck_timer > 5000) {  // 5 seconds stuck
            Fault("MAP sensor stuck");
            return false;
        }
    } else {
        stuck_timer = 0;  // Reset if sensor changes
    }

    last_map = map_reading;

    // Railed ADC detection (broken wire or short)
    uint16_t adc_raw = ReadADC_Raw(MAP_CHANNEL);
    if (adc_raw < 10 || adc_raw > 4085) {  // Near 0 or max of 12-bit ADC
        Fault("MAP ADC railed (broken wire)");
        return false;
    }

    return true;
}
```

**2. Dome Pressure Plausibility:**

```cpp
bool ValidateDomePressures(float ptop, float pbot, float pinput) {
    // Range check: pressures can't be negative
    if (ptop < 0 || pbot < 0 || pinput < 0) {
        Fault("Dome pressure negative");
        return false;
    }

    // Physical constraint: dome pressures can't exceed input pressure + margin
    // Margin accounts for sensor error and transient dynamics
    const float MARGIN = 2.0;  // PSI
    if (ptop > (pinput + MARGIN) || pbot > (pinput + MARGIN)) {
        Fault("Dome pressure exceeds input (impossible)");
        return false;
    }

    // Pneumatic plausibility: solenoid can't create both high simultaneously
    // If both are high, solenoid stuck or sensors wrong
    if (ptop > (pinput - 1.0) && pbot > (pinput - 1.0)) {
        Fault("Ptop and Pbot both high (impossible with complementary valve)");
        return false;
    }

    // Conservation check: sum should approximate input pressure
    // (One high, one low → sum ≈ input)
    float sum = ptop + pbot;
    if (sum > (2.0 * pinput + 3.0) || sum < -1.0) {  // Generous margin
        Fault("Ptop + Pbot implausible vs input");
        return false;
    }

    // Stuck sensor detection for each
    CheckSensorStuck(ptop, &ptop_stuck_timer, "Ptop stuck");
    CheckSensorStuck(pbot, &pbot_stuck_timer, "Pbot stuck");

    // Railed ADC detection
    CheckADCRailed(PTOP_CHANNEL, "Ptop ADC railed");
    CheckADCRailed(PBOT_CHANNEL, "Pbot ADC railed");

    return true;
}
```

**3. Input Pressure Plausibility:**

```cpp
bool ValidateInputPressure(float pinput) {
    // Expected range from regulator: 8-12 PSI nominal
    const float INPUT_MIN = 5.0;   // Low air supply warning
    const float INPUT_MAX = 15.0;  // Regulator failure or wrong sensor

    if (pinput < INPUT_MIN) {
        Warning("Input pressure low - may not achieve full boost");
        // Continue operating, but degraded
    }

    if (pinput > INPUT_MAX) {
        Fault("Input pressure too high (regulator failure)");
        return false;
    }

    if (pinput < 0 || pinput > 20.0) {  // Unrealistic
        Fault("Input pressure out of range");
        return false;
    }

    // Stuck/railed checks
    CheckSensorStuck(pinput, &pinput_stuck_timer, "Input pressure stuck");
    CheckADCRailed(INPUT_PRESSURE_CHANNEL, "Input ADC railed");

    return true;
}
```

**4. Cross-Sensor Consistency:**

```cpp
bool ValidateSensorConsistency(float map, float ptop, float pbot, float pinput) {
    // If boost is positive, ΔPdome should be positive (wastegate closing)
    // If boost is zero/vacuum, ΔPdome should be negative (wastegate open)
    float boost = map - 14.7;
    float delta_P = ptop - pbot;

    // Loose correlation check (not exact, but catches major faults)
    if (boost > 3.0 && delta_P < -2.0) {
        Warning("Boost positive but wastegate appears open - check sensors");
    }

    if (boost < -5.0 && delta_P > 5.0) {
        Warning("Vacuum but wastegate appears closed - check sensors");
    }

    return true;
}
```

**Sensor Fault Actions:**

| Sensor | Fault Detected | Action |
|--------|----------------|--------|
| **MAP** | Invalid/stuck/railed | **CRITICAL**: Force duty = 0%, disable boost, display fault |
| **Ptop** | Invalid/stuck/railed | **DEGRADED**: Use Pbot only for diagnostics, reduce MAX_BOOST by 50%, continue operation |
| **Pbot** | Invalid/stuck/railed | **DEGRADED**: Use Ptop only for diagnostics, reduce MAX_BOOST by 50%, continue operation |
| **Input** | Invalid/stuck/railed | **WARNING**: Disable feed-forward learning, use default duty mapping, continue operation |
| **All dome sensors** | Both invalid | **CRITICAL**: Force duty = 0%, disable boost (no feedback) |

**Test Requirements:**
- Disconnect each sensor → verify fault detection within 100ms
- Short sensor to ground → verify ADC railed detection
- Short sensor to 5V → verify ADC railed detection
- Feed constant value → verify stuck sensor detection within 5 seconds

#### Other Faults
- **Input air pressure too low**: Warn user, may not achieve full boost control
- **Excessive pressure oscillation**: Reduce aggression, check for leaks
- **Wastegate control unresponsive**: Check pneumatic system, sensor calibration

### 4.3 Fault Logging
- Store fault events in non-volatile memory
- Include: timestamp, fault type, sensor readings, operating conditions
- **Overboost events include**:
  - Fault severity (how far over threshold)
  - Rate of boost rise (dBoost/dt)
  - Control parameters at time of fault (PID gains, duty cycle, aggression)
  - Learning corrections applied (gain reductions, safety margins added)
- User-accessible fault history with detailed diagnostics
- Export capability for analysis (CSV or similar)

---

## 5. User Configuration

### 5.1 Configuration Parameters

All configuration expressed in user-friendly units (PSI, percentages, qualitative settings).

**IMPORTANT**: All PSI values are USER-CONFIGURABLE parameters. The examples shown (7 PSI max, 9 PSI overboost) are specific to the reference build - a mild ~700whp setup with 5 PSI wastegate springs. Other builds will have different values based on turbo sizing, engine capability, fuel system, intercooler capacity, and tuning goals.

#### Boost Limits
- **Maximum Boost** (PSI): "How much boost do I WANT under normal conditions?"
  - Range: 0-30 PSI (software limit based on typical sensor range)
  - Example: 7.0 PSI (mild build)
  - Controller operates normally at or below this value
  - Small transient excursions above are acceptable (controller will correct)
  - User must explicitly configure based on their tune and goals
  - No default value

- **Overboost Threshold** (PSI): "How much boost can I HANDLE before engine damage?"
  - Range: MAX_BOOST to sensor maximum
  - Example: 9.0 PSI (2 PSI safety margin above operational max)
  - Suggested: MAX_BOOST + 1.5 to 2.5 PSI
  - **FAULT CONDITION**: Immediately forces wastegates wide open
  - **Recovery**: Automatic when manifold pressure drops below MAX_BOOST / 2
  - Logs fault event for user review
  - Last line of defense against engine damage
  - No default - derived from MAX_BOOST + user-defined safety margin

#### Control Behavior
- **Aggression**: How quickly controller responds to torque deficit
  - Scale: 1-10 or Low/Medium/High
  - Low (1-3): Lazy, smooth, gradual response
  - Medium (4-7): Balanced response
  - High (8-10): Aggressive, rapid response
  - Default: 5 (Medium)

#### Torque Following
- **Torque Error Threshold** (%): Minimum torque deficit to enable boost
  - Range: 5-20%
  - Default: 10%
  - Purpose: Prevent boost for tiny torque deficits

#### Safety
- **Enable Boost Control**: Master enable/disable
  - Default: Disabled (user must explicitly enable)
- **Conservative Mode After Fault**: Yes/No
  - Reduces aggression and max boost after overboost event
  - Default: Yes

### 5.2 Configuration Interface

**Development/Setup**: USB/Serial terminal
- Text-based command interface
- Full access to all configuration parameters
- Detailed diagnostics and logging
- Calibration procedures
- Learning table inspection/reset
- Fault history review

**In-Car Interface**: 60mm gauge pod (see Section 5.3)

### 5.3 User Interface: 60mm Gauge Pod Design

#### Overview

The boost controller is packaged in a standard 60mm (2-1/16") automotive gauge pod for clean, professional cabin integration.

**Form Factor:**
- **Size**: 60mm diameter gauge pod (standard aftermarket size)
- **Mounting**: Dash pod, pillar pod, or custom mount location
- **Enclosure**: Custom 3D-printed or machined housing fitting 60mm pod
- **Finish**: Black face to match automotive gauges

#### Hardware Components

**1. Display: Color OLED Screen**
- **Size**: 1.5" color OLED (128x128 pixels) - fits well in 60mm pod
- **Type**: RGB color (65K colors)
- **Controller**: SSD1351 or SSD1331
- **Interface**: SPI (faster than I2C for color graphics)
- **Positioning**: Center of gauge pod face
- **Viewing angle**: Optimized for driver visibility
- **Color Capability**: Background changes based on aggression
  - Low aggression (1-3): Blue/cyan background
  - Medium aggression (4-7): Green/yellow background
  - High aggression (8-10): Orange/red background
  - Smooth color gradient transitions

**Alternative**: 1.3" or 0.96" color OLED (SSD1331, 96x64 pixels) for smaller footprint

**2. Rotating Bezel Encoder**
- **Type**: Rotating bezel ring around entire gauge perimeter (60mm outer diameter)
- **Implementation Options**:

  **Option A: Magnetic Rotary Encoder (Recommended)**
  - IC: AS5600 or AS5048 (contactless magnetic position sensor)
  - Magnet mounted to rotating bezel ring
  - Sensor PCB mounted behind display, reads magnet rotation
  - 12-bit resolution (4096 positions, far more than needed)
  - No mechanical wear, extremely reliable
  - Can detect absolute position (no missed steps)
  - I2C interface to STM32

  **Option B: Optical Encoder**
  - Slotted encoder disc on back of bezel
  - Optical sensor (transmissive or reflective)
  - Mechanical, but proven reliable
  - Quadrature output (CLK/DT)
  - Requires light-tight enclosure

  **Option C: Hall Effect with Detents**
  - Multiple Hall effect sensors spaced around perimeter
  - Magnets in bezel provide detent positions (10 detents for 10 aggression levels)
  - Physical detents provide tactile feedback (click per step)
  - Simple, robust
  - GPIO pins to read sensor states

- **Function**: Rotate entire bezel to adjust aggression (1-10)
- **Feel**: Physical detents preferred (10 detents, one per aggression level)
- **Range**: 360° rotation with detents, or limited rotation (270°)
- **Visual Indicator**: Small alignment mark on bezel + printed scale (1-10)

**3. Single Push Button**
- **Type**: Momentary push button (flush-mount, low-profile)
- **Implementation Options**:
  - **Center-press display**: Display itself is pressable (like smartwatch)
  - **Side button**: Small button on bezel edge (3 or 9 o'clock position)
  - **Bezel press**: Bezel can be pressed inward (like watch crown)
- **Function**:
  - Short press: Cycle through display screens
  - Long press (2s): Enter/exit menu
  - Press during fault: Acknowledge fault
- **Positioning**: Center of display (if using pressable display) or bezel edge
- **Interface**: Digital pin, pulled high, active low

**4. Ambient Light Sensor (Auto-Dimming)**
- **Type**: Light-to-digital sensor or simple photoresistor
- **Implementation Options**:

  **Option A: Digital Light Sensor (Recommended)**
  - IC: TSL2561, BH1750, or VEML7700 (lux meter)
  - I2C interface
  - Wide dynamic range (0.1 - 40,000+ lux)
  - Accurate, consistent readings
  - ~$2-5

  **Option B: Photoresistor (Budget)**
  - Simple photoresistor (LDR) + voltage divider
  - Analog input to STM32 ADC
  - Less accurate but adequate
  - ~$0.50

- **Positioning**: Small opening in gauge face (top or side), faces forward
- **Function**:
  - Read ambient light level
  - Auto-adjust OLED brightness (day: 100%, dusk: 50%, night: 10-20%)
  - Prevent blinding driver at night
  - Optional: Manual brightness override in settings
- **Interface**: I2C (digital sensor) or ADC (photoresistor)

**5. Wiring to STM32 Controller (rear/trunk mounted)**
- **SPI to color display**: MOSI, SCK, CS, DC, RST, 3.3V, GND (7 wires)
- **I2C bus (shared)**:
  - Magnetic encoder (AS5600): SDA, SCL
  - Ambient light sensor (TSL2561 or similar): SDA, SCL (shares same I2C bus)
  - FRAM module: SDA, SCL (shares same I2C bus)
  - Power: 3.3V, GND (4 wires total for I2C bus)
- **Push button**: Signal, GND (2 wires)
- **Total**: ~12-14 wires (some shared grounds and power)
- **Cable**: Shielded ribbon cable or multi-conductor automotive cable, routed cleanly to trunk
- **Connector**: Automotive-grade connector (Deutsch DT series, Molex MX150, or similar) for serviceability
- **Length**: Plan for 6-10 feet depending on gauge mounting location
- **I2C Pull-ups**: 4.7kΩ resistors on SDA/SCL near STM32 (may be built into sensor modules)

#### Display Screens

The display cycles through multiple screens showing different information. User presses button to cycle.

**Background Color**: Changes based on current aggression setting (provides instant visual feedback)
- Aggression 1-3: **Blue/Cyan** (cool, calm, lazy)
- Aggression 4-6: **Green/Yellow** (balanced)
- Aggression 7-10: **Orange/Red** (hot, aggressive)
- Smooth gradient interpolation between colors

**Screen 1: Primary - Boost Gauge** (default, most important)
```
┌─────────────────────┐  Background: Green (Aggression 5)
│                     │
│       7.2 PSI       │  ← Large, white text
│      ▂▄▆█▆▄▂        │  ← Boost bar graph (optional)
│                     │
│  ACTIVE  [AGG: 7]   │  ← State + current aggression
│                     │
└─────────────────────┘
        ↑
   Bezel rotates to adjust aggression
   Physical detent clicks at each level
```

**Screen 2: Torque Following**
```
┌─────────────────────┐
│   TORQUE  DEMAND    │
│      Req: 85%       │
│      Act: 68%       │
│      Err: +17%      │
│                     │
│   [BOOSTING]        │
└─────────────────────┘
```

**Screen 3: System Status**
```
┌─────────────────────┐
│   SYSTEM STATUS     │
│  Dome Top:  6.2 PSI │
│  Dome Bot:  3.8 PSI │
│  Input P:   9.7 PSI │
│  Duty Cyc:    65%   │
│                     │
└─────────────────────┘
```

**Screen 4: Faults/Warnings** (auto-displays when fault occurs)
```
┌─────────────────────┐
│  ⚠ OVERBOOST! ⚠     │
│                     │
│   Peak: 9.3 PSI     │
│   @5200 RPM         │
│                     │
│  [PRESS TO ACK]     │
└─────────────────────┘
```

**Screen 5: Aggression Adjustment** (auto-displays when bezel rotated)
```
┌─────────────────────┐  Background transitions: Blue→Yellow→Red
│                     │
│   AGGRESSION        │
│                     │
│        7            │  ← Large number (1-10)
│                     │
│   [RESPONSIVE]      │  ← Descriptor
└─────────────────────┘
      ↑  ↑  ↑
   Bezel rotation detected
   Background color changes in real-time
   Detent click provides tactile feedback
```
- Bezel rotates: Background color shifts, aggression number updates
- Physical detent click at each level (satisfying tactile feedback)
- Screen auto-returns to Screen 1 after 3 seconds of inactivity
- New aggression is applied immediately and saved to FRAM

#### User Interactions

**Normal Operation:**
- System boots → Shows "SPOOL TOOL" splash screen → Screen 1 with current aggression color
- Button press: Cycle through screens 1-4
- Rotate bezel: Temporarily show Screen 5, background color transitions, adjust aggression
- Fault occurs: Auto-switch to Screen 4 (background flashes red)

**Aggression Adjustment (Primary Function - The Killer Feature):**
1. User rotates bezel (clockwise or counter-clockwise)
2. Display immediately switches to Screen 5 (aggression screen)
3. Background color smoothly transitions (blue → cyan → green → yellow → orange → red)
4. Turning clockwise: Increase aggression (1 → 10), background gets warmer
5. Turning counter-clockwise: Decrease aggression (10 → 1), background gets cooler
6. Each physical detent click = 1 aggression level (satisfying tactile feedback)
7. Change takes effect immediately (controller adapts in real-time)
8. After 3s of no rotation: Return to Screen 1 (background stays at new color)
9. New aggression persisted to FRAM (survives power cycle)

**Descriptors for aggression levels:**
- 1-2: "LAZY"
- 3-4: "MILD"
- 5-6: "BALANCED"
- 7-8: "RESPONSIVE"
- 9-10: "AGGRESSIVE"

**Fault Acknowledgment:**
1. Fault occurs (e.g., overboost)
2. Display auto-switches to Screen 4 (fault screen)
3. Controller forces wastegates open, disables boost
4. User presses button (or encoder button)
5. Fault acknowledged (logged but cleared from active display)
6. System auto-recovers when boost < MAX_BOOST/2
7. Return to Screen 1

**Menu System (Optional - Long Press):**
Hold button for 2 seconds → Enter configuration menu
- Navigate with encoder rotation
- Select with encoder press
- Allows adjustment of:
  - MAX_BOOST (with warning)
  - OVERBOOST_THRESHOLD (with warning)
  - Torque error threshold
  - Reset learning tables
  - View fault history
- Exit: Rotate to "EXIT" and press, or long-press button again

#### Display Update Rate

- **Boost pressure**: 10 Hz (smooth, responsive)
- **State/status**: 5 Hz (adequate for text)
- **Aggression slider**: Immediate on encoder change
- **Fault screen**: Immediate on fault trigger

#### Visual Feedback

**State Indicators:**
- **IDLE**: "─" idle indicator
- **STANDBY**: "○" standby indicator
- **ACTIVE**: "●" active indicator (or animated)
- **LIMITING**: "!" warning indicator
- **FAULT**: "⚠" fault indicator (flashing)
- **EMERGENCY**: "✖" critical fault

**Animations** (optional, for visual appeal):
- Boost bar graph fills/empties with pressure
- Active state pulses or animates
- Fault indicator flashes

#### Hardware Integration

**STM32F103C8T6 Connections:**
- **SPI1 Color Display** (hardware SPI):
  - MOSI: PA7 (SPI1_MOSI)
  - SCK: PA5 (SPI1_SCK)
  - CS: PA4 or any GPIO (chip select, software controlled)
  - DC: PB0 or any GPIO (data/command)
  - RST: PB1 or any GPIO (reset)
- **I2C1 Bus** (shared by multiple devices):
  - SDA: PB7 (I2C1_SDA)
  - SCL: PB6 (I2C1_SCL)
  - **Devices on I2C bus**:
    - MB85RC256V FRAM (address 0x50)
    - AS5600 Magnetic Encoder (address 0x36, bezel rotation)
    - TSL2561 or BH1750 Light Sensor (address 0x29 or 0x23, auto-dimming)
  - **Pull-ups**: 4.7kΩ resistors on SDA/SCL (may be built into breakout modules)
- **Push Button**: Any GPIO (e.g., PA0, pulled high internally, active low)
- **PWM Output** (solenoid control):
  - TIM2_CH1 on PA0 or TIM3_CH1 on PA6 (configurable, 30 Hz PWM)
- **ADC Inputs** (pressure sensors):
  - PA1, PA2, PA3, PA4 (ADC1_IN1, IN2, IN3, IN4)
  - 4 channels for: Manifold, Dome Top, Dome Bottom, Input Pressure

**Software Libraries:**
- **Display**: Adafruit_SSD1351 or Adafruit_SSD1331 (for color OLED) - works with STM32
- **Graphics**: Adafruit_GFX (for drawing primitives, text, colors) - works with STM32
- **Magnetic Encoder**: AS5600 library or custom I2C read
- **Light Sensor**: Adafruit_TSL2561 or BH1750 library - works with STM32
- **FRAM**: Adafruit_FRAM_I2C library or custom I2C read/write functions
- **CAN**: STM32 bxCAN HAL library or custom implementation
- **Button**: Debouncing in software (no STM32-specific library needed)

**Interrupt and Polling:**
- Magnetic encoder polled at 50-100 Hz (more than adequate for human input)
- Light sensor polled at 1-5 Hz (ambient light changes slowly)
- Button uses Bounce2 library for debouncing
- Display updates in main loop (non-blocking, 10 Hz for smooth color transitions)

**Auto-Dimming Algorithm:**
```cpp
// Pseudocode for auto-brightness adjustment
uint8_t calculateBrightness(uint16_t lux) {
  // Lux ranges (approximate):
  // Direct sunlight: 10,000+ lux → 100% brightness
  // Overcast day: 1,000 lux → 80% brightness
  // Indoor/dusk: 100 lux → 50% brightness
  // Night/dark: <10 lux → 15-20% brightness (minimum readable)

  if (lux > 5000) {
    return 255;  // 100% brightness (full daylight)
  } else if (lux > 500) {
    return map(lux, 500, 5000, 128, 255);  // 50-100% (bright conditions)
  } else if (lux > 50) {
    return map(lux, 50, 500, 64, 128);  // 25-50% (indoor/dusk)
  } else {
    return map(lux, 0, 50, 38, 64);  // 15-25% (night, min readable)
  }
}

// Apply with smoothing to prevent flicker from shadows
currentBrightness = (currentBrightness * 0.9) + (targetBrightness * 0.1);
display.setBrightness(currentBrightness);
```

**Manual Override:**
- User can set manual brightness in settings menu (overrides auto)
- Options: Auto, 25%, 50%, 75%, 100%
- Default: Auto

**Color Mapping:**
```cpp
// Pseudocode for aggression → background color
uint16_t getAggressionColor(uint8_t aggression) {
  if (aggression <= 3) {
    // Blue to cyan gradient
    return interpolateColor(RGB(0,0,255), RGB(0,255,255), aggression, 1, 3);
  } else if (aggression <= 6) {
    // Cyan to yellow gradient
    return interpolateColor(RGB(0,255,255), RGB(255,255,0), aggression, 4, 6);
  } else {
    // Yellow to red gradient
    return interpolateColor(RGB(255,255,0), RGB(255,0,0), aggression, 7, 10);
  }
}
```

#### Packaging Details

**Gauge Pod Assembly:**
```
         Front View                    Side View (Cross-Section)
    ┌─────────────────┐           ┌─────────────────────────┐
    │  ╔═══════════╗  │           │    Rotating Bezel       │
    │  ║           ║  │◄───Bezel  │   ┌─────────────┐      │
    │  ║  DISPLAY  ║  │   (rotates│   │╱╱╱╱╱magnet╱╱│◄─┐   │
    │  ║           ║  │   around  │   └─────────────┘  │   │
    │  ║  7.2 PSI  ║  │   display)│                     │   │
    │  ║           ║  │           │   ┌─────────────┐  │   │
    │  ╚═══════════╝  │           │   │   Display   │  │   │
    │                 │           │   │   (Color    │  │   │
    │      [BTN]      │◄──Button  │   │    OLED)    │  │   │
    └─────────────────┘  (center  │   └─────────────┘  │   │
         60mm dia         or edge)│                     │   │
                                  │   ┌─────────────┐  │   │
       Bezel marks:               │   │  AS5600 PCB │◄─┘   │
         1 2 3 ... 10             │   │  (magnetic  │      │
         (optional)                │   │   encoder)  │      │
                                  │   └─────────────┘      │
                                  │                         │
                                  │   Wire bundle out ───►  │
                                  └─────────────────────────┘

         Magnet rotates with bezel
                   ↓
         AS5600 reads angle via magnetic field
                   ↓
         STM32 detects rotation (I2C)
```

**Mechanical Design:**

1. **Rotating Bezel**:
   - Outer ring that rotates around fixed display center
   - Ball bearing or low-friction bushing for smooth rotation
   - 10 mechanical detents (one per aggression level)
   - Detents can be spring-loaded ball detents or magnetic (like camera lens)
   - Optional: Printed scale (1-10) on bezel face or alignment marks

2. **Magnet Mounting**:
   - Small diametrically-magnetized magnet (6mm dia, 2mm thick)
   - Mounted to back of rotating bezel (centered over sensor)
   - Magnet spins with bezel, sensor reads angular position

3. **Sensor PCB**:
   - AS5600 magnetic encoder IC on small PCB
   - Mounted behind display, stationary
   - Positioned so magnet passes over sensor during rotation
   - I2C connection to main STM32 controller

4. **Display Mount**:
   - Fixed to gauge housing (does not rotate)
   - Color OLED centered in bezel opening
   - Flush-mounted or slightly recessed

5. **Button Integration**:
   - Option A: Center of display (press entire display like a button)
   - Option B: Small side button on housing at 3 or 9 o'clock
   - Option C: Bezel can be pushed inward (adds complexity)

**Considerations:**
- Bezel must rotate freely but not wobble
- Detents must be strong enough to feel but not too stiff
- Cable management: wires must not twist with bezel rotation (only magnet rotates)
- **Light sensor opening**: Small hole (2-3mm) in gauge face for ambient light sensor
  - Position at top or side of display
  - Should not be obvious or distract from clean aesthetic
  - Optionally hide behind semi-transparent plastic
- Weatherproofing: Seal between rotating bezel and housing
- Vibration resistance: Loctite on set screws, potting on PCB
- 3D printing or CNC machining for custom housing

#### Benefits of This Design

1. **Professional OEM Integration**: Looks like high-end factory equipment, not DIY
2. **Instant Visual Feedback**: Color-changing background instantly shows aggression level (even in peripheral vision)
3. **Intuitive Control**: Rotating bezel feels premium (like luxury watch or camera lens)
4. **Tactile Satisfaction**: Physical detent clicks provide satisfying feedback at each level
5. **Glanceable**: Large boost number + color background = instant situation awareness
6. **Quick Adjustment**: Change aggression mid-drive without taking eyes off road
7. **No Menus**: Direct manipulation - rotate bezel, see color change, done
8. **Fail-Safe**: Physical button press required for fault acknowledgment
9. **Serviceability**: Removable from pod, automotive-grade connector
10. **Unique**: No commercial boost controller has this level of UI sophistication
11. **Auto-Dimming**: Professional OEM feature - display brightness adapts to ambient light
12. **Night-Friendly**: Won't blind you at night, fully readable in daylight
13. **Cost**: ~$35-55 in UI components (color display, magnetic encoder, light sensor, custom housing)
    - Color OLED: ~$15-20
    - AS5600 magnetic encoder: ~$5-8
    - TSL2561 light sensor: ~$3-5
    - Magnet + detents: ~$5
    - Housing/bezel: 3D printed or CNC'd (~$5-10 in materials)

#### Alternative Layouts

**Minimalist** (no separate button):
- Display itself is pressable (like smartwatch)
- Bezel rotation + display press = all functions
- Cleanest aesthetic, no external button visible

**Extended** (RGB LED ring):
- RGB LED ring between display and bezel
- Ring color indicates state: Green = OK, Yellow = Limiting, Red = Fault, flashing = overboost
- Adds visual feedback in peripheral vision
- Complements the aggression color background

**Budget** (monochrome display + visual indicators):
- Use monochrome OLED instead of color (~$8 vs ~$18)
- Add simple RGB LED next to display to indicate aggression
- Loses the color-changing background magic but still functional
- Saves ~$10

---

## 6. Software Architecture

### 6.1 Module Breakdown

#### Core Modules
1. **Sensor Manager**
   - ADC sampling
   - Filtering and noise reduction
   - Unit conversion (raw ADC → PSI)
   - Sensor health monitoring

2. **OBD2 Communication**
   - Asynchronous OBD2 polling
   - PID request/response handling
   - Torque data extraction
   - Communication error handling

3. **Control Algorithm**
   - Torque error calculation
   - PID or adaptive control law
   - Aggression scaling
   - PWM output calculation

4. **Adaptive Learning**
   - Input pressure monitoring
   - Duty cycle → pressure mapping
   - Model parameter updates
   - FRAM persistence (fast, unlimited writes)

5. **Safety Monitor**
   - Continuous limit checking
   - Fault detection logic
   - Emergency shutdown procedures
   - Fault logging to FRAM

6. **Configuration Manager**
   - Load/save user settings to FRAM
   - Parameter validation
   - Default value handling

7. **User Interface**
   - Serial command parser (USB)
   - Display updates (color OLED)
   - Encoder input handling
   - Configuration menu system

8. **Data Logger** (optional future enhancement)
   - High-speed data capture
   - External SD card module via SPI
   - Fault event recording
   - CSV export for analysis

### 6.2 State Machine

```
States:
├─ INIT: Power-on, sensor checks, load configuration
├─ CALIBRATION: System characterization (mandatory on first startup)
│  ├─ Run step response tests
│  ├─ Measure pneumatic system dynamics
│  ├─ Calculate initial PID gains, rate limits, learning rates
│  └─ Store baseline data to FRAM
├─ IDLE: Engine off or boost control disabled
├─ STANDBY: Engine running, no boost demand
├─ ACTIVE: Torque-following control active
├─ LIMITING: At maximum boost limit
├─ FAULT: Recoverable fault (e.g., overboost)
│  └─ Auto-recovery when boost < MAX_BOOST/2
└─ EMERGENCY: Critical fault, boost disabled permanently until reset
```

**State Transitions**:
- `INIT → CALIBRATION`: If no calibration data in FRAM (first startup)
- `INIT → IDLE`: If calibration data exists and valid
- `CALIBRATION → IDLE`: After successful calibration
- `IDLE → STANDBY`: Engine starts
- `STANDBY → ACTIVE`: Torque demand detected
- `ACTIVE → LIMITING`: Boost exceeds MAX_BOOST
- `ACTIVE/LIMITING → FAULT`: Boost exceeds OVERBOOST_THRESHOLD
- `FAULT → STANDBY`: Auto-recovery (boost < MAX_BOOST/2)
- `Any → EMERGENCY`: Critical sensor failure or safety violation
- `EMERGENCY → INIT`: Manual reset required

### 6.3 Timing Requirements

- **Main loop**: 50-100 Hz (10-20 ms period)
- **Sensor sampling**: 100 Hz or faster (pressure sensors via ADC)
- **OBD2 periodic broadcast**: ~100 Hz once enabled (torque + RPM)
  - HPTuners logs show ~15 Hz for 60+ channels; periodic broadcast is faster
  - Asynchronous listening (non-blocking)
  - Critical for responsive torque-following control
- **PWM output**: 30 Hz (MAC solenoid, configurable)
- **Display update**: 10 Hz (smooth color transitions, readable text)
- **Light sensor**: 1-5 Hz (ambient light changes slowly)
- **Data logging**: 50-100 Hz (SD card, optional)

### 6.4 Development Phases

**Phase 1: Foundation**
- Sensor reading and calibration
- PWM output generation
- Basic safety limits (manifold pressure only)
- Serial configuration interface

**Phase 2: OBD2 Integration**
- OBD2 communication library
- Torque data retrieval
- Simple torque-following control (no learning)

**Phase 3: Advanced Control**
- Adaptive learning implementation
- Aggression tuning
- Fault handling and logging

**Phase 4: Polish**
- Data logging to SD card
- Improved UI
- Diagnostics and tuning tools

### 6.5 Hardware Abstraction Layer (HAL)

**Critical Architectural Constraint**: All hardware-specific code must be isolated behind a Hardware Abstraction Layer to enable microcontroller portability without refactoring application logic.

#### Purpose

The HAL allows switching microcontrollers (STM32 → Teensy → ESP32, etc.) without rewriting control algorithms, state machines, or business logic. Only the HAL implementation changes.

#### Architecture

```
┌─────────────────────────────────────────────────┐
│         APPLICATION LAYER                       │
│  - Control Algorithm (PID, Fuzzy, FF)           │
│  - State Machine                                │
│  - Safety Monitor                               │
│  - Adaptive Learning                            │
│  - Configuration Manager                        │
│  - User Interface Logic                         │
└────────────────┬────────────────────────────────┘
                 │ Uses HAL interface (abstract)
┌────────────────▼────────────────────────────────┐
│         HARDWARE ABSTRACTION LAYER              │
│  - ADC interface                                │
│  - PWM interface                                │
│  - CAN/OBD2 interface                           │
│  - I2C interface                                │
│  - SPI interface                                │
│  - GPIO interface                               │
│  - Timer/Clock interface                        │
│  - Non-volatile storage interface               │
└────────────────┬────────────────────────────────┘
                 │ Implemented by platform-specific code
┌────────────────▼────────────────────────────────┐
│         PLATFORM IMPLEMENTATION                 │
│  STM32: HAL_STM32.cpp                           │
│  Teensy: HAL_Teensy.cpp                         │
│  ESP32: HAL_ESP32.cpp                           │
│  Simulator: HAL_Simulator.cpp                   │
└─────────────────────────────────────────────────┘
```

#### HAL Interface Requirements

**1. ADC Interface**
```cpp
// Abstract interface (application layer calls this)
float HAL_ReadADC(uint8_t channel);           // Returns voltage (0.0 - 3.3V)
void HAL_InitADC(uint8_t channel);            // Initialize ADC channel
```

**2. PWM Interface**
```cpp
void HAL_InitPWM(uint8_t pin, uint16_t freq); // Initialize PWM output
void HAL_SetPWM(uint8_t pin, float duty);     // Set duty cycle (0.0 - 1.0)
```

**3. CAN/OBD2 Interface**
```cpp
bool HAL_CANInit(uint32_t baudrate);          // Initialize CAN bus
bool HAL_CANSend(uint32_t id, uint8_t* data, uint8_t len);
bool HAL_CANReceive(uint32_t* id, uint8_t* data, uint8_t* len);
bool HAL_CANAvailable();                      // Check for received messages
```

**4. I2C Interface**
```cpp
void HAL_I2CInit();
bool HAL_I2CWrite(uint8_t addr, uint8_t* data, uint8_t len);
bool HAL_I2CRead(uint8_t addr, uint8_t* data, uint8_t len);
```

**5. SPI Interface**
```cpp
void HAL_SPIInit(uint32_t speed);
void HAL_SPITransfer(uint8_t* txData, uint8_t* rxData, uint16_t len);
```

**6. GPIO Interface**
```cpp
void HAL_GPIOInit(uint8_t pin, uint8_t mode); // mode: INPUT, OUTPUT, etc.
bool HAL_GPIORead(uint8_t pin);
void HAL_GPIOWrite(uint8_t pin, bool state);
```

**7. Timer/Clock Interface**
```cpp
uint32_t HAL_GetMillis();                     // Milliseconds since boot
uint32_t HAL_GetMicros();                     // Microseconds since boot
void HAL_DelayMs(uint32_t ms);
```

**8. Non-Volatile Storage Interface**
```cpp
void HAL_NVMInit();
bool HAL_NVMWrite(uint32_t address, uint8_t* data, uint16_t len);
bool HAL_NVMRead(uint32_t address, uint8_t* data, uint16_t len);
```

**9. Serial/Debug Interface**
```cpp
void HAL_SerialInit(uint32_t baudrate);
void HAL_SerialPrint(const char* str);
bool HAL_SerialAvailable();
char HAL_SerialRead();
```

#### Platform Implementations

**STM32F103C8T6 Implementation:**
- Uses STM32 HAL library or direct register access
- ADC via ADC1 peripheral
- PWM via TIM2/TIM3
- CAN via bxCAN peripheral + SN65HVD230 transceiver
- I2C via I2C1 peripheral
- NVM via I2C to external FRAM (MB85RC256V)

**Teensy 4.1 Implementation:**
- Uses Arduino/Teensy libraries
- ADC via analogRead()
- PWM via analogWrite() or hardware timers
- CAN via FlexCAN_T4 library
- NVM via internal EEPROM or external FRAM

**Simulator Implementation:**
- Returns simulated sensor values
- Logs PWM commands to file/console
- Simulates CAN responses from physics model
- Uses file I/O for NVM persistence

#### Benefits

1. **Portability**: Entire application layer compiles for any platform with HAL implementation
2. **Testability**: Simulator HAL enables PC-based testing without hardware
3. **Maintainability**: Hardware changes isolated to single file per platform
4. **Flexibility**: Easy to upgrade microcontroller (STM32F103 → STM32H7, etc.)
5. **Prototyping**: Start development on one platform, migrate to production hardware later
6. **Future-proofing**: When STM32F103 becomes obsolete, swap HAL implementation

#### Implementation Guidelines

**Application Layer Rules:**
- **NEVER** include platform-specific headers (`stm32f4xx.h`, `Arduino.h`, etc.)
- **NEVER** call platform-specific functions directly
- **ONLY** call HAL interface functions
- All hardware interaction goes through HAL

**HAL Layer Rules:**
- Provide consistent interface across all platforms
- Handle platform quirks internally (different ADC resolution, voltage ranges, etc.)
- Normalize outputs (e.g., always return voltage 0.0-3.3V regardless of ADC bits)
- Abstract timing differences (different timer peripherals, clock speeds)

**Build System:**
- PlatformIO environments for each platform:
  ```ini
  [env:stm32_blackpill]
  platform = ststm32
  board = blackpill_f411ce
  build_flags = -D PLATFORM_STM32
  build_src_filter = +<*> +<hal/HAL_STM32.cpp>

  [env:teensy41]
  platform = teensy
  board = teensy41
  build_flags = -D PLATFORM_TEENSY
  build_src_filter = +<*> +<hal/HAL_Teensy.cpp>

  [env:simulator]
  platform = native
  build_flags = -D PLATFORM_SIMULATOR
  build_src_filter = +<*> +<hal/HAL_Simulator.cpp>
  ```

#### Migration Example

If switching from STM32F103 to ESP32:
1. Write `HAL_ESP32.cpp` implementing all HAL functions
2. Update PlatformIO environment
3. Recompile
4. **Application layer code unchanged**

**Zero** changes to:
- Control algorithms
- State machine
- Safety logic
- Configuration management
- Learning tables

This HAL constraint is **mandatory** from day one - not a future refactoring task.

### 6.6 Development Environment and Project Structure

**Recommended: PlatformIO with VSCode**

#### Why PlatformIO (Not Arduino IDE)

**PlatformIO advantages for this project:**
- ✅ **HAL architecture support**: Multiple build environments for different platforms
- ✅ **Professional code organization**: Proper folder structure for complex projects
- ✅ **Built-in debugging**: Hardware debugger support (ST-Link, J-Link)
- ✅ **Dependency management**: Auto-downloads libraries, manages versions
- ✅ **Multiple build targets**: Sniffer, controller, simulator in one project
- ✅ **Fast compilation**: Incremental builds, parallel compilation
- ✅ **VSCode integration**: IntelliSense, Git, find/replace across project

**Arduino IDE limitations:**
- ❌ Poor for multi-file projects (8+ modules in this project)
- ❌ No HAL support (can't easily switch platforms)
- ❌ Limited debugging (printf only)
- ❌ Manual library management
- ❌ Single sketch mindset

#### Project Structure

```
SpoolTool/
├── platformio.ini                 # Build configuration
├── README.md
├── DESIGN.md
├── src/                           # Application source code
│   ├── main.cpp                   # Entry point
│   ├── config/
│   │   ├── Config.h               # User-configurable parameters
│   │   └── Config.cpp
│   ├── control/
│   │   ├── ControlAlgorithm.h
│   │   ├── ControlAlgorithm.cpp
│   │   ├── PIDController.cpp
│   │   ├── FuzzyLogic.cpp
│   │   ├── FeedForward.cpp
│   │   └── AdaptiveLearning.cpp
│   ├── sensors/
│   │   ├── SensorManager.h
│   │   ├── SensorManager.cpp
│   │   ├── PressureSensor.cpp
│   │   └── Calibration.cpp
│   ├── obd2/
│   │   ├── OBD2Manager.h
│   │   ├── OBD2Manager.cpp
│   │   ├── UDS.cpp               # UDS session + 0x2C/0x2A periodic setup
│   │   └── StandardPIDs.cpp      # OBD2 Service 0x01
│   ├── safety/
│   │   ├── SafetyMonitor.h
│   │   ├── SafetyMonitor.cpp
│   │   ├── FaultManager.cpp
│   │   └── OverboostLearning.cpp
│   ├── storage/
│   │   ├── FRAMManager.h
│   │   ├── FRAMManager.cpp
│   │   └── MemoryMap.h
│   ├── ui/
│   │   ├── Display.h
│   │   ├── Display.cpp
│   │   ├── Encoder.cpp
│   │   ├── LightSensor.cpp
│   │   └── Screens.cpp
│   ├── hal/
│   │   ├── HAL.h                  # Hardware abstraction interface
│   │   ├── HAL_STM32.c            # STM32 Blue Pill implementation
│   │   ├── HAL_Teensy.cpp         # Teensy 4.1 implementation (future)
│   │   └── HAL_Simulator.cpp      # PC simulator implementation
│   └── utils/
│       ├── StateMachine.h
│       ├── StateMachine.cpp
│       └── Logging.cpp
├── include/
│   └── (public headers if needed)
├── lib/
│   └── (external libraries)
├── test/
│   ├── test_pid/
│   ├── test_sensors/
│   └── test_safety/
├── tools/
│   ├── sniffer/                   # CAN sniffer firmware
│   │   ├── platformio.ini
│   │   └── src/
│   │       └── sniffer.cpp
│   └── scripts/
│       ├── capture.js             # Node.js CAN capture
│       └── analyze_dids.py        # DID analysis
└── docs/
    └── (additional documentation)
```

#### PlatformIO Configuration (platformio.ini)

Note: Black Pill (STM32F411) was explored early, but it lacks bxCAN. Blue Pill is the current target.

```ini
[platformio]
default_envs = stm32_bluepill

; STM32 Blue Pill - Primary target (STM32F103C8T6)
[env:stm32_bluepill]
platform = ststm32
board = bluepill_f103c8
framework = stm32cube
build_flags =
    -D PLATFORM_STM32
    -D HAL_CAN_MODULE_ENABLED
    -D USE_HAL_DRIVER
    -D STM32F103xB
    -I include
    -std=c11
monitor_speed = 115200
upload_protocol = stlink
debug_tool = stlink

; CAN Sniffer - For UDS reverse engineering
[env:can_sniffer]
platform = ststm32
board = bluepill_f103c8
framework = stm32cube
build_flags =
    -D CAN_SNIFFER
    -D HAL_CAN_MODULE_ENABLED
    -D USE_HAL_DRIVER
    -D STM32F103xB
    -I tools/sniffer/src
    -I include
    -std=c11
build_src_filter =
    -<*>
    +<../tools/sniffer/>
monitor_speed = 115200
upload_protocol = stlink

; PC Simulator - Testing without hardware
[env:simulator]
platform = native
build_flags =
    -D PLATFORM_SIMULATOR
    -std=c11
build_src_filter =
    +<*>
    -<hal/HAL_STM32.c>
board = teensy41
build_flags =
    -D PLATFORM_TEENSY
build_src_filter =
    +<*>
    +<hal/HAL_Teensy.cpp>
    -<hal/HAL_STM32.cpp>
    -<hal/HAL_Simulator.cpp>

; PC Simulator - Testing without hardware
[env:simulator]
platform = native
build_flags =
    -D PLATFORM_SIMULATOR
    -std=c++11
build_src_filter =
    +<*>
    +<hal/HAL_Simulator.cpp>
    -<hal/HAL_STM32.cpp>
    -<hal/HAL_Teensy.cpp>

; CAN Sniffer - Separate build for reverse engineering
[env:can_sniffer]
platform = ststm32
board = blackpill_f411ce
build_flags =
    -D CAN_SNIFFER
    -D HAL_CAN_MODULE_ENABLED
build_src_filter =
    -<*>
    +<tools/sniffer/>
upload_protocol = stlink
```

#### Setup Instructions

**1. Install PlatformIO:**
```bash
# Install VSCode from https://code.visualstudio.com/
# Then install PlatformIO extension from VSCode marketplace
```

**2. Create Project:**
```bash
mkdir SpoolTool
cd SpoolTool
pio project init --board bluepill_f103c8
```

**3. Build:**
```bash
# Build for STM32 Blue Pill
pio run -e stm32_bluepill

# Build CAN sniffer
pio run -e can_sniffer

# Build simulator
pio run -e simulator
```

**4. Upload:**
```bash
# Upload to Blue Pill via ST-Link
pio run -e stm32_bluepill --target upload

# Optional: USB bootloader (if installed)
# pio run -e stm32_bluepill --target upload --upload-port /dev/ttyACM0
```

**5. Debug:**
```bash
# Start debugging session with ST-Link
pio debug -e stm32_blackpill
```

**6. Serial Monitor:**
```bash
# Monitor serial output
pio device monitor
```

#### Development Workflow

**Phase 1: CAN Sniffer**
```bash
pio run -e can_sniffer --target upload
node tools/scripts/capture.js
python tools/scripts/analyze_dids.py
```

**Phase 2: Main Controller Development**
```bash
# Write code in src/
# Build and upload
pio run -e stm32_blackpill --target upload

# Monitor serial output
pio device monitor
```

**Phase 3: Simulator Testing**
```bash
# Test control algorithms on PC
pio run -e simulator
.//.pio/build/simulator/program
```

#### HAL Switching Example

**To switch from STM32 to Teensy later:**
1. Change default environment: `default_envs = teensy41`
2. Rebuild: `pio run`
3. Upload: `pio run --target upload`

**Zero application code changes required** - HAL handles all platform differences.

#### Debugging Tips

**Hardware Debugging (ST-Link required):**
- Set breakpoints in VSCode
- Step through code
- Inspect variables
- Watch expressions
- Real-time debugging on target

**Software Debugging (Simulator):**
- Run on PC with full debugger (GDB)
- Test control algorithms without hardware
- Inject sensor values
- Verify safety logic

---

## 7. Simulation and Testing

### 7.1 Test Harness / Car Simulator

**Purpose**: Test control logic in a safe, reproducible environment before running on actual engine.

#### Architecture

**Software-in-the-Loop (SIL) Simulator**

The simulator replaces physical sensors and actuators with physics-based models:

```
┌─────────────────────────────────────────────────────────┐
│                   Test Harness                          │
│  ┌────────────────────────────────────────────────┐     │
│  │         CONTROL LOGIC (Real Code)              │     │
│  │  ┌──────────────────────────────────────────┐  │     │
│  │  │ - Sensor Manager                         │  │     │
│  │  │ - Control Algorithm (PID, Fuzzy, FF)     │  │     │
│  │  │ - Safety Monitor                         │  │     │
│  │  │ - Learning Tables                        │  │     │
│  │  │ - State Machine                          │  │     │
│  │  └──────────────────────────────────────────┘  │     │
│  │         ▲                            │          │     │
│  │         │ Simulated                  │ PWM      │     │
│  │         │ Sensor Data                │ Output   │     │
│  │         │                            ▼          │     │
│  └─────────┼────────────────────────────┼──────────┘     │
│            │                            │                │
│  ┌─────────┴────────────────────────────▼──────────┐     │
│  │         PHYSICS SIMULATOR                       │     │
│  │  ┌──────────────────────────────────────────┐   │     │
│  │  │ Pneumatic System Model                   │   │     │
│  │  │ - Duty Cycle → Dome Pressures            │   │     │
│  │  │ - Delays, time constants, non-linearities│   │     │
│  │  └──────────────────────────────────────────┘   │     │
│  │  ┌──────────────────────────────────────────┐   │     │
│  │  │ Wastegate Model                          │   │     │
│  │  │ - Dome Pressure Δ → Wastegate Position   │   │     │
│  │  │ - Spring force, flow dynamics            │   │     │
│  │  └──────────────────────────────────────────┘   │     │
│  │  ┌──────────────────────────────────────────┐   │     │
│  │  │ Turbo Model                              │   │     │
│  │  │ - Exhaust flow + Wastegate → Boost       │   │     │
│  │  │ - Spool dynamics, compressor map         │   │     │
│  │  └──────────────────────────────────────────┘   │     │
│  │  ┌──────────────────────────────────────────┐   │     │
│  │  │ Engine Model                             │   │     │
│  │  │ - RPM + Boost + Throttle → Torque        │   │     │
│  │  │ - Volumetric efficiency, fuel limits     │   │     │
│  │  └──────────────────────────────────────────┘   │     │
│  │  ┌──────────────────────────────────────────┐   │     │
│  │  │ Driver Model                             │   │     │
│  │  │ - Throttle input → Torque demand         │   │     │
│  │  │ - Various drive scenarios                │   │     │
│  │  └──────────────────────────────────────────┘   │     │
│  └───────────────────────────────────────────────┘     │
│                                                         │
│  ┌───────────────────────────────────────────────┐     │
│  │  VISUALIZATION / LOGGING                      │     │
│  │  - Real-time plots (boost, duty cycle, etc.)  │     │
│  │  - State machine visualization                │     │
│  │  - Fault injection                            │     │
│  │  - Scenario playback                          │     │
│  └───────────────────────────────────────────────┘     │
└─────────────────────────────────────────────────────────┘
```

#### Simulated Inputs

**1. Sensor Inputs** (replace physical ADC readings):
- Manifold pressure (calculated from turbo model)
- Dome top pressure (from pneumatic model)
- Dome bottom pressure (from pneumatic model)
- Input air pressure (configurable, can simulate variations)

**2. OBD2 Data** (from engine + ECU model):
- Desired Brake Torque (from driver + ECU intervention model)
- Engine Brake Torque (model-based flywheel estimate)
- Engine RPM (from scenario or manual input)
- Throttle position (from driver model)
- Engine coolant temp, intake air temp (configurable)

**3. Test Scenarios**:
- Full throttle pull from 2000-7000 RPM
- Partial throttle cruise
- Quick throttle stabs (traction control events)
- Gear changes (torque drop then spike)
- Overboost conditions (fault testing)
- Sensor failures
- Varying input air pressure

#### Physics Models

**Pneumatic System Model:**
```
Input: PWM duty cycle (0-100%)
Output: Dome top pressure, Dome bottom pressure

Model:
- First-order lag with time constant (from calibration)
- Pressure = f(DutyCycle, InputPressure, TimeConstant)
- Can inject delays, non-linearities, hysteresis
```

**Wastegate Model:**
```
Input: Dome pressure differential (Top - Bottom)
Output: Wastegate position (0-100% open)

Model:
- Force balance: Pressure force vs Spring force
- Position = f(PressureDelta, SpringRate, PreLoad)
- Flow through wastegate = f(Position, ExhaustPressure)
```

**Turbo Model:**
```
Input: Exhaust mass flow, wastegate flow, compressor speed
Output: Boost pressure, turbo RPM

Model:
- Compressor map lookup (pressure ratio vs mass flow)
- Inertia (spool up/down time constants)
- BoostPressure = f(ExhaustEnergy - WastegateBypass, TurboRPM)
```

**Engine Model:**
```
Input: RPM, boost pressure, throttle position
Output: Actual torque, exhaust flow

Model:
- Torque = f(RPM, VolumetricEfficiency(Boost), ThrottlePosition)
- ExhaustFlow = f(Torque, RPM, AFR)
- Fuel/timing limits at high boost
```

**Driver + ECU Model:**
```
Input: Test scenario
Output: Desired brake torque (ECU's target)

Model chain:
1. Driver input (throttle position) → Raw torque request
2. ECU interventions:
   - Traction control (simulates wheel slip detection, reduces torque)
   - Stability control (simulates yaw correction, reduces torque)
   - Torque limiters (simulates transmission protection, cold-start limits)
3. Final output: Desired Brake Torque (what ECU actually wants)

Scenarios:
- WOT (Wide Open Throttle) pull - no intervention
- WOT with simulated wheel slip - traction control cuts torque
- Part throttle cruise - steady delivered torque
- Transient throttle inputs
- Customizable drive cycles with configurable intervention events
```

**Note**: Simulating "Desired Brake Torque" properly requires modeling ECU intervention logic. Start simple (no interventions) and add complexity as needed for testing.

#### Test Capabilities

**1. Functional Testing**
- Verify control loop responds correctly to torque error
- Test aggression scaling (low vs high aggression behavior)
- Validate safety limits (MAX_BOOST, OVERBOOST_THRESHOLD)
- Test state machine transitions
- Verify learning table updates

**2. Fault Testing**
- Inject sensor failures (manifold pressure, dome sensors)
- Simulate overboost scenarios
- Test recovery behavior
- Verify fault logging

**3. Performance Testing**
- Measure boost response time
- Quantify overshoot/undershoot
- Test different aggression settings
- Validate learning convergence

**4. Regression Testing**
- Suite of test scenarios that must pass before code changes accepted
- Compare before/after control behavior
- Automated pass/fail criteria

#### Implementation Options

**Option A: C++ Simulator (Recommended for Phase 1)**
- Same codebase as firmware, just replace HAL (Hardware Abstraction Layer)
- Compile for PC (Linux/Mac/Windows) instead of STM32 embedded target
- Fast execution, easy debugging with gdb/IDE
- Can use plotting libraries (matplotlib via Python bindings, or export CSV)

**Option B: Python Simulator**
- Control logic reimplemented in Python (easier prototyping)
- Rich visualization (matplotlib, plotly)
- Easier to modify physics models
- Risk: Python code diverges from actual C++ firmware

**Option C: MATLAB/Simulink**
- Industry-standard for control system design
- Excellent visualization and analysis tools
- Can generate C code from Simulink models
- Requires MATLAB license

**Recommendation**: Start with Option A (C++ simulator), add Python visualization scripts that read CSV logs.

#### Deliverables

**1. Simulator Code**
- Physics models for pneumatic, wastegate, turbo, engine
- Test scenario definitions
- Automated test suite

**2. Visualization Tools**
- Real-time plotting (boost, duty cycle, torque error, state)
- Post-processing scripts for detailed analysis
- Learning table visualization (3D plots of gain tables)

**3. Test Scenarios**
- Baseline "good" scenarios (normal operation)
- Edge cases (rapid transients, high RPM, low RPM)
- Fault scenarios (sensor failures, overboost)
- Regression test suite

**4. Documentation**
- How to run simulator
- How to add new test scenarios
- How to interpret results

### 7.2 Hardware-in-the-Loop (HIL) Testing

**Purpose**: Test firmware on actual STM32 hardware with simulated sensors/actuators.

**Setup**:
- STM32F103 running real firmware
- PC generates simulated sensor voltages via DAC (Digital-to-Analog Converter)
- PC reads PWM output from STM32
- Physics simulator runs on PC, closes the loop

**Benefits**:
- Tests actual firmware on actual hardware
- Verifies timing, interrupts, real-time behavior
- Can catch hardware-specific bugs (ADC noise, PWM glitches)

**Implementation**:
- Use Arduino or another microcontroller as DAC/ADC interface
- USB serial connection for control and logging
- Same physics models as SIL simulator

### 7.3 Bench Testing

**Purpose**: Test with real pneumatic hardware before car installation.

**Setup**:
- STM32 connected to real sensors and solenoid
- Air pressure source (compressor or regulated shop air)
- Real wastegate actuator on bench
- No engine required

**Tests**:
- System characterization calibration
- Verify sensor readings
- Validate PWM → dome pressure response
- Test safety limits and fault detection
- Confirm learned parameters are reasonable

**Benefits**:
- De-risks car installation
- Validates hardware selection
- Can iterate on pneumatic routing, sensor placement

---

## 8. Torque Data Interface (Ford)

**Source of truth:** For the latest UDS request format, CAN IDs, byte mapping, scaling, and validation stats, refer to `docs/ford_torque_did.md`. This design doc defers to that file for torque data specifics.

**Current approach (summary):**
- Use UDS dynamic data identifiers (0x2C) + periodic broadcast (0x2A) to enable the torque stream.
- Consume the periodic CAN frames (0x6A0/0x6A1) for desired brake torque, engine brake torque, and RPM.
- Apply the validated scaling factor for engine brake torque from `docs/ford_torque_did.md`.
- Sniffer tooling should log raw frames for offline analysis when needed.

**Design integration:**
- OBD2Manager performs the session setup + periodic enable sequence on startup.
- Control loop consumes asynchronous torque updates with staleness handling.
- Any new torque discovery or validation work should be documented in `docs/ford_torque_did.md`.

---

## 9. Open Questions / Decisions Needed

### 9.1 Hardware Details
- [x] **DECIDED:** MAC 4-port pneumatic solenoid valve (see Section 2.6)
- [x] **DECIDED:** PWM frequency 30 Hz (25-30 Hz range, configurable)
- [x] **DECIDED:** Generic 5V analog sensors with voltage dividers (see Section 2.4)
  - User handling voltage divider design (5V → 3.3V)
  - Software will support calibration (ADC counts → PSI mapping)
- [x] **DECIDED:** Power from ignition-switched 12V power distribution panel (see Section 2.9)
  - STM32: 12V → 3.3V automotive buck (RECOM R-78E3.3-0.5) → 3V3 pin (bypasses onboard LDO)
  - MAC solenoid: 12V direct, switched via logic-level N-channel MOSFET (low-side)
  - Total draw: ~0.5-2.5A, 5A fuse recommended
  - Automatic power management via ignition signal (no battery drain)
  - TVS diode for load dump protection, bulk capacitor for cranking brownout tolerance

### 9.2 Control Algorithm
- [x] **DECIDED:** Hybrid approach (Adaptive PID + Fuzzy Logic + Feed-Forward)
- [x] **DECIDED:** Fuzzy logic for aggression-to-gain mapping
- [x] **DECIDED:** Anti-windup via clamping and back-calculation
- [x] **DECIDED:** Adaptive rate limiting based on measured system response
- [x] **DECIDED:** Initial PID gains calculated from mandatory system characterization
- [x] **DECIDED:** Learning rates derived from measured system dynamics (feed-forward: 0.001 base, up to 0.01 when stable; adaptive gains: 0.01-0.05)

### 9.3 User Interface
- [x] **DECIDED:** 60mm gauge pod installation (see Section 5.3 for full details)
  - 0.96" or 1.3" OLED display (128x64, I2C)
  - Single push button (mode select, fault acknowledge)
  - Rotary encoder (dynamic aggression adjustment)
  - USB/Serial for development and detailed configuration
  - No Bluetooth (simplicity, reliability)

### 9.4 Testing & Calibration
- [x] **DECIDED:** Mandatory system characterization on first startup (see Section 3.4)
  - Automated step response tests measure pneumatic system dynamics
  - Calculates initial PID gains, rate limits, and learning rates
  - 60-120 second procedure, engine OFF
- [x] **DECIDED:** Safe mode = calibration-derived conservative gains + gradual learning
- [ ] **CRITICAL**: Implement the periodic torque stream on STM32
  - **See `docs/ford_torque_did.md` for the current UDS sequence and mapping**
  - **Action items**:
    1. Implement the session setup + 0x2C/0x2A enable sequence
    2. Decode 0x6A0/0x6A1 and apply scaling
    3. Verify sustained periodic broadcast rate (~100 Hz nominal)
  - **Blocker for torque-following implementation**
- [ ] Bench testing procedure (before car installation)?
  - Can run calibration with engine off
  - Verify sensor readings, PWM output, dome pressure control
  - Test fault detection logic
  - **Cannot test OBD2/torque-following without car**

---

## 10. Next Steps

1. ✅ Review and refine this design document (updated for STM32 Blue Pill)
2. ✅ Finalize hardware component selection:
   - STM32F103C8T6 Blue Pill ($2-3)
   - MB85RC256V FRAM module ($5-8)
   - SN65HVD230 CAN transceiver ($2-3)
   - Sensors, solenoid, OLED, encoder (as specified)
3. **IMMEDIATE**: Implement periodic torque stream per `docs/ford_torque_did.md`
   - Use Blue Pill + SN65HVD230 transceiver
   - Enable periodic broadcast (0x2C/0x2A)
   - Decode 0x6A0/0x6A1 and confirm rate/validity
   - **Blocker for torque-following implementation**
4. **Set up development environment (see Section 6.6):**
   - Install VSCode + PlatformIO extension
   - Create SpoolTool project: `pio project init --board bluepill_f103c8`
   - Set up folder structure (src/, hal/, tools/, etc.)
   - Configure platformio.ini with multiple build environments
   - **Hardware needed**: ST-Link programmer (~$5) for debugging (optional but recommended)
5. **Build simulator/test harness (critical for safe development)**
   - Implement HAL_Simulator.cpp for PC-based testing
   - Create physics models (pneumatic, turbo, engine)
   - Test control algorithms without hardware risk
6. Begin Phase 1 implementation:
   - Implement HAL_STM32.c (ADC, PWM, CAN, I2C, SPI)
   - Sensor reading and calibration
   - PWM output generation
   - Basic safety limits
7. Develop bench test procedures
8. Create calibration and tuning procedures

---

## Appendix A: Key Advantages of This Design

1. **Full dome control**: True independent wastegate positioning, can pre-spool
2. **Fail-safe**: Cannot fail into dangerous overboost condition
3. **Torque-following**: More intelligent than boost-by-gear or manual duty cycle
4. **Factory ECU integration**: Works WITH traction/stability control, not against it
  - Uses "Desired Brake Torque" (ECU target) not raw driver demand
   - Automatically backs off when factory safety systems intervene
   - No fighting traction control or stability control
5. **Self-learning**: Adapts to air pressure variations automatically
6. **User-friendly**: No duty cycle tuning required
7. **Comprehensive safety**: Multiple layers of protection
8. **Data logging**: Built-in diagnostics and tuning support

## Appendix B: Comparison to Traditional Controllers

| Feature | Traditional Controller | This Design |
|---------|----------------------|-------------|
| Wastegate Control | Manifold pressure reference | Full dome control (air pressure) |
| Control Input | Boost pressure only | Desired Brake Torque (ECU target) + Engine Brake Torque (model estimate) + boost pressure |
| ECU Integration | None (can fight traction control) | Full (respects factory safety systems) |
| Configuration | Duty cycle tables | Boost limits + aggression |
| Pre-spool | No (needs exhaust pressure) | Yes (independent air control) |
| Fail-safe | Depends on spring | Guaranteed open (normally open solenoid) |
| Learning | Manual tuning required | Self-learning |
