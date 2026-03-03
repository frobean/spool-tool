# SpoolTool Hardware Configuration

**Platform:** STM32F103C8T6 Blue Pill (HiLetgo or compatible)

**Phase A Baseline:** Display/UI hardware deferred to future phase when funded. Serial terminal via UART for debugging.

**Note:** CAN sniffer uses UART output (PA9/PA10) instead of USB CDC. CAN is remapped to PB8/PB9 to keep USB free. Power the Blue Pill from the USB-to-UART adapter; the onboard USB can supply power, but isn't recommended for this setup.

---

## Pin Assignments

### CAN Bus (OBD2/UDS Communication)
| Blue Pill Pin | Function | Connected To |
|---------------|----------|--------------|
| **PB8** | CAN_RX | SN65HVD230 RX pin |
| **PB9** | CAN_TX | SN65HVD230 TX pin |

**CAN Transceiver Module (SN65HVD230):**
```
Blue Pill          SN65HVD230          OBD2 Connector
---------------------------------------------------------
PB9            →   TX
PB8            ←   RX
3V3            →   VCC
GND            →   GND
                   CANH            →   Pin 6
                   CANL            →   Pin 14
                   GND             →   Pin 4 or 5
```

**CRITICAL - CAN Bus Termination:**
- **OBD2 Port Connection (Most Common):** **DO NOT enable termination resistor**
  - Automotive CAN bus is already terminated by ECU (typically 120Ω)
  - Adding another 120Ω creates 60Ω total (parallel resistance) → signal integrity issues
  - Leave termination jumper **OPEN/DISABLED** on SN65HVD230 module
  - Verify: Multimeter between CAN-H and CAN-L should read ~60Ω (ECU + other modules)

- **Harness Splice Connection (Less Common):** May need termination if:
  - Tapping into CAN wires mid-harness (not at OBD2 port)
  - Your connection point is at the physical end of the bus
  - Consult wiring diagram to determine if you're at a bus endpoint
  - Only enable termination if required by bus topology

**When in doubt:** Leave termination **DISABLED** for OBD2 connection.

---

### Debug Serial (UART)
| Blue Pill Pin | Function | Connected To |
|---------------|----------|--------------|
| **PA9** | USART1 TX | FT232RL RX (USB-to-TTL adapter) |
| **PA10** | USART1 RX | FT232RL TX (optional, for commands) |

**FT232RL USB-to-TTL Adapter (3.3V logic):**
```
Blue Pill          FT232RL Adapter
---------------------------------
PA9 (TX)       →   RX
PA10 (RX)      →   TX (optional)
GND            →   GND
```

**UART Configuration:**
- Baud rate: 921600 (8N1)
- DMA mode for non-blocking transmission
- Ring buffer for CAN burst handling

**Note:** CAN sniffer uses UART instead of USB CDC for reliable logging. CAN is remapped to PB8/PB9, so USB remains available if needed.
**Tip:** For high baud rates, pre-drive PA9 high before enabling USART1 to suppress line noise while clocks stabilize (matches current firmware).

---

### ADC Inputs (Pressure Sensors)

**System Architecture:**
```
Intake Side:
  Manifold → [MAP PA0] → Boost control feedback

Pneumatic Control:
  Air tank (150 PSI) → Regulator (10 PSI) → [PA1] → MAC Solenoid → Wastegate Dome
                                                                       ├─ [Ptop PA2]
                                                                       └─ [Pbot PA3]
```

**All 4 Pressure Sensors Required for Phase A:**

| Pin | Function | Sensor | Purpose | Critical? |
|-----|----------|--------|---------|-----------|
| **PA0** | ADC1_CH0 | MAP sensor (OEM quality) | Manifold pressure (boost/vacuum) | ⚠️ YES - Safety |
| **PA1** | ADC1_CH1 | Regulator output (Walfront) | Pneumatic supply to solenoid (~10 PSI) | Control |
| **PA2** | ADC1_CH2 | Dome top (Walfront) | Wastegate dome top pressure | Control |
| **PA3** | ADC1_CH3 | Dome bottom (Walfront) | Wastegate dome bottom pressure | Control |

**Voltage Divider (if needed for MAP sensor):**
- STM32F103 ADC range: 0-3.3V
- If MAP sensor outputs 0.5-4.5V (GM/Bosch style):
  - R1=10kΩ, R2=22kΩ scales 4.5V → 3.09V ✓
- Ford OEM sensors may output 0-5V range - verify spec before ordering resistors
- Dome sensors (Walfront): Verify output voltage range, add dividers if >3.3V

---

### PWM Output (Solenoid Control)

| Blue Pill Pin | Function | Connected To |
|---------------|----------|--------------|
| **PA6** | TIM3_CH1 | MAC solenoid driver (via MOSFET/driver) |

**PWM Configuration:**
- Frequency: 25-30 Hz (MAC solenoids operate best in this range)
- Duty cycle: 0-100% (varies with boost target)
- Drive solenoid through N-channel MOSFET + flyback diode

---

### I2C Bus (FRAM Only - Phase A)

| Blue Pill Pin | Function | Connected To |
|---------------|----------|--------------|
| **PB6** | I2C1_SCL | FRAM clock |
| **PB7** | I2C1_SDA | FRAM data |

**FRAM Module (MB85RC256V):**
- Address: 0x50 (7-bit I2C)
- 32KB non-volatile storage
- Stores configuration, fault logs, learned parameters
- **Optional for Phase A** (can log to serial instead)

---

### Display / UI Hardware (DEFERRED - Phase D)

**Phase A Baseline:** No display hardware. Use USB serial terminal for debugging.

**Future (when funded):**
- Monochrome OLED (SSD1306, 128x64) recommended for RAM efficiency
- Alternative: Color OLED requires STM32F411 upgrade (more RAM)
- Rotary encoder for menu navigation
- Ambient light sensor for auto-dimming

**Reserved pins for future display:**
- I2C option: PB6/PB7 (shared with FRAM)
- SPI option: PA5/PA7 (SCK/MOSI) + PA4/PB0/PB1 (CS/DC/RST)

---

### GPIO (Safety & Control)

| Blue Pill Pin | Function | Purpose |
|---------------|----------|---------|
| **PC13** | LED (built-in) | Heartbeat / status indicator |
| **PB12** | Digital input | Optional: Clutch switch (safety interlock) |
| **PB13** | Digital input | Optional: Brake switch (safety interlock) |
| **PA8** | Digital output | Optional: Fault LED/relay driver |

---

### Power Supply

| Blue Pill Pin | Function | Input Range |
|---------------|----------|-------------|
| **5V** | 5V input (USB only) | 4.5-5.5V (development) |
| **3V3** | 3.3V input/output | 3.0-3.6V (production) |
| **GND** | Ground | Common ground with car chassis |

**Power Options:**
1. **USB-powered (development):**
   - Micro-USB provides 5V to Blue Pill's onboard LDO
   - LDO regulates to 3.3V for STM32 and peripherals
   - Use during bench testing, serial debugging, firmware development

2. **Car-powered (production):**
   - Use automotive-grade 12V → 3.3V buck converter (RECOM R-78E3.3-0.5)
   - Feed **3V3 pin** on Blue Pill (bypasses onboard LDO)
   - **DO NOT use generic LM2596 modules** - not automotive-qualified
   - **DO NOT connect car 12V directly to Blue Pill**
   - See DESIGN.md Section 2.9 for full protection circuit:
     - TVS diode for load dump protection (SMBJ18CA)
     - Bulk capacitor for cranking brownout tolerance
     - Automotive-qualified buck converter (6.5-42V input range)

**Current Budget:**
- STM32F103: ~50mA @ 3.3V
- CAN transceiver: ~10mA @ 3.3V
- OLED display (future): ~100mA @ 3.3V
- FRAM: <1mA @ 3.3V
- Sensors: ~10mA @ 3.3V
- **Total: ~250mA @ 3.3V** (RECOM R-78E3.3 rated 500mA, adequate margin)

---

## CAN Sniffer Configuration

**Complete wiring for CAN sniffer (development setup):**

```
FT232RL Adapter     Blue Pill       SN65HVD230       OBD2 Connector
------------------------------------------------------------------------
5V              →   5V
GND             →   GND         →   GND          →   Pin 5 (Light Blue - signal ground)
RX              ←   PA9 (TX)
TX              →   PA10 (RX - optional)
                    PB9         →   TX
                    PB8         ←   RX
                    3V3         →   VCC
                                    CANH         →   Pin 6 (Green - CAN-H)
                                    CANL         →   Pin 14 (Green/White - CAN-L)
```

**Power:**
- **Preferred:** FT232RL provides 5V from USB (~500mA available)
- Blue Pill onboard LDO regulates 5V → 3.3V for STM32 and peripherals
- **Allowed but not recommended:** power via Blue Pill micro-USB (use only if adapter power isn't available)
- Total current draw: ~60-100mA (Blue Pill + CAN transceiver)

**Grounding:**
- All grounds tied together: FT232RL GND = Blue Pill GND = SN65HVD230 GND = OBD2 Pin 5
- Use **Pin 5 (signal ground)**, NOT Pin 4 (chassis ground) for cleaner reference
- Ground loop note: If car is running and you see noise, temporarily disconnect OBD2 Pin 5

**Termination:** Leave **DISABLED** for OBD2 connection (see CAN Bus section above for details).

**Data Output:** CAN frames transmitted via UART at 921600 baud (8N1) in CSV format for offline analysis.

**ST-Link Programming (USB bootloader only if installed):**
```
ST-Link         Blue Pill
---------------------------
SWDIO       →   SWDIO
SWCLK       →   SWCLK
GND         →   GND
3V3         →   3V3 (optional)
```

---

## Clock Configuration

**STM32F103C8T6 @ 72 MHz:**
- HSE: 8 MHz external crystal
- PLL: 8 MHz × 9 = 72 MHz
- AHB: 72 MHz (CPU, DMA, Flash)
- APB1: 36 MHz (CAN, I2C, TIM2-7, USART2-3)
- APB2: 72 MHz (ADC, USART1, TIM1, SPI1)

**CAN Timing (500 kbps):**
- APB1 clock: 36 MHz
- Prescaler: 4
- Bit time: 18 TQ
- Sample point: ~77.8%

---

## Notes

### Why UART Instead of USB for CAN Sniffer?
UART (PA9/PA10) with an FT232RL adapter is the most reliable way to stream high-rate CAN data on Blue Pill boards. CAN is remapped to PB8/PB9 so USB stays free, but UART avoids USB CDC quirks on clone boards and keeps the logging path simple. UART at 921600 baud provides more than enough bandwidth for CAN traffic (500 kbps).

### AEM Sensor Voltage Divider
AEM 3.5 bar sensor outputs 0.5-4.5V, which exceeds STM32F103 3.3V ADC limit.

**Voltage divider calculation:**
```
Vout = Vin × (R2 / (R1 + R2))
4.5V × (22k / (10k + 22k)) = 3.09V ✓
```

Use 1% tolerance resistors for accuracy.

### Flash/RAM Limits
- Flash: 64KB (most clones have 128KB)
- RAM: 20KB
- Current usage: ~5KB flash, <1KB RAM
- Plenty of headroom for full boost controller

---

## Schematic (Future)

TODO: Add full schematic diagram showing:
- Power supply circuit (12V → 3.3V automotive buck, TVS protection)
- MOSFET solenoid driver (gate resistor, pull-down, flyback diode)
- Voltage dividers for ADC inputs (if needed for 5V sensors)
- Pull-up/pull-down resistors
- Protection diodes
- Connector pinouts

**Note:** See DESIGN.md Section 2.9 for detailed power supply and MOSFET driver circuits.
