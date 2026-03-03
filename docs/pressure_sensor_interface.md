# Pressure Sensor Interface Board

## Overview

Custom interface board for reading four 5V ratiometric pressure sensors using the STM32F103 Blue Pill's 3.3V ADC inputs.

**Board Version:** Rev 2 (January 2026)
**Channels:** 4 (PA0, PA1, PA2, PA3)
**Sensor Type:** 0.5-4.5V ratiometric, 0-30 PSI

## Circuit Design

### Voltage Divider

Each sensor channel uses a resistive voltage divider to scale the 5V sensor output to safe ADC levels:

```
Sensor (0.5-4.5V) ──┬─── 10kΩ ───┬─── PA0-3 (ADC input)
                    │            │
                    │            ├─── 100nF ceramic (EMI filter)
                    │            │
                    │            ├─── 0.47µF electrolytic (signal filter)
                    │            │
                   GND          GND ─── 20kΩ ───┘
```

**Divider Ratio:**
- R1 (series): 10kΩ
- R2 (to ground): 20kΩ
- Ratio: 20kΩ / (10kΩ + 20kΩ) = **0.6667**

**Voltage Scaling:**
- Sensor 0.5V → ADC 0.33V
- Sensor 4.5V → ADC 3.0V ✓ (safe for 3.3V ADC)

**Source Impedance:** 10kΩ || 20kΩ = 6.67kΩ

### Filtering

Each channel has dual-stage filtering at the ADC input:

**Stage 1: EMI Filter (100nF ceramic)**
- Purpose: High-frequency noise rejection (switching transients, EMI)
- Cutoff: 1/(2π × 10kΩ × 100nF) ≈ 159 Hz
- Type: X7R or C0G ceramic for stability

**Stage 2: Signal Filter (0.47µF electrolytic)**
- Purpose: Low-frequency noise and sensor ripple
- Cutoff: 1/(2π × 10kΩ × 0.47µF) ≈ 34 Hz
- Type: Low-ESR aluminum electrolytic

**Combined Response:**
- Total capacitance: 100nF + 0.47µF ≈ 0.57µF
- Dominant cutoff: **28 Hz**
- Phase lag at 100 Hz: **-74°**

## Frequency Response

| Frequency | Attenuation | Phase Lag |
|-----------|-------------|-----------|
| 10 Hz     | -1 dB       | -20°      |
| 28 Hz     | -3 dB       | -45°      |
| 100 Hz    | -11 dB      | -74°      |
| 1 kHz     | -30 dB      | -88°      |

## Sensor Specifications

### PA0: MAP Sensor (Manifold Absolute Pressure)
- **Type:** AEM 3-bar (future installation)
- **Range:** 0-50.75 PSIA (0-3.5 bar absolute)
- **Output:** 0.5-4.5V ratiometric
- **Application:** Turbo boost measurement

### PA1: Regulator Pressure
- **Type:** 0-30 PSI ratiometric sensor
- **Range:** 0-30 PSI gauge
- **Output:** 0.5-4.5V ratiometric
- **Application:** Pneumatic regulator output monitoring

### PA2: Dome Top Pressure
- **Type:** 0-30 PSI ratiometric sensor
- **Range:** 0-30 PSI gauge
- **Output:** 0.5-4.5V ratiometric
- **Application:** Wastegate actuator top chamber

### PA3: Dome Bottom Pressure
- **Type:** 0-30 PSI ratiometric sensor
- **Range:** 0-30 PSI gauge
- **Output:** 0.5-4.5V ratiometric
- **Application:** Wastegate actuator bottom chamber

## ADC Configuration

### Hardware (STM32F103)
- **ADC Resolution:** 12-bit (0-4095 counts)
- **Reference Voltage:** 3.3V (VDDA)
- **Sampling Time:** 239.5 cycles @ 12 MHz ADC clock ≈ 20 µs
  - Required for 6.67kΩ source impedance
  - Ensures full capacitor charging through divider
- **Calibration:** Automatic via `HAL_ADCEx_Calibration_Start()` on init

### Software Filtering
- **Oversampling:** 10× averaging (validated)
- **Sample Rate:** 100 Hz (control loop) or 10 Hz (logger)
- **Noise Reduction:** ±20mV raw → ±6mV filtered

## Voltage-to-Pressure Conversion

### Software Correction for Divider

```c
float sensor_voltage = adc_voltage / 0.6667;  // Recover original voltage
```

### Linear Transfer Function

For 0.5-4.5V sensors with P_max range:

```c
float psi = (sensor_voltage - 0.5) / (4.5 - 0.5) * P_max;
```

**Pneumatic Sensors (PA1-3):** P_max = 30 PSI
**MAP Sensor (PA0):** P_max = 50.75 PSI

### Zero Offset

Typical sensor zero offset: **±0.2-0.4 PSI** at atmospheric pressure due to:
- Sensor tolerance (±1-2% FS)
- Temperature drift
- Manufacturing variation

Acceptable for 0-30 PSI working range (< 2% error).

## Application Notes

### For Pressure Logger (10 Hz)
- **Hardware filtering:** Excellent - 28 Hz cutoff well above 10 Hz sampling
- **Phase lag:** Negligible at 10 Hz (-20°)
- **Expected noise:** < ±10mV with 10× oversampling
- **Update rate:** 100ms per sample

### For Boost Controller (100 Hz)
- **Hardware filtering:** Good - 28 Hz cutoff provides noise rejection
- **Phase lag:** -74° at 100 Hz (acceptable for boost control)
  - Turbo/wastegate mechanical lag >> sensor phase lag
  - PID compensates for consistent phase shift
- **Expected noise:** < ±10mV with 10× oversampling
- **Update rate:** 10ms per sample

### Performance Validation

Tested with pressure_logger firmware (Rev 2 board):
- **Voltage stability:** ±6mV (0.54V baseline)
- **Pressure stability:** ±0.02 PSI at atmospheric
- **Noise floor:** Dominated by ADC quantization (0.8mV/LSB)
- **Startup transient:** < 100ms to stable reading

## Design Trade-offs

### Why 0.47µF (not 2.2µF)?
- **2.2µF cutoff:** 7 Hz → -86° phase lag at 100 Hz (too much for control)
- **0.47µF cutoff:** 28 Hz → -74° phase lag at 100 Hz ✓ (good compromise)
- **Trade-off:** Slightly more noise for better control loop stability

### Why 10kΩ/20kΩ (not 10kΩ/22kΩ)?
- **Standard values:** E12 series 1% resistors readily available
- **Divider ratio:** 0.6667 (clean decimal, easy mental math)
- **Max voltage:** 4.5V × 0.6667 = 3.0V (margin to 3.3V rail) ✓

### Why Dual-Stage Filtering?
- **Ceramic 100nF:** Fast response, excellent for EMI/RFI
- **Electrolytic 0.47µF:** High capacitance for signal smoothing
- **Parallel combination:** Best of both worlds

## Revision History

**Rev 2 (January 2026):**
- Changed from 10kΩ/22kΩ to 10kΩ/20kΩ divider
- Updated from 15nF to 100nF + 0.47µF filtering
- Corrected sensor range from 145 PSI to 30 PSI
- Added ADC calibration in firmware

**Rev 1 (Initial):**
- 10kΩ/22kΩ divider (ratio 0.6875)
- 15nF ceramic cap only
- Incorrect sensor range assumptions
- No ADC calibration (±18% voltage error)

## References

- STM32F103 Reference Manual (RM0008)
- ADC sampling time requirements (AN2834)
- Pressure sensor datasheets
- SpoolTool firmware: `src/sensors/Sensors.c`
- Validation firmware: `tools/sensor_logger/pressure_logger.c`
