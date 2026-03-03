/**
 * SpoolTool - System Configuration
 *
 * CRITICAL SAFETY PARAMETERS - DO NOT MODIFY WITHOUT UNDERSTANDING IMPLICATIONS
 *
 * Vehicle: 2016 Mustang GT (S550), Twin-Turbo Coyote 5.0L
 * Power: ~700 whp @ 7 PSI boost on STOCK INTERNALS
 * Risk: One overboost event = $15,000-20,000 engine damage
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "config_common.h"

// ============================================================================
// CRITICAL SAFETY LIMITS - THESE PROTECT THE ENGINE
// (Shared control limits live in config_common.h)
// ============================================================================

/**
 * Overboost Duration Filter
 * - Pressure must exceed threshold for this duration to fault
 * - Prevents false faults from sensor spikes
 * - 100ms validated by eBoost2 experience
 */
#define OVERBOOST_DURATION_MS       100

/**
 * Maximum PWM Duty Cycle (Phase A Safety Clamp)
 * - CRITICAL: Start at 30%, tune up in 5% increments ONLY
 * - Protects against PID saturation, transport delay overshoot
 * - Even if PID goes haywire, can't exceed this physical ceiling
 * - Phase A tuning: raise slowly until 7 PSI achievable, then add 5-10% margin
 *
 * DO NOT change this to 0.70f "to save time" - you will grenade the motor
 */
#define MAX_DUTY_CYCLE_INITIAL      0.30f   // Start here, tune up carefully

/**
 * Current Max Duty (Updated During Tuning)
 * - This is the actively enforced limit
 * - Update via serial command during tuning
 * - Never exceeds hardware safety maximum
 */
extern float g_max_duty_cycle;  // Initialized to MAX_DUTY_CYCLE_INITIAL

/**
 * Current Slew Rates (Updated During Tuning)
 * - Runtime-configurable for empirical tuning
 * - Update via serial commands: 'slew_inc <rate>' and 'slew_dec <rate>'
 * - MUST be tuned on bench/car based on actual pneumatic response
 */
extern float g_slew_rate_increase;  // Initialized to MAX_DUTY_SLEW_RATE_INCREASE_PER_SEC
extern float g_slew_rate_decrease;  // Initialized to MAX_DUTY_SLEW_RATE_DECREASE_PER_SEC

/**
 * Hardware Safety Maximum (Absolute Ceiling)
 * - Even after tuning, never allow duty > this
 * - Backstop against configuration errors
 */
#define MAX_DUTY_CYCLE_ABSOLUTE     0.95f

/**
 * Safety Margin Below Fault Threshold
 * - Dynamic duty limit targets this margin below OVERBOOST_THRESHOLD_PSI
 * - Accounts for sensor noise, spring hysteresis, transient overshoot
 *
 * SINGLE SOURCE OF TRUTH:
 * These constants are used by CalculateMaxSafeDuty() in BoostControl.c:
 *   Duty_max = (OVERBOOST_THRESHOLD - MARGIN - Spring + Reg) / (2 × Reg)
 *
 * Example: 9.0 - 0.5 = 8.5 PSI max safe boost
 *          @ 10 PSI regulator → (8.5 - 5.0 + 10.0) / 20.0 = 67.5% duty max
 *
 * CRITICAL: This is not optional paranoia.
 * The 4-port proportional valve operates in a "knife-edge" region:
 *   - 50% duty = neutral point (spring only, 5 PSI)
 *   - 60% duty = 7 PSI target
 *   - 70% duty = 9 PSI fault
 * Only 10% duty margin = high gain = structural requirement for duty limiting.
 * Without this, PID saturation → runaway boost.
 */
#define DUTY_LIMIT_SAFETY_MARGIN_PSI  0.5f

// ============================================================================
// CONTROL LOOP TIMING
// (Shared loop rates live in config_common.h)
// ============================================================================

/**
 * Torque Data Staleness Threshold
 * - If no new torque data for this duration, mark stale
 * - Validated at ~100 Hz UDS rate, 150ms = 15 missed frames (very conservative)
 * - On staleness: enter safe mode, dump boost
 */
#define TORQUE_STALENESS_MS         150

// ============================================================================
// TORQUE-FOLLOWING CONTROL (Phase B)
// (Shared torque constants live in config_common.h)
// ============================================================================

// ============================================================================
// SENSOR VALIDATION PARAMETERS
// ============================================================================

/**
 * Sensor Plausibility Ranges (Absolute Min/Max)
 * - Readings outside these ranges = sensor fault
 */
#define MAP_SENSOR_MIN_PSI          -2.0f   // Allow slight vacuum gauge error
#define MAP_SENSOR_MAX_PSI          20.0f   // Way above any realistic boost

#define BARO_SENSOR_MIN_PSI         10.0f   // ~18,000 ft altitude (extreme)
#define BARO_SENSOR_MAX_PSI         16.0f   // Below sea level (Death Valley)

#define DOME_PRESSURE_MIN_PSI       -1.0f   // Allow slight gauge error
#define DOME_PRESSURE_MAX_PSI       25.0f   // Above regulator output

#define REGULATOR_MIN_PSI           6.0f    // Regulator set ~10 PSI, allow sag
#define REGULATOR_MAX_PSI           15.0f   // Should never exceed this

/**
 * Stuck Sensor Detection
 * - If sensor reading unchanged for this duration, mark stuck
 */
#define SENSOR_STUCK_TIMEOUT_MS     5000

/**
 * Stuck Sensor Tolerance
 * - Readings must change by > this to be "moving"
 * - Accounts for sensor noise/quantization
 */
#define SENSOR_STUCK_TOLERANCE_PSI  0.1f

/**
 * Cross-Sensor Validation
 * - If MAP > threshold but ΔPdome negative, sensors disagree (FAULT)
 * - This catches MAP sensor reading high while domes read correctly
 */
#define CROSS_CHECK_BOOST_THRESHOLD_PSI     3.0f
#define CROSS_CHECK_DELTA_P_THRESHOLD_PSI   -2.0f

// ============================================================================
// WATCHDOG CONFIGURATION
// ============================================================================

/**
 * Independent Watchdog Timeout
 * - STM32 IWDG resets MCU if not pet within this time
 * - Tighter than design doc's 100ms based on safety review
 */
#define WATCHDOG_TIMEOUT_MS         50

/**
 * Watchdog Pet Interval
 * - How often we pet the watchdog (must be < timeout)
 * - Pet every main loop iteration (10ms @ 100 Hz)
 */
#define WATCHDOG_PET_INTERVAL_MS    INNER_LOOP_PERIOD_MS

// ============================================================================
// FAULT HANDLING
// ============================================================================

/**
 * Fault Recovery Cooldown
 * - After fault clears, wait this long before allowing restart
 * - Prevents rapid fault cycling
 */
#define FAULT_RECOVERY_COOLDOWN_MS  5000

/**
 * Maximum Fault Count Before Lockout
 * - If same fault occurs this many times in lockout window, lock out
 */
#define MAX_FAULT_COUNT             3
#define FAULT_LOCKOUT_WINDOW_MS     60000   // 1 minute

// ============================================================================
// HARDWARE PIN ASSIGNMENTS
// ============================================================================

/**
 * PWM Output for Boost Solenoid
 * - PA6 = TIM3_CH1 on Blue Pill
 * - Drives MAC solenoid via MOSFET driver
 */
#define BOOST_SOLENOID_PWM_PIN      6   // PA6 (TIM3_CH1)

/**
 * PWM Frequency for Boost Solenoid
 * - MAC 4-port solenoids operate best at 25-30 Hz
 * - Lower frequency reduces heat, valve wear, and noise
 * - Higher frequencies (100+ Hz) can cause valve chatter and overheating
 */
#define BOOST_SOLENOID_PWM_FREQ_HZ  30

// ============================================================================
// ADC CONFIGURATION
// ============================================================================

/**
 * ADC Sample Averaging
 * - Number of samples to average for noise reduction
 * - Balance between noise rejection and update rate
 * - Validated: 10x averaging reduces ±20mV noise to ±6mV
 */
#define ADC_AVERAGE_SAMPLES         10

/**
 * ADC Reference Voltage
 * - STM32F103 ADC reference (Vref+)
 */
#define ADC_VREF                    3.3f

/**
 * ADC Resolution
 * - 12-bit ADC (0-4095)
 */
#define ADC_MAX_VALUE               4095

// ============================================================================
// PID TUNING (Phase A Placeholder Values)
// ============================================================================

/**
 * Inner Loop PID (Boost → Boost Command)
 * - PID operates in PRESSURE DOMAIN (PSI → PSI)
 * - Output is converted to duty cycle via physics model
 * - These are PLACEHOLDER values for Phase A
 * - Will be tuned empirically during on-car testing
 * - Start conservative, tune for minimal overshoot
 */
typedef struct {
    float kp;           // Proportional gain (dimensionless)
    float ki;           // Integral gain (1/s)
    float kd;           // Derivative gain (s)
    float i_max;        // Integral windup limit (PSI for inner, lb-ft for outer)
    float output_min;   // Minimum output (PSI or lb-ft)
    float output_max;   // Maximum output (PSI or lb-ft)
} PIDConfig_t;

// Inner loop: Boost error (PSI) → Desired boost (PSI)
// Output converted to duty via: Duty = (Boost - Spring + Reg) / (2 × Reg)
// NOTE: PID implementation uses Q16.16 fixed-point, but these constants are
//       kept as float for readability. They're converted at the call site.
//       Shared PID constants live in config_common.h.

/**
 * Duty Cycle Slew Rate Limiting (ASYMMETRIC for safety)
 * - Prevents PID from commanding changes faster than pneumatics can respond
 * - Limits overshoot from transport delay
 * - Units: % duty per second (0.0-1.0 scale)
 *
 * CRITICAL: Asymmetric rates prioritize safety
 * - INCREASING duty (closing wastegates, building boost): SLOW
 * - DECREASING duty (opening wastegates, dumping boost): FAST
 *
 * "Open gates NOW" is safer than "close gates now"
 *
 * KNIFE-EDGE PHYSICS:
 * Rapid changes near 50% duty (neutral point) cause control reversal.
 * Fast duty changes in high-gain region (60-70%) + pneumatic lag = guaranteed overshoot.
 * This is a STRUCTURAL REQUIREMENT, not optional tuning.
 * Without slew limiting, this architecture is inherently unstable.
 *
 * These are STARTING VALUES - tune empirically on bench/car.
 * Actual delay includes: solenoid flow, hose length, restrictors,
 * dome volume, diaphragm dynamics, wastegate spring characteristics.
 *
 * Examples:
 *   INCREASE 2.0 = 200%/sec → 0% to 100% in 500ms (slow boost build)
 *   DECREASE 5.0 = 500%/sec → 100% to 0% in 200ms (fast boost dump)
 */
#define MAX_DUTY_SLEW_RATE_INCREASE_PER_SEC  2.0f   // Building boost (slower)
#define MAX_DUTY_SLEW_RATE_DECREASE_PER_SEC  5.0f   // Dumping boost (faster)

/**
 * Minimum Duty Cycle for Active Control
 * - Below this, wastegate is forced open by bottom dome pressure
 * - Cannot make boost below ~30% duty with 4-port proportional solenoid
 */
#define MIN_DUTY_CYCLE_ACTIVE       0.30f

// Outer loop: Torque error (lb-ft) → Boost target (PSI)
// NOTE: PID implementation uses Q16.16 fixed-point, but these constants are
//       kept as float for readability. They're converted at the call site.
//       Shared PID constants live in config_common.h.

// ============================================================================
// SERIAL DEBUG CONFIGURATION
// ============================================================================

/**
 * Serial Baud Rate
 */
#define SERIAL_BAUD_RATE            115200

/**
 * Telemetry Update Rate
 * - How often to print status to serial (don't spam)
 */
#define TELEMETRY_RATE_HZ           10
#define TELEMETRY_PERIOD_MS         (1000 / TELEMETRY_RATE_HZ)

#endif // CONFIG_H
