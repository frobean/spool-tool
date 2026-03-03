/**
 * SpoolTool - Safety System
 *
 * Critical safety monitoring and fault detection
 *
 * DESIGN PHILOSOPHY:
 * - Defense in depth: Multiple independent safety layers
 * - Fail-safe defaults: All faults → duty = 0% → wastegates open
 * - Fast detection: Catch faults before engine damage
 * - Clear recovery: Explicit fault clearing, no automatic recovery from critical faults
 */

#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ============================================================================
// FAULT TYPES
// ============================================================================

typedef enum {
    FAULT_NONE = 0,

    // CRITICAL FAULTS - Require manual reset, cannot auto-recover
    FAULT_OVERBOOST,                // Exceeded OVERBOOST_THRESHOLD_PSI
    FAULT_MAP_SENSOR_RANGE,         // MAP sensor out of plausible range
    FAULT_MAP_SENSOR_STUCK,         // MAP sensor not changing
    FAULT_CROSS_SENSOR_MISMATCH,    // MAP vs Dome pressure disagreement
    FAULT_BARO_SENSOR_RANGE,        // Barometric sensor out of plausible range

    // WARNING FAULTS - Auto-recover when condition clears
    FAULT_REGULATOR_LOW,            // Pneumatic supply too low
    FAULT_REGULATOR_HIGH,           // Pneumatic supply too high
    FAULT_DOME_TOP_RANGE,           // Dome top sensor out of range
    FAULT_DOME_BOT_RANGE,           // Dome bottom sensor out of range
    FAULT_DOME_TOP_STUCK,           // Dome top sensor stuck
    FAULT_DOME_BOT_STUCK,           // Dome bottom sensor stuck
    FAULT_TORQUE_DATA_STALE,        // No fresh torque data from OBD2

    // SYSTEM FAULTS
    FAULT_WATCHDOG_RESET,           // MCU was reset by watchdog

    FAULT_COUNT                     // Total number of fault types
} FaultType_t;

/**
 * Fault Severity Levels
 */
typedef enum {
    SEVERITY_NONE,
    SEVERITY_WARNING,       // Degraded operation, auto-recoverable
    SEVERITY_CRITICAL,      // Requires manual reset
    SEVERITY_LOCKOUT        // Multiple critical faults, requires power cycle
} FaultSeverity_t;

/**
 * Fault Information Structure
 */
typedef struct {
    FaultType_t type;
    FaultSeverity_t severity;
    bool active;            // Currently faulted
    uint32_t timestamp;     // When fault first occurred (ms)
    uint32_t count;         // Number of times this fault occurred
    const char* message;    // Human-readable fault description
} FaultInfo_t;

/**
 * System State
 */
typedef enum {
    STATE_OFF,              // System disabled, no control
    STATE_INIT,             // Initializing, sensors stabilizing
    STATE_STANDBY,          // Ready but not actively controlling (engine idle)
    STATE_ACTIVE,           // Actively controlling boost
    STATE_FAULT,            // Fault detected, safe mode (duty = 0%)
    STATE_LOCKOUT           // Too many faults, requires power cycle
} SystemState_t;

/**
 * Sensor Readings Structure
 */
typedef struct {
    float map_psi;          // Manifold absolute pressure (0-50.75 PSI absolute)
    float ambient_psi;      // Barometric pressure (absolute, ~14.7 at sea level)
    float boost_gauge_psi;  // Gauge boost (map_psi - ambient_psi)
    float regulator_psi;    // Pneumatic supply to solenoid
    float dome_top_psi;     // Wastegate dome top pressure
    float dome_bot_psi;     // Wastegate dome bottom pressure
    uint32_t timestamp;     // When readings were taken (ms)
} SensorReadings_t;

/**
 * Sensor Validation State
 */
typedef struct {
    // Range validation
    bool map_in_range;
    bool regulator_in_range;
    bool dome_top_in_range;
    bool dome_bot_in_range;

    // Stuck sensor detection
    float map_last_value;
    float regulator_last_value;
    float dome_top_last_value;
    float dome_bot_last_value;
    uint32_t map_stuck_timer;
    uint32_t regulator_stuck_timer;
    uint32_t dome_top_stuck_timer;
    uint32_t dome_bot_stuck_timer;

    // Cross-validation
    bool cross_check_ok;
} SensorValidation_t;

// ============================================================================
// SAFETY SYSTEM API
// ============================================================================

/**
 * Initialize safety system
 * - Clears all faults
 * - Initializes watchdog
 * - Sets up fault tracking
 */
void Safety_Init(void);

/**
 * Update safety monitoring (call every control loop)
 * - Validates sensor readings
 * - Checks for fault conditions
 * - Updates system state
 * - Pets watchdog if all OK
 *
 * @param sensors: Current sensor readings
 * @param torque_stale: True if torque data is stale
 * @return True if safe to control, False if faulted
 */
bool Safety_Update(const SensorReadings_t* sensors, bool torque_stale);

/**
 * Get current system state
 */
SystemState_t Safety_GetState(void);

/**
 * Check if specific fault is active
 */
bool Safety_IsFaultActive(FaultType_t fault);

/**
 * Get fault information
 */
const FaultInfo_t* Safety_GetFaultInfo(FaultType_t fault);

/**
 * Clear specific fault (if manual reset allowed)
 * @return True if cleared, False if fault is locked or still active
 */
bool Safety_ClearFault(FaultType_t fault);

/**
 * Clear all clearable faults
 * - Clears warnings and recoverable faults
 * - Does NOT clear lockout state (requires power cycle)
 */
void Safety_ClearAllFaults(void);

/**
 * Force system to fault state (emergency shutdown)
 * - Used by external modules to trigger immediate shutdown
 */
void Safety_ForceFault(FaultType_t fault, const char* reason);

/**
 * Get safe duty cycle output
 * - Returns 0.0 if system is faulted
 * - Clamps to g_max_duty_cycle if OK
 */
float Safety_ClampDuty(float requested_duty);

/**
 * Pet the watchdog
 * - Called by Safety_Update() if system healthy
 * - Can also be called manually in long-running operations
 */
void Safety_PetWatchdog(void);

/**
 * Check if watchdog reset occurred
 * - Returns true if last reset was watchdog timeout
 * - Clears flag after reading
 */
bool Safety_WasWatchdogReset(void);

// ============================================================================
// FAULT SEVERITY LOOKUP
// ============================================================================

/**
 * Get severity for a fault type
 */
FaultSeverity_t Safety_GetFaultSeverity(FaultType_t fault);

/**
 * Get human-readable fault message
 */
const char* Safety_GetFaultMessage(FaultType_t fault);

// ============================================================================
// STATISTICS / TELEMETRY
// ============================================================================

/**
 * Get total fault count across all types
 */
uint32_t Safety_GetTotalFaultCount(void);

/**
 * Get time in current state (ms)
 */
uint32_t Safety_GetTimeInState(void);

/**
 * Print fault summary to serial
 */
void Safety_PrintFaultSummary(void);

#endif // SAFETY_H
