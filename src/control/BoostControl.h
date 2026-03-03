/**
 * SpoolTool - Boost Control System
 *
 * Cascade PID control:
 * - Outer loop: Torque error → Boost target (10-30 Hz)
 * - Inner loop: Boost error → Boost command → PWM duty (100 Hz)
 *
 * ARCHITECTURE:
 * - PID operates in PRESSURE DOMAIN (PSI → PSI)
 * - Physics model converts to duty: Duty = f(Boost, Regulator, Spring)
 * - Regulator-invariant: Same gains work regardless of regulator pressure
 *
 * Phase A: Fixed-gain PID with physics-based duty conversion
 * Phase B: Add feed-forward learning (in pressure domain)
 * Phase C: Add gain scheduling (if needed)
 */

#ifndef BOOST_CONTROL_H
#define BOOST_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "PID.h"
#include "safety/Safety.h"

/**
 * Control Mode
 */
typedef enum {
    CONTROL_MODE_OFF,               // No control (duty = 0%)
    CONTROL_MODE_MANUAL,            // Manual duty cycle (for testing)
    CONTROL_MODE_BOOST_ONLY,        // Inner loop only (fixed boost target, no torque following)
    CONTROL_MODE_CASCADE,           // Full cascade (torque following enabled)
    CONTROL_MODE_OVERBOOST_RECOVERY // Emergency recovery (dump boost, wait for safe pressure)
} ControlMode_t;

/**
 * Torque Data (from OBD2)
 */
typedef struct {
    float requested_lb_ft;      // Desired brake torque (ECU target)
    float actual_lb_ft;         // Engine brake torque (model-based actual)
    uint16_t rpm;               // Engine RPM (for feed-forward gain)
    uint32_t timestamp;         // When data was received (ms)
    bool valid;                 // True if data is fresh and valid
} TorqueData_t;

/**
 * Control State
 */
typedef struct {
    // Mode
    ControlMode_t mode;
    ControlMode_t mode_before_recovery;  // Mode to return to after overboost recovery

    // PID controllers
    PID_Controller_t inner_pid;     // Boost error → Boost command (PSI)
    PID_Controller_t outer_pid;     // Torque error → Boost target (PSI)

    // Control outputs
    float boost_target_psi;         // Target boost from outer loop
    float duty_cycle;               // Final duty cycle output

    // Diagnostic signals (for bring-up debugging)
    float duty_commanded;           // Duty from PID+physics (before slew/clamp)
    float duty_after_slew;          // Duty after slew rate limiting
    float duty_after_limits;        // Final duty after all limits (same as duty_cycle)
    float dynamic_duty_limit;       // Current dynamic limit based on regulator pressure

    // Overboost recovery tracking
    uint32_t overboost_event_count; // Total number of overboost events
    uint32_t last_overboost_time;   // Timestamp of last overboost event (ms)
    float peak_boost_during_event;  // Peak boost during last overboost event

    // Telemetry
    uint32_t inner_loop_count;      // Number of inner loop iterations
    uint32_t outer_loop_count;      // Number of outer loop iterations
} ControlState_t;

/**
 * Initialize boost control system
 * - Initializes PID controllers with config.h parameters
 * - Starts in CONTROL_MODE_OFF
 */
void BoostControl_Init(void);

/**
 * Update inner loop (call at 100 Hz)
 * - Reads sensors
 * - Runs boost → boost command PID (in PSI domain)
 * - Converts boost command to duty via physics model
 * - Applies slew rate limiting and safety clamps
 * - Outputs PWM
 * - Validates safety
 *
 * @return true if successful, false if faulted
 */
bool BoostControl_UpdateInner(void);

/**
 * Update outer loop (call at 10-30 Hz)
 * - Processes torque data
 * - Runs torque → boost target PID
 * - Updates boost setpoint for inner loop
 *
 * @param torque Current torque data from OBD2
 */
void BoostControl_UpdateOuter(const TorqueData_t* torque);

/**
 * Set control mode
 */
void BoostControl_SetMode(ControlMode_t mode);

/**
 * Get current control mode
 */
ControlMode_t BoostControl_GetMode(void);

/**
 * Set manual duty cycle (CONTROL_MODE_MANUAL only)
 * - Duty clamped by safety system
 *
 * @param duty Duty cycle 0.0-1.0
 */
void BoostControl_SetManualDuty(float duty);

/**
 * Set fixed boost target (CONTROL_MODE_BOOST_ONLY)
 * - Disables torque following
 * - Useful for tuning inner loop
 *
 * @param target_psi Target boost in PSI
 */
void BoostControl_SetBoostTarget(float target_psi);

/**
 * Get current boost target
 */
float BoostControl_GetBoostTarget(void);

/**
 * Get current duty cycle output
 */
float BoostControl_GetDuty(void);

/**
 * Get current sensor readings
 */
const SensorReadings_t* BoostControl_GetSensorReadings(void);

/**
 * Reset PID controllers
 * - Clears integral accumulators
 * - Call after mode change or fault recovery
 */
void BoostControl_ResetPID(void);

/**
 * Update PID gains at runtime
 * - For tuning during testing
 */
void BoostControl_SetInnerGains(float kp, float ki, float kd);
void BoostControl_SetOuterGains(float kp, float ki, float kd);

/**
 * Get overboost event statistics
 * - Returns total count of overboost events
 */
uint32_t BoostControl_GetOverboostCount(void);

/**
 * Get feed-forward gain for current RPM
 * - For diagnostics/tuning
 * - Returns lb-ft per PSI gain at specified RPM
 */
float BoostControl_GetFFGain(uint16_t rpm);

/**
 * Print telemetry to serial
 */
void BoostControl_PrintTelemetry(void);

/**
 * Print CSV telemetry (for data logging/plotting)
 * Format: boost_actual,duty_commanded,duty_after_slew,duty_after_limits,dynamic_limit
 */
void BoostControl_PrintCSV(void);

#endif // BOOST_CONTROL_H
