/**
 * SpoolTool - PID Controller
 *
 * Generic PID controller with anti-windup and output clamping
 * Used for both inner loop (boost → duty) and outer loop (torque → boost target)
 *
 * FIXED-POINT IMPLEMENTATION (Q16.16 format):
 * - All values stored as int32_t representing fixed-point numbers
 * - Upper 16 bits = integer part, lower 16 bits = fractional part
 * - Range: -32768.0 to +32767.99998
 * - Resolution: 1/65536 ≈ 0.000015
 * - 10-40x faster than software float on Cortex-M3 (no FPU)
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>

// Q16.16 Fixed-Point Helper Macros
// These convert between float constants and Q16.16 integers at compile time

// Convert float constant to Q16.16 at compile time
// Example: FLOAT_TO_Q16(3.5) = 229376 (represents 3.5 in Q16.16)
#define FLOAT_TO_Q16(f)  ((int32_t)((f) * 65536.0f))

// Convert Q16.16 back to float (for debugging/telemetry only)
#define Q16_TO_FLOAT(q)  ((float)(q) / 65536.0f)

// Multiply two Q16.16 numbers
// Math: (a * b) >> 16
// We promote to 64-bit to avoid overflow, then shift right 16 to keep Q16.16 format
#define Q16_MUL(a, b)    ((int32_t)(((int64_t)(a) * (int64_t)(b)) >> 16))

// Divide two Q16.16 numbers
// Math: (a << 16) / b
// We shift left 16 first (to 48-bit) then divide to keep Q16.16 format
#define Q16_DIV(a, b)    ((int32_t)((((int64_t)(a)) << 16) / (b)))

// Absolute value for Q16.16
#define Q16_ABS(x)       ((x) < 0 ? -(x) : (x))

/**
 * PID Controller State (Q16.16 Fixed-Point)
 */
typedef struct {
    // Configuration (all Q16.16 format)
    int32_t kp;             // Proportional gain
    int32_t ki;             // Integral gain
    int32_t kd;             // Derivative gain
    int32_t i_max;          // Integral windup limit (±i_max)
    int32_t output_min;     // Minimum output value
    int32_t output_max;     // Maximum output value
    int32_t dt;             // Sample time (seconds)

    // Internal state (all Q16.16 format)
    int32_t integral;           // Accumulated integral error
    int32_t prev_measurement;   // Previous measurement (for derivative-on-measurement)
    int32_t prev_output;        // Previous output (for debug/analysis)
    uint32_t last_update;       // Timestamp of last update (ms)

    // Statistics
    uint32_t update_count;  // Number of times PID_Update() called
    int32_t max_error_seen; // Maximum error magnitude observed (Q16.16)
} PID_Controller_t;

/**
 * Initialize PID controller
 *
 * @param pid Pointer to PID controller structure
 * @param kp Proportional gain (Q16.16)
 * @param ki Integral gain (Q16.16)
 * @param kd Derivative gain (Q16.16)
 * @param i_max Integral windup limit (Q16.16)
 * @param output_min Minimum output value (Q16.16)
 * @param output_max Maximum output value (Q16.16)
 * @param dt Sample time in seconds (Q16.16)
 */
void PID_Init(PID_Controller_t* pid,
              int32_t kp, int32_t ki, int32_t kd,
              int32_t i_max,
              int32_t output_min, int32_t output_max,
              int32_t dt);

/**
 * Reset PID controller state
 * - Clears integral accumulator
 * - Resets previous measurement
 * - Maintains configuration
 *
 * Call this when transitioning states or after fault recovery
 *
 * @param pid Pointer to PID controller
 */
void PID_Reset(PID_Controller_t* pid);

/**
 * Update PID controller (call at regular intervals)
 *
 * @param pid Pointer to PID controller
 * @param setpoint Desired value (Q16.16)
 * @param measurement Current measured value (Q16.16)
 * @return Control output (Q16.16, clamped to output_min/output_max)
 */
int32_t PID_Update(PID_Controller_t* pid, int32_t setpoint, int32_t measurement);

/**
 * Update PID controller gains at runtime
 * - Useful for gain scheduling or adaptive control
 * - Does NOT reset integral state
 *
 * @param pid Pointer to PID controller
 * @param kp New proportional gain (Q16.16)
 * @param ki New integral gain (Q16.16)
 * @param kd New derivative gain (Q16.16)
 */
void PID_SetGains(PID_Controller_t* pid, int32_t kp, int32_t ki, int32_t kd);

/**
 * Update output limits at runtime
 * - Useful for dynamic clamping (e.g., max duty cycle tuning)
 * - Integral state is back-calculated if output was saturated
 *
 * @param pid Pointer to PID controller
 * @param output_min New minimum output (Q16.16)
 * @param output_max New maximum output (Q16.16)
 */
void PID_SetOutputLimits(PID_Controller_t* pid, int32_t output_min, int32_t output_max);

/**
 * Get current integral term value
 * - Useful for debugging/telemetry
 *
 * @param pid Pointer to PID controller
 * @return Current integral accumulator value (Q16.16)
 */
int32_t PID_GetIntegral(const PID_Controller_t* pid);

/**
 * Get last output value
 *
 * @param pid Pointer to PID controller
 * @return Last computed output (Q16.16)
 */
int32_t PID_GetLastOutput(const PID_Controller_t* pid);

/**
 * Check if PID is saturated (output at limit)
 *
 * @param pid Pointer to PID controller
 * @return true if output was clamped
 */
bool PID_IsSaturated(const PID_Controller_t* pid);

#endif // PID_H
