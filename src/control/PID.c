/**
 * SpoolTool - PID Controller Implementation
 *
 * Standard PID with anti-windup and derivative filtering
 * Uses Q16.16 fixed-point math for Cortex-M3 (no FPU)
 */

#include "PID.h"
#include "hal/HAL.h"
#include <string.h>

// Helper: Clamp Q16.16 value to range
// This is simple integer comparison since Q16.16 uses signed int32_t
static inline int32_t clamp_q16(int32_t value, int32_t min, int32_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

void PID_Init(PID_Controller_t* pid,
              int32_t kp, int32_t ki, int32_t kd,
              int32_t i_max,
              int32_t output_min, int32_t output_max,
              int32_t dt) {
    // Clear structure
    memset(pid, 0, sizeof(PID_Controller_t));

    // Set configuration (all values already in Q16.16 format)
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_max = i_max;
    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->dt = dt;

    // Initialize state (0 in Q16.16 is just 0)
    pid->integral = 0;
    pid->prev_measurement = 0;
    pid->prev_output = 0;
    pid->last_update = HAL_GetMillis();
    pid->update_count = 0;
    pid->max_error_seen = 0;
}

void PID_Reset(PID_Controller_t* pid) {
    // Reset all state to 0 (0 in Q16.16 is just 0)
    pid->integral = 0;
    pid->prev_measurement = 0;
    pid->prev_output = 0;
    pid->last_update = HAL_GetMillis();
    pid->update_count = 0;
    pid->max_error_seen = 0;
}

int32_t PID_Update(PID_Controller_t* pid, int32_t setpoint, int32_t measurement) {
    uint32_t now = HAL_GetMillis();

    // ========================================================================
    // COMPUTE ACTUAL TIME DELTA (Q16.16)
    // ========================================================================
    // Use actual elapsed time instead of configured dt to handle jitter
    // If this is the first update, use configured dt as fallback
    int32_t dt_actual = pid->dt;  // Default to configured dt

    if (pid->update_count > 0) {
        // Calculate elapsed time in milliseconds
        uint32_t elapsed_ms = now - pid->last_update;

        // Convert milliseconds to seconds in Q16.16 format
        // Math: seconds = ms / 1000, Q16.16 = (value << 16)
        // Combined: (elapsed_ms << 16) / 1000
        // IMPORTANT: Use 64-bit intermediate to prevent overflow during shift
        // Without this, elapsed_ms > 65535 would overflow and bypass sanity check
        dt_actual = (int32_t)(((uint64_t)elapsed_ms << 16) / 1000);

        // Sanity check: if dt is wildly off (>10x expected), use configured dt
        // This handles edge cases like timer rollover or first call after long pause
        int32_t dt_min = pid->dt / 10;  // 10% of expected
        int32_t dt_max = pid->dt * 10;  // 1000% of expected
        if (dt_actual < dt_min || dt_actual > dt_max) {
            dt_actual = pid->dt;  // Fallback to configured dt
        }
    }

    // Calculate error (Q16.16)
    // Simple subtraction: setpoint and measurement are both Q16.16
    // Result is also Q16.16 (no shift needed for add/subtract)
    int32_t error = setpoint - measurement;

    // Track maximum error for statistics (Q16.16)
    // Absolute value: just negate if negative
    int32_t abs_error = Q16_ABS(error);
    if (abs_error > pid->max_error_seen) {
        pid->max_error_seen = abs_error;
    }

    // ========================================================================
    // PROPORTIONAL TERM (Q16.16)
    // ========================================================================
    // Math: p_term = kp * error
    // Q16.16 * Q16.16 = Q32.32 (via int64_t), then >> 16 to get Q16.16
    int32_t p_term = Q16_MUL(pid->kp, error);

    // ========================================================================
    // INTEGRAL TERM WITH ANTI-WINDUP (Q16.16)
    // ========================================================================
    // Only accumulate if not saturated OR if error is driving output back to center
    bool allow_integration = true;

    if (pid->update_count > 0) {  // Skip saturation check on first update
        // Tentative output (Q16.16)
        // Simple addition: both are Q16.16
        int32_t tentative_output = p_term + pid->integral;

        // Check if we're saturated (integer comparison)
        if (tentative_output >= pid->output_max && error > 0) {
            // Saturated high and error still positive - don't integrate up
            allow_integration = false;
        } else if (tentative_output <= pid->output_min && error < 0) {
            // Saturated low and error still negative - don't integrate down
            allow_integration = false;
        }
    }

    if (allow_integration) {
        // Math: integral += ki * error * dt_actual
        // Step 1: ki * error (Q16.16 * Q16.16 >> 16 = Q16.16)
        int32_t ki_error = Q16_MUL(pid->ki, error);

        // Step 2: (ki * error) * dt_actual (Q16.16 * Q16.16 >> 16 = Q16.16)
        // Uses actual elapsed time to handle jitter correctly
        int32_t delta_integral = Q16_MUL(ki_error, dt_actual);

        // Step 3: Accumulate (Q16.16 + Q16.16 = Q16.16)
        pid->integral += delta_integral;

        // Clamp integral to prevent extreme windup (Q16.16 integer comparison)
        pid->integral = clamp_q16(pid->integral, -pid->i_max, pid->i_max);
    }

    // ========================================================================
    // DERIVATIVE TERM (Q16.16)
    // ========================================================================
    // Derivative on measurement to avoid derivative kick from setpoint changes
    int32_t d_term = 0;

    if (pid->update_count > 0 && dt_actual > 0) {
        // Math: derivative = -(measurement - prev_measurement) / dt_actual
        // Step 1: measurement delta (Q16.16 - Q16.16 = Q16.16)
        int32_t measurement_delta = measurement - pid->prev_measurement;

        // Step 2: divide by dt_actual (Q16.16 / Q16.16 = Q16.16)
        // Q16_DIV: (measurement_delta << 16) / dt_actual
        // Uses actual elapsed time for accurate derivative
        int32_t derivative = Q16_DIV(measurement_delta, dt_actual);

        // Step 3: negate (derivative on measurement = negative)
        derivative = -derivative;

        // Step 4: multiply by kd (Q16.16 * Q16.16 >> 16 = Q16.16)
        d_term = Q16_MUL(pid->kd, derivative);
    }

    // ========================================================================
    // COMPUTE OUTPUT (Q16.16)
    // ========================================================================
    // Simple addition: all terms are Q16.16
    int32_t output_unclamped = p_term + pid->integral + d_term;

    // Clamp output to limits (Q16.16 integer comparison)
    int32_t output = clamp_q16(output_unclamped, pid->output_min, pid->output_max);

    // ========================================================================
    // BACK-CALCULATION ANTI-WINDUP
    // ========================================================================
    // If output was clamped, reduce integral by the excess amount
    // This handles cases where d_term pushed output into saturation
    // even though the earlier anti-windup check passed
    if (output != output_unclamped) {
        // Output was clamped - compute excess (Q16.16 - Q16.16 = Q16.16)
        int32_t excess = output_unclamped - output;

        // Back-calculate integral to remove excess (Q16.16 - Q16.16 = Q16.16)
        pid->integral -= excess;

        // Ensure integral stays within configured bounds
        pid->integral = clamp_q16(pid->integral, -pid->i_max, pid->i_max);
    }

    // Save state for next iteration
    pid->prev_measurement = measurement;  // For derivative-on-measurement calculation
    pid->prev_output = output;
    pid->last_update = now;
    pid->update_count++;

    return output;
}

void PID_SetGains(PID_Controller_t* pid, int32_t kp, int32_t ki, int32_t kd) {
    // Update gains (all values already in Q16.16 format)
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_SetOutputLimits(PID_Controller_t* pid, int32_t output_min, int32_t output_max) {
    // Update output limits (Q16.16)
    pid->output_min = output_min;
    pid->output_max = output_max;

    // Back-calculate integral if output was saturated
    // This prevents integral windup when limits change
    if (pid->update_count > 0) {
        if (pid->prev_output >= output_max) {
            // Was saturated high - reduce integral (Q16.16)
            // Simple subtraction: both are Q16.16
            int32_t excess = pid->prev_output - output_max;
            pid->integral -= excess;
        } else if (pid->prev_output <= output_min) {
            // Was saturated low - increase integral (Q16.16)
            // Simple subtraction: both are Q16.16
            int32_t deficit = output_min - pid->prev_output;
            pid->integral += deficit;
        }

        // Ensure integral stays within bounds (Q16.16 integer comparison)
        pid->integral = clamp_q16(pid->integral, -pid->i_max, pid->i_max);
    }
}

int32_t PID_GetIntegral(const PID_Controller_t* pid) {
    // Return integral accumulator (Q16.16)
    return pid->integral;
}

int32_t PID_GetLastOutput(const PID_Controller_t* pid) {
    // Return last output (Q16.16)
    return pid->prev_output;
}

bool PID_IsSaturated(const PID_Controller_t* pid) {
    if (pid->update_count == 0) return false;

    // Check if last output was at limits (within small epsilon)
    // Epsilon = 0.001 in Q16.16 = 0.001 * 65536 ≈ 66
    const int32_t epsilon = 66;  // ~0.001 in Q16.16

    // Compute absolute difference (Q16.16 - Q16.16 = Q16.16)
    int32_t diff_max = Q16_ABS(pid->prev_output - pid->output_max);
    int32_t diff_min = Q16_ABS(pid->prev_output - pid->output_min);

    return (diff_max < epsilon) || (diff_min < epsilon);
}
