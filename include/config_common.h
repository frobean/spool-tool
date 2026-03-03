/**
 * SpoolTool - Shared Control Configuration
 *
 * Core control constants shared by embedded firmware and simulator.
 * Keep this header free of hardware-specific dependencies.
 */

#ifndef CONFIG_COMMON_H
#define CONFIG_COMMON_H

// ============================================================================
// CRITICAL SAFETY LIMITS (Shared)
// ============================================================================

/**
 * Maximum Boost Pressure (Operational Limit)
 * - Normal operating ceiling for the controller
 */
#define MAX_BOOST_PSI               7.0f

/**
 * Overboost Fault Threshold (Emergency Recovery Trigger)
 */
#define OVERBOOST_THRESHOLD_PSI     9.0f

/**
 * Overboost Recovery Hysteresis
 */
#define OVERBOOST_RECOVERY_PSI      (MAX_BOOST_PSI * 0.5f)

/**
 * Wastegate Spring Force (PSI equivalent)
 * - For CompGate 40 with 5 PSI spring
 */
#define WASTEGATE_SPRING_PSI        5.0f

// ============================================================================
// CONTROL LOOP TIMING (Shared)
// ============================================================================

/**
 * Inner Loop (Boost → Duty) Update Rate
 */
#define INNER_LOOP_RATE_HZ          100
#define INNER_LOOP_PERIOD_MS        (1000 / INNER_LOOP_RATE_HZ)

/**
 * Outer Loop (Torque → Boost Target) Update Rate
 */
#define OUTER_LOOP_RATE_HZ          20
#define OUTER_LOOP_PERIOD_MS        (1000 / OUTER_LOOP_RATE_HZ)

// ============================================================================
// TORQUE-FOLLOWING CONTROL (Shared)
// ============================================================================

/**
 * Torque Deadband (lb-ft)
 */
#define TORQUE_DEADBAND_LB_FT       10.0f

/**
 * Torque Cap Table (Derived from dyno @ 7 PSI)
 * - Values are WHEEL torque (lb-ft) by RPM bin
 * - If ECU torque is crank, convert using drivetrain loss
 * - Apply a safety margin to avoid chasing the limit
 */
#define TORQUE_CAP_RPM_MIN          2500
#define TORQUE_CAP_RPM_MAX          7000
#define TORQUE_CAP_RPM_STEP         500
#define TORQUE_CAP_SIZE             ((TORQUE_CAP_RPM_MAX - TORQUE_CAP_RPM_MIN) / TORQUE_CAP_RPM_STEP + 1)
#define TORQUE_CAP_DRIVETRAIN_LOSS  0.15f   // 15% loss (manual w/ upgraded trans)
#define TORQUE_CAP_MARGIN_LB_FT     30.0f   // Safety margin below dyno cap
#define TORQUE_CAP_USE_CRANK        1       // 1: torque signals are crank, 0: wheel

/**
 * NA Torque Curve - CRANK torque by RPM (from stock Gen2 Coyote dyno)
 * Used for feedforward: if desired_torque > NA_curve[rpm], boost is needed
 */
#define NA_TORQUE_RPM_MIN           2000
#define NA_TORQUE_RPM_MAX           7000
#define NA_TORQUE_RPM_STEP          500
#define NA_TORQUE_TABLE_SIZE        ((NA_TORQUE_RPM_MAX - NA_TORQUE_RPM_MIN) / NA_TORQUE_RPM_STEP + 1)  // 11 bins

// NA crank torque values (lb-ft) derived from stock wheel dyno ÷ 0.85
// RPM:  2000  2500  3000  3500  4000  4500  5000  5500  6000  6500  7000
#define NA_TORQUE_TABLE_VALUES \
    294,  329,  376,  412,  435,  435,  429,  424,  412,  435,  400

/**
 * Boost Effectiveness - how much crank torque per PSI of boost
 * Derived from dyno: (661 - 424) / 7 PSI ≈ 34 lb-ft/PSI
 * This may vary slightly with RPM; use conservative estimate
 */
#define TORQUE_PER_PSI_BOOST        34.0f

/**
 * Feedforward Control Thresholds
 */
#define FF_TORQUE_THRESHOLD_LB_FT   30.0f   // Minimum deficit to request boost
#define FF_SLOW_TRIM_TAU_SEC        3.0f    // Time constant for slow learning trim
#define FF_TABLE_INITIAL_GAIN       34.0f   // lb-ft per PSI (same as TORQUE_PER_PSI_BOOST)

// ============================================================================
// PID GAINS (Shared)
// ============================================================================

// Inner loop (boost → duty)
#define INNER_PID_KP                0.8f    // Increased for faster response
#define INNER_PID_KI                1.5f    // Increased to correct steady-state error faster
#define INNER_PID_KD                0.15f   // Derivative for damping - anticipates boost changes
#define INNER_PID_I_MAX             20.0f   // Must be large enough to dump boost when target drops

// Outer loop (torque → boost target)
#define OUTER_PID_KP                0.01f
#define OUTER_PID_KI                0.001f
#define OUTER_PID_KD                0.00f
#define OUTER_PID_I_MAX             2.0f

// Boost target slew (outer loop)
// Limits how fast boost_target can change (PSI per second)
#define BOOST_TARGET_SLEW_PSI_PER_SEC  8.0f

// Minimum dome delta to prevent wastegate flutter during boost control
#define MIN_DOME_DELTA_PSI             1.5f


#endif  // CONFIG_COMMON_H
