/**
 * SpoolTool - Boost Control System Implementation
 *
 * Cascade PID control for turbo boost:
 * - Outer loop: Torque error → Boost target (10-30 Hz)
 * - Inner loop: Boost error → Boost command → PWM duty (100 Hz)
 *
 * Phase A: Fixed-gain PID with physics-based duty conversion
 *
 * CRITICAL ARCHITECTURE:
 * - PID operates in PRESSURE DOMAIN (PSI → PSI)
 * - Physics model converts pressure to duty: Duty = f(Boost, Regulator, Spring)
 * - This decouples control from regulator pressure variation
 * - Same PID gains work regardless of regulator sag/variation
 *
 * CRITICAL PHYSICS GOTCHA - KNIFE-EDGE CONTROL:
 *
 * The 4-port proportional valve creates a "knife-edge" at 50% duty:
 *   - Below 50%: Bottom > Top → Net ΔPdome is NEGATIVE → helping gate OPEN
 *   - At 50%:    Top = Bottom = 5 PSI → ΔPdome = 0 → Spring only (5 PSI)
 *   - Above 50%: Top > Bottom → Net ΔPdome is POSITIVE → helping gate CLOSE
 *
 * Operating point: 60-70% duty for 7-9 PSI boost
 *   → Only 10% duty margin = high gain region = sensitive to errors
 *
 * THIS MAKES SAFETY MECHANISMS STRUCTURAL REQUIREMENTS, NOT OPTIONAL:
 *
 * 1. Dynamic Duty Limiting (CalculateMaxSafeDuty):
 *    - Prevents PID saturation far above knife-edge
 *    - Only way to guarantee safe ΔPdome even if PID saturates
 *    - Without this: runaway boost is inevitable
 *
 * 2. Slew Rate Limiting (ApplySlewLimit):
 *    - Prevents rapid crossing through knife-edge region
 *    - Asymmetric: fast boost dump (safe), slow boost build (prevents overshoot)
 *    - Without this: guaranteed overshoot in high-gain region
 *
 * 3. PID Anti-Windup (in PID.c):
 *    - High gain region → integrator winds up quickly
 *    - Without this: saturated integrator + knife-edge = disaster
 *
 * These aren't paranoid over-engineering. They're the minimum required to make
 * proportional valve control work safely in this inherently sensitive architecture.
 */

#include "BoostControl.h"
#include "hal/HAL.h"
#include "config.h"
#include "sensors/Sensors.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

// ============================================================================
// Private State
// ============================================================================

static ControlState_t g_control_state;
static SensorReadings_t g_sensor_readings;
static float g_manual_duty = 0.0f;
static float g_prev_duty = 0.0f;  // For slew rate limiting

/**
 * Feed-Forward Gain Table (Phase B)
 * - Maps RPM to boost effectiveness (lb-ft per PSI)
 * - Indexed by RPM bins: 1000, 1500, 2000, ..., 7000 (500 RPM steps)
 * - Initialized to 30.0 lb-ft/psi (Phase B baseline)
 * - Will be tuned empirically during Phase C learning
 */
static float g_ff_gain_table[FF_TABLE_SIZE];

/**
 * Torque Cap Table (Wheel Torque @ 7 PSI)
 * RPM bins: 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000
 */
static const float g_torque_cap_table_wheel[TORQUE_CAP_SIZE] = {
    360.0f,  // 2500
    400.0f,  // 3000
    460.0f,  // 3500
    510.0f,  // 4000
    540.0f,  // 4500
    555.0f,  // 5000
    562.0f,  // 5500 (peak ~562 @ 5456)
    545.0f,  // 6000
    520.0f,  // 6500
    500.0f   // 7000
};

/**
 * NA Torque Table (Crank Torque without boost)
 * Used for feedforward: if desired_torque > NA_curve[rpm], boost is needed
 * RPM bins: 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000
 * Values from config_common.h: NA_TORQUE_TABLE_VALUES
 */
static const float g_na_torque_table[NA_TORQUE_TABLE_SIZE] = {
    294.0f,  // 2000
    329.0f,  // 2500
    376.0f,  // 3000
    412.0f,  // 3500
    435.0f,  // 4000
    435.0f,  // 4500
    429.0f,  // 5000
    424.0f,  // 5500
    412.0f,  // 6000
    435.0f,  // 6500
    400.0f   // 7000
};

// ============================================================================
// Helper Functions
// ============================================================================

/**
 * Lookup feed-forward gain for given RPM (with linear interpolation)
 * - Clamps RPM to table bounds
 * - Returns lb-ft per PSI gain
 *
 * @param rpm Engine RPM
 * @return Feed-forward gain (lb-ft / PSI)
 */
static float LookupFFGain(uint16_t rpm) {
    // Clamp RPM to table bounds
    if (rpm < FF_TABLE_RPM_MIN) {
        return g_ff_gain_table[0];
    }
    if (rpm >= FF_TABLE_RPM_MAX) {
        return g_ff_gain_table[FF_TABLE_SIZE - 1];
    }

    // Calculate bin index and fractional part for interpolation
    float rpm_offset = (float)(rpm - FF_TABLE_RPM_MIN);
    float bin_float = rpm_offset / (float)FF_TABLE_RPM_STEP;
    int bin_idx = (int)bin_float;
    float frac = bin_float - (float)bin_idx;

    // Bounds check (shouldn't happen given clamps above, but defense in depth)
    if (bin_idx >= FF_TABLE_SIZE - 1) {
        return g_ff_gain_table[FF_TABLE_SIZE - 1];
    }

    // Linear interpolation
    float gain_low = g_ff_gain_table[bin_idx];
    float gain_high = g_ff_gain_table[bin_idx + 1];
    return gain_low + frac * (gain_high - gain_low);
}

/**
 * Lookup torque cap for given RPM (with linear interpolation)
 * - Returns crank or wheel torque cap depending on TORQUE_CAP_USE_CRANK
 * - Applies safety margin
 */
static float LookupTorqueCap(uint16_t rpm) {
    // Clamp RPM to table bounds
    if (rpm < TORQUE_CAP_RPM_MIN) {
        rpm = TORQUE_CAP_RPM_MIN;
    } else if (rpm > TORQUE_CAP_RPM_MAX) {
        rpm = TORQUE_CAP_RPM_MAX;
    }

    // Calculate bin index and fractional part for interpolation
    float rpm_offset = (float)(rpm - TORQUE_CAP_RPM_MIN);
    float bin_float = rpm_offset / (float)TORQUE_CAP_RPM_STEP;
    int bin_idx = (int)bin_float;
    float frac = bin_float - (float)bin_idx;

    if (bin_idx >= TORQUE_CAP_SIZE - 1) {
        bin_idx = TORQUE_CAP_SIZE - 1;
        frac = 0.0f;
    }

    float t_low = g_torque_cap_table_wheel[bin_idx];
    float t_high = g_torque_cap_table_wheel[bin_idx + 1 < TORQUE_CAP_SIZE ? bin_idx + 1 : bin_idx];
    float t_wheel = t_low + frac * (t_high - t_low);

    // Convert to crank torque if needed
    float t_cap = t_wheel;
    if (TORQUE_CAP_USE_CRANK) {
        t_cap = t_wheel / (1.0f - TORQUE_CAP_DRIVETRAIN_LOSS);
    }

    // Apply safety margin
    t_cap -= TORQUE_CAP_MARGIN_LB_FT;
    if (t_cap < 0.0f) t_cap = 0.0f;

    return t_cap;
}

/**
 * Lookup NA (naturally aspirated) crank torque for given RPM
 * - Used for feedforward: boost is needed when desired torque > NA capability
 * - This prevents the "chasing shrinking deficit" problem where feedforward
 *   based on actual torque under-requests boost as boost builds
 *
 * @param rpm Engine RPM
 * @return NA crank torque (lb-ft)
 */
static float LookupNATorque(uint16_t rpm) {
    // Clamp RPM to table bounds
    if (rpm < NA_TORQUE_RPM_MIN) {
        return g_na_torque_table[0];
    }
    if (rpm >= NA_TORQUE_RPM_MAX) {
        return g_na_torque_table[NA_TORQUE_TABLE_SIZE - 1];
    }

    // Calculate bin index and fractional part for interpolation
    float rpm_offset = (float)(rpm - NA_TORQUE_RPM_MIN);
    float bin_float = rpm_offset / (float)NA_TORQUE_RPM_STEP;
    int bin_idx = (int)bin_float;
    float frac = bin_float - (float)bin_idx;

    // Bounds check
    if (bin_idx >= NA_TORQUE_TABLE_SIZE - 1) {
        return g_na_torque_table[NA_TORQUE_TABLE_SIZE - 1];
    }

    // Linear interpolation
    float t_low = g_na_torque_table[bin_idx];
    float t_high = g_na_torque_table[bin_idx + 1];
    return t_low + frac * (t_high - t_low);
}

/**
 * Force duty to zero immediately (bypass slew limiting)
 * Used for overboost recovery and safety faults.
 */
static void ForceDutyDump(void) {
    g_control_state.duty_commanded = 0.0f;
    g_control_state.duty_after_slew = 0.0f;
    g_control_state.duty_after_limits = 0.0f;
    g_control_state.duty_cycle = 0.0f;
    g_prev_duty = 0.0f;
    HAL_SetPWM(BOOST_SOLENOID_PWM_PIN, 0.0f);
}

/**
 * Convert commanded wastegate cracking pressure to duty cycle via physics model
 *
 * For 4-port proportional solenoid with equal-area wastegate:
 *   Boost_cracking = Spring + Top_dome - Bottom_dome
 *   Top_dome = Duty × Regulator
 *   Bottom_dome = (1 - Duty) × Regulator
 *
 *   Therefore: Boost_cracking = Spring + Reg×(2×Duty - 1)
 *
 *   Solving for Duty: Duty = (Boost_cracking - Spring + Reg) / (2×Reg)
 *
 * IMPORTANT TERMINOLOGY:
 * - Input is CRACKING PRESSURE (pressure at which wastegate opens)
 * - This equals boost pressure if wastegate responds ideally
 * - Named explicitly as "cracking" to avoid confusion with boost target
 * - PID outputs commanded_cracking_psi, not "desired boost"
 *
 * CRITICAL: This function makes PID control regulator-invariant
 * - Same cracking pressure command produces same boost, regardless of regulator pressure
 * - PID gains don't need retuning if regulator sags
 * - Feed-forward learning operates in pressure domain, not duty domain
 *
 * @param cracking_psi Commanded wastegate cracking pressure (PID output)
 * @param regulator_psi Measured regulator output pressure
 * @param spring_psi Wastegate spring force (PSI equivalent)
 * @return Duty cycle to achieve commanded cracking pressure (0.0-1.0)
 */
static float BoostToDuty(float cracking_psi, float regulator_psi, float spring_psi) {
    // Safety: If regulator too low, return safe fallback
    if (regulator_psi < REGULATOR_MIN_PSI) {
        return 0.0f;  // Fail-safe: wastegates open
    }

    // Physics-based conversion
    // Formula: Duty = (cracking - spring + reg) / (2 × reg)
    float duty = (cracking_psi - spring_psi + regulator_psi) / (2.0f * regulator_psi);

    // Note: Duty is NOT clamped here - safety limits applied later
    // This allows PID to see saturation and back off integrator
    return duty;
}

/**
 * Calculate maximum safe duty cycle for safety limiting
 *
 * SINGLE SOURCE OF TRUTH for dynamic duty limiting calculation.
 *
 * This function encapsulates the complete safety margin logic:
 *   1. Start with overboost fault threshold (OVERBOOST_THRESHOLD_PSI)
 *   2. Back off by safety margin (DUTY_LIMIT_SAFETY_MARGIN_PSI)
 *   3. Convert to duty using physics model
 *   4. Clamp to hardware limits
 *
 * Formula (from proportional valve physics):
 *   Boost_cracking = Spring + Reg×(2×Duty - 1)
 *   Solving for Duty:
 *   Duty_max = (OVERBOOST_THRESHOLD - MARGIN - Spring + Reg) / (2 × Reg)
 *
 * Example (5 PSI spring, 10 PSI regulator, 9 PSI threshold, 0.5 PSI margin):
 *   Duty_max = (9.0 - 0.5 - 5.0 + 10.0) / (2 × 10.0) = 13.5 / 20.0 = 0.675 = 67.5%
 *
 * @param regulator_psi Measured regulator output pressure
 * @return Maximum safe duty cycle (0.0-1.0), clamped to hardware limits
 */
static float CalculateMaxSafeDuty(float regulator_psi) {
    // Target boost: back off from fault threshold by safety margin
    float max_safe_boost = OVERBOOST_THRESHOLD_PSI - DUTY_LIMIT_SAFETY_MARGIN_PSI;

    // Convert to duty using physics model (regulator-invariant)
    float duty_max = BoostToDuty(max_safe_boost, regulator_psi, WASTEGATE_SPRING_PSI);

    // Clamp to hardware-safe range
    if (duty_max < MIN_DUTY_CYCLE_ACTIVE) {
        duty_max = MIN_DUTY_CYCLE_ACTIVE;
    }
    if (duty_max > MAX_DUTY_CYCLE_ABSOLUTE) {
        duty_max = MAX_DUTY_CYCLE_ABSOLUTE;
    }

    return duty_max;
}

/**
 * Apply asymmetric slew rate limiting to prevent commanding faster than pneumatics can respond
 *
 * CRITICAL SAFETY: Asymmetric rates prioritize rapid boost reduction
 * - INCREASING duty (building boost): Slow, prevents overshoot
 * - DECREASING duty (dumping boost): Fast, rapid fault response
 *
 * "Open wastegates NOW" is safer than "close wastegates now"
 *
 * Pneumatic delay sources:
 * - Solenoid flow characteristics (coil energization, valve opening time)
 * - Hose/line length and diameter (pressure wave propagation)
 * - Restrictors or orifices in pneumatic path
 * - Wastegate dome volume (larger volume = slower response)
 * - Diaphragm dynamics (spring rate, friction, hysteresis)
 * - Wastegate linkage mechanical lag
 *
 * Tune empirically: measure actual boost response to duty step changes
 *
 * @param commanded Desired duty cycle
 * @param current Current duty cycle
 * @param dt_sec Time step in seconds
 * @return Slew-limited duty cycle
 */
static float ApplySlewLimit(float commanded, float current, float dt_sec) {
    float delta = commanded - current;

    if (delta > 0.0f) {
        // INCREASING duty (building boost) - use SLOWER rate
        float max_step_increase = g_slew_rate_increase * dt_sec;
        if (delta > max_step_increase) {
            return current + max_step_increase;
        }
    } else if (delta < 0.0f) {
        // DECREASING duty (dumping boost) - use FASTER rate
        float max_step_decrease = g_slew_rate_decrease * dt_sec;
        if (-delta > max_step_decrease) {
            return current - max_step_decrease;
        }
    }

    // Within slew limit or no change
    return commanded;
}

// ============================================================================
// Initialization
// ============================================================================

void BoostControl_Init(void) {
    // Clear state
    memset(&g_control_state, 0, sizeof(ControlState_t));
    memset(&g_sensor_readings, 0, sizeof(SensorReadings_t));

    // Initialize feed-forward gain table to baseline (30.0 lb-ft/psi)
    for (int i = 0; i < FF_TABLE_SIZE; i++) {
        g_ff_gain_table[i] = FF_TABLE_INITIAL_GAIN;
    }

    // Initialize sensor module
    Sensors_Init();

    // Start in OFF mode
    g_control_state.mode = CONTROL_MODE_OFF;

    // Initialize inner PID (Boost error → Boost command, in PSI domain)
    // Sample time: 1/100 Hz = 0.01s
    // Output is desired boost (PSI), which gets converted to duty via physics model
    // NOTE: PID implementation uses Q16.16, so convert float constants at compile time
    PID_Init(&g_control_state.inner_pid,
             FLOAT_TO_Q16(INNER_PID_KP),
             FLOAT_TO_Q16(INNER_PID_KI),
             FLOAT_TO_Q16(INNER_PID_KD),
             FLOAT_TO_Q16(INNER_PID_I_MAX),
             FLOAT_TO_Q16(0.0f),              // Min boost command = 0 PSI
             FLOAT_TO_Q16(MAX_BOOST_PSI),     // Max boost command (safety limit)
             FLOAT_TO_Q16(0.01f));            // dt = 10ms (100 Hz)

    // Initialize outer PID (Torque → Boost target)
    // Sample time: 1/20 Hz = 0.05s (nominal, will vary 10-30 Hz)
    // NOTE: PID implementation uses Q16.16, so convert float constants at compile time
    PID_Init(&g_control_state.outer_pid,
             FLOAT_TO_Q16(OUTER_PID_KP),
             FLOAT_TO_Q16(OUTER_PID_KI),
             FLOAT_TO_Q16(OUTER_PID_KD),
             FLOAT_TO_Q16(OUTER_PID_I_MAX),
             FLOAT_TO_Q16(0.0f),              // Min boost target = 0 PSI
             FLOAT_TO_Q16(MAX_BOOST_PSI),     // Max boost target from safety config
             FLOAT_TO_Q16(0.05f));            // dt = 50ms (20 Hz nominal)

    // Initialize targets
    g_control_state.boost_target_psi = 0.0f;
    g_control_state.duty_cycle = 0.0f;

    HAL_SerialPrint("[BOOST] Control system initialized\r\n");
}

// ============================================================================
// Inner Loop (100 Hz)
// ============================================================================

bool BoostControl_UpdateInner(void) {
    // Increment loop counter
    g_control_state.inner_loop_count++;

    // Read sensors from ADC
    if (!Sensors_Read(&g_sensor_readings)) {
        // Sensor read failed
        HAL_SerialPrint("[BOOST] Sensor read failed\r\n");
        g_control_state.duty_cycle = 0.0f;
        HAL_SetPWM(BOOST_SOLENOID_PWM_PIN, 0.0f);
        return false;
    }

    // ========================================================================
    // OVERBOOST RECOVERY STATE MACHINE
    // ========================================================================
    // Check for overboost condition (before safety system update)
    if (g_sensor_readings.boost_gauge_psi >= OVERBOOST_THRESHOLD_PSI &&
        g_control_state.mode != CONTROL_MODE_OVERBOOST_RECOVERY) {
        // Enter overboost recovery mode
        char buf[64];
        snprintf(buf, sizeof(buf), "[BOOST] OVERBOOST! %.2f PSI >= %.2f PSI threshold\r\n",
                 g_sensor_readings.boost_gauge_psi, OVERBOOST_THRESHOLD_PSI);
        HAL_SerialPrint(buf);

        // Log event (stub for now - TODO: write to FRAM)
        g_control_state.overboost_event_count++;
        g_control_state.last_overboost_time = HAL_GetMillis();
        g_control_state.peak_boost_during_event = g_sensor_readings.boost_gauge_psi;

        // Save current mode and enter recovery
        g_control_state.mode_before_recovery = g_control_state.mode;
        g_control_state.mode = CONTROL_MODE_OVERBOOST_RECOVERY;

        // Reset PIDs
        PID_Reset(&g_control_state.inner_pid);
        PID_Reset(&g_control_state.outer_pid);
    }

    // Handle overboost recovery
    if (g_control_state.mode == CONTROL_MODE_OVERBOOST_RECOVERY) {
        // Track peak boost during recovery
        if (g_sensor_readings.boost_gauge_psi > g_control_state.peak_boost_during_event) {
            g_control_state.peak_boost_during_event = g_sensor_readings.boost_gauge_psi;
        }

        // Check for recovery condition (hysteresis to prevent oscillation)
        if (g_sensor_readings.boost_gauge_psi < OVERBOOST_RECOVERY_PSI) {
            char buf[64];
            snprintf(buf, sizeof(buf), "[BOOST] Recovered: %.2f PSI < %.2f PSI (peak was %.2f PSI)\r\n",
                     g_sensor_readings.boost_gauge_psi, OVERBOOST_RECOVERY_PSI,
                     g_control_state.peak_boost_during_event);
            HAL_SerialPrint(buf);

            // Return to previous mode
            g_control_state.mode = g_control_state.mode_before_recovery;
        } else {
            // Still in recovery - dump boost
            ForceDutyDump();
            Safety_PetWatchdog();
            return true;  // Not a fault, just recovering
        }
    }

    // Update safety system (validates sensors, checks faults)
    // torque_stale = false for now (TODO: track torque data age)
    bool safe_to_control = Safety_Update(&g_sensor_readings, false);

    if (!safe_to_control) {
        // Safety fault - force duty to 0%
        ForceDutyDump();
        PID_Reset(&g_control_state.inner_pid);
        return false;
    }

    // Calculate dynamic duty limit based on measured regulator pressure
    // This adapts to regulator sag/variation and prevents saturation at unsafe boost levels
    // SINGLE SOURCE OF TRUTH: See CalculateMaxSafeDuty() for complete formula
    float dynamic_duty_limit = CalculateMaxSafeDuty(g_sensor_readings.regulator_psi);

    // Respect user-configured max duty (for gradual tuning up from 30%)
    if (dynamic_duty_limit > g_max_duty_cycle) {
        dynamic_duty_limit = g_max_duty_cycle;
    }

    // Store dynamic limit for telemetry (helps diagnose if we're fighting the clamp)
    g_control_state.dynamic_duty_limit = dynamic_duty_limit;

    // Compute duty cycle based on mode
    float duty = 0.0f;

    switch (g_control_state.mode) {
        case CONTROL_MODE_OFF:
            // No control
            duty = 0.0f;
            PID_Reset(&g_control_state.inner_pid);
            break;

        case CONTROL_MODE_MANUAL:
            // Use manual duty (clamped by safety)
            duty = g_manual_duty;
            PID_Reset(&g_control_state.inner_pid);
            break;

        case CONTROL_MODE_BOOST_ONLY:
        case CONTROL_MODE_CASCADE: {
            // Run inner PID: boost_target → commanded_cracking_psi (in PSI domain)
            //
            // IMPORTANT NAMING: PID output is CRACKING PRESSURE, not just "boost"
            // - At steady state: integral term ≈ target, proportional term ≈ 0
            // - PID commands: "wastegate should crack at X PSI"
            // - This equals boost pressure (if wastegate responds ideally)
            // - Named explicitly to avoid sign errors in future cascade work
            //
            // Note: MAP sensor reads boost pressure (manifold absolute pressure)
            // NOTE: PID uses Q16.16, so convert float inputs and output
            int32_t commanded_cracking_q16 = PID_Update(
                &g_control_state.inner_pid,
                FLOAT_TO_Q16(g_control_state.boost_target_psi),
                FLOAT_TO_Q16(g_sensor_readings.map_psi));
            float commanded_cracking_psi = Q16_TO_FLOAT(commanded_cracking_q16);

            // Convert commanded cracking pressure to duty cycle using physics model
            // This makes control regulator-invariant
            duty = BoostToDuty(commanded_cracking_psi,
                              g_sensor_readings.regulator_psi,
                              WASTEGATE_SPRING_PSI);

            // DIAGNOSTIC: Store duty before slew/clamp (shows what PID+physics wants)
            g_control_state.duty_commanded = duty;

            // Apply slew rate limiting to prevent commanding faster than pneumatics can respond
            // dt = 0.01 seconds (100 Hz loop)
            duty = ApplySlewLimit(duty, g_prev_duty, 0.01f);

            // DIAGNOSTIC: Store duty after slew (shows slew limiter effect)
            g_control_state.duty_after_slew = duty;
            break;
        }
    }

    // Clamp duty to safety limits (defense in depth)
    if (duty < 0.0f) duty = 0.0f;
    if (duty > dynamic_duty_limit) duty = dynamic_duty_limit;

    // Store final duty cycle (after all limits applied)
    g_control_state.duty_cycle = duty;
    g_control_state.duty_after_limits = duty;  // Alias for telemetry clarity
    g_prev_duty = duty;  // Track for next iteration's slew limiter

    // Output to PWM hardware
    HAL_SetPWM(BOOST_SOLENOID_PWM_PIN, duty);

    // Pet watchdog (we're alive)
    Safety_PetWatchdog();

    return true;
}

// ============================================================================
// Outer Loop (10-30 Hz)
// ============================================================================

void BoostControl_UpdateOuter(const TorqueData_t* torque) {
    // Increment loop counter
    g_control_state.outer_loop_count++;

    // Only run outer loop in CASCADE mode
    if (g_control_state.mode != CONTROL_MODE_CASCADE) {
        // Reset outer PID when not in cascade mode
        PID_Reset(&g_control_state.outer_pid);
        return;
    }

    // Validate torque data
    if (torque == NULL || !torque->valid) {
        // No valid torque data - enter safe mode
        HAL_SerialPrint("[BOOST] Invalid torque data - entering safe mode\r\n");
        g_control_state.boost_target_psi = 0.0f;
        g_control_state.mode = CONTROL_MODE_OFF;
        PID_Reset(&g_control_state.outer_pid);
        return;
    }

    // Check data age (must be fresh)
    uint32_t now = HAL_GetMillis();
    uint32_t age_ms = now - torque->timestamp;

    if (age_ms > TORQUE_STALENESS_MS) {
        // Torque data too old - UDS link may be down
        char buf[64];
        snprintf(buf, sizeof(buf), "[BOOST] Stale torque data (%lu ms old) - entering safe mode\r\n", age_ms);
        HAL_SerialPrint(buf);

        // Enter safe mode - dump boost
        g_control_state.boost_target_psi = 0.0f;
        g_control_state.mode = CONTROL_MODE_OFF;
        PID_Reset(&g_control_state.outer_pid);
        return;
    }

    // ========================================================================
    // PHASE B: DEFICIT-BASED TORQUE-FOLLOWING CONTROL
    // ========================================================================
    //
    // CRITICAL FIX: Feedforward uses NA capability, NOT actual torque
    //
    // The "chasing shrinking deficit" problem:
    // - Old logic: deficit = torque_target - actual_torque
    // - As boost builds, actual_torque rises, so deficit shrinks
    // - Controller under-requests boost because it sees smaller deficit
    //
    // Correct logic:
    // - Feedforward: shortfall = torque_target - NA_capability (fixed per RPM)
    // - PI trim: uses actual torque error for fine-tuning
    // ========================================================================

    // Clamp requested torque to achievable cap (prevents windup at WOT)
    float torque_target = torque->requested_lb_ft;
    if (torque->rpm > 0) {
        float cap = LookupTorqueCap(torque->rpm);
        if (cap > 0.0f && torque_target > cap) {
            torque_target = cap;
        }
    }

    // Feedforward: based on NA capability, NOT actual torque
    // This prevents the "chasing shrinking deficit" problem
    float na_capability = 0.0f;
    if (torque->rpm > 0) {
        na_capability = LookupNATorque(torque->rpm);
    }

    float shortfall = torque_target - na_capability;
    float boost_ff = 0.0f;

    // Lookup gain from table (RPM → lb-ft/psi)
    float ff_gain = FF_TABLE_INITIAL_GAIN;
    if (torque->rpm > 0) {
        ff_gain = LookupFFGain(torque->rpm);
    }

    if (shortfall > TORQUE_DEADBAND_LB_FT && ff_gain > 0.1f) {
        boost_ff = (shortfall - TORQUE_DEADBAND_LB_FT) / ff_gain;
    }

    // PI correction: based on actual torque error (fine-tuning)
    // This handles model mismatch and real-world variation
    float torque_error = torque_target - torque->actual_lb_ft;
    float error_db = 0.0f;
    if (fabsf(torque_error) > TORQUE_DEADBAND_LB_FT) {
        error_db = torque_error - copysignf(TORQUE_DEADBAND_LB_FT, torque_error);
    }

    // CRITICAL: Only integrate when boost is needed (shortfall > deadband)
    // This prevents windup during NA operation
    float pi_trim = 0.0f;
    if (shortfall > TORQUE_DEADBAND_LB_FT) {
        // Run PI on actual torque deficit for fine-tuning
        // NOTE: PID uses Q16.16, so convert float inputs and output
        int32_t pi_trim_q16 = PID_Update(
            &g_control_state.outer_pid,
            FLOAT_TO_Q16(error_db),        // Setpoint = signed error (with deadband)
            FLOAT_TO_Q16(0.0f));           // Measurement = 0 (error = error_db)
        pi_trim = Q16_TO_FLOAT(pi_trim_q16);
    } else {
        // No boost needed - reset integrator to prevent windup
        PID_Reset(&g_control_state.outer_pid);
        pi_trim = 0.0f;
    }

    // Combine feed-forward and PI correction
    float boost_target = boost_ff + pi_trim;

    // Clamp boost target to safety limits
    if (boost_target < 0.0f) boost_target = 0.0f;
    if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;

    // Update boost target for inner loop
    g_control_state.boost_target_psi = boost_target;
}

// ============================================================================
// Mode Control
// ============================================================================

void BoostControl_SetMode(ControlMode_t mode) {
    if (g_control_state.mode == mode) {
        return;  // Already in this mode
    }

    // Reset PIDs when changing modes
    PID_Reset(&g_control_state.inner_pid);
    PID_Reset(&g_control_state.outer_pid);

    // Mode-specific initialization
    switch (mode) {
        case CONTROL_MODE_OFF:
            g_control_state.boost_target_psi = 0.0f;
            g_control_state.duty_cycle = 0.0f;
            HAL_SerialPrint("[BOOST] Mode: OFF\r\n");
            break;

        case CONTROL_MODE_MANUAL:
            g_control_state.boost_target_psi = 0.0f;
            g_control_state.duty_cycle = g_manual_duty;
            HAL_SerialPrint("[BOOST] Mode: MANUAL\r\n");
            break;

        case CONTROL_MODE_BOOST_ONLY:
            // Keep current boost target (set via BoostControl_SetBoostTarget)
            HAL_SerialPrint("[BOOST] Mode: BOOST_ONLY\r\n");
            break;

        case CONTROL_MODE_CASCADE:
            // Outer loop will set boost target
            HAL_SerialPrint("[BOOST] Mode: CASCADE\r\n");
            break;

        case CONTROL_MODE_OVERBOOST_RECOVERY:
            // Should not manually set this mode - it's entered automatically
            HAL_SerialPrint("[BOOST] Mode: OVERBOOST_RECOVERY (automatic)\r\n");
            g_control_state.duty_cycle = 0.0f;
            break;
    }

    g_control_state.mode = mode;
}

ControlMode_t BoostControl_GetMode(void) {
    return g_control_state.mode;
}

// ============================================================================
// Manual Control
// ============================================================================

void BoostControl_SetManualDuty(float duty) {
    // Clamp to safety limits
    if (duty < 0.0f) duty = 0.0f;
    if (duty > g_max_duty_cycle) duty = g_max_duty_cycle;

    g_manual_duty = duty;

    // If in manual mode, update duty immediately
    if (g_control_state.mode == CONTROL_MODE_MANUAL) {
        g_control_state.duty_cycle = duty;
    }
}

void BoostControl_SetBoostTarget(float target_psi) {
    // Clamp to safety limits
    if (target_psi < 0.0f) target_psi = 0.0f;
    if (target_psi > MAX_BOOST_PSI) target_psi = MAX_BOOST_PSI;

    g_control_state.boost_target_psi = target_psi;
}

// ============================================================================
// Getters
// ============================================================================

float BoostControl_GetBoostTarget(void) {
    return g_control_state.boost_target_psi;
}

float BoostControl_GetDuty(void) {
    return g_control_state.duty_cycle;
}

const SensorReadings_t* BoostControl_GetSensorReadings(void) {
    return &g_sensor_readings;
}

// ============================================================================
// PID Tuning
// ============================================================================

void BoostControl_ResetPID(void) {
    PID_Reset(&g_control_state.inner_pid);
    PID_Reset(&g_control_state.outer_pid);
    HAL_SerialPrint("[BOOST] PID controllers reset\r\n");
}

void BoostControl_SetInnerGains(float kp, float ki, float kd) {
    // PID uses Q16.16, convert float inputs at runtime
    PID_SetGains(&g_control_state.inner_pid,
                 FLOAT_TO_Q16(kp),
                 FLOAT_TO_Q16(ki),
                 FLOAT_TO_Q16(kd));

    char buf[64];
    snprintf(buf, sizeof(buf), "[BOOST] Inner PID: Kp=%.3f Ki=%.3f Kd=%.3f\r\n", kp, ki, kd);
    HAL_SerialPrint(buf);
}

void BoostControl_SetOuterGains(float kp, float ki, float kd) {
    // PID uses Q16.16, convert float inputs at runtime
    PID_SetGains(&g_control_state.outer_pid,
                 FLOAT_TO_Q16(kp),
                 FLOAT_TO_Q16(ki),
                 FLOAT_TO_Q16(kd));

    char buf[64];
    snprintf(buf, sizeof(buf), "[BOOST] Outer PID: Kp=%.3f Ki=%.3f Kd=%.3f\r\n", kp, ki, kd);
    HAL_SerialPrint(buf);
}

// ============================================================================
// Overboost and Feed-Forward API
// ============================================================================

uint32_t BoostControl_GetOverboostCount(void) {
    return g_control_state.overboost_event_count;
}

float BoostControl_GetFFGain(uint16_t rpm) {
    return LookupFFGain(rpm);
}

// ============================================================================
// Telemetry
// ============================================================================

void BoostControl_PrintTelemetry(void) {
    char buf[128];

    // Mode
    const char* mode_str = "UNKNOWN";
    switch (g_control_state.mode) {
        case CONTROL_MODE_OFF:              mode_str = "OFF"; break;
        case CONTROL_MODE_MANUAL:           mode_str = "MANUAL"; break;
        case CONTROL_MODE_BOOST_ONLY:       mode_str = "BOOST_ONLY"; break;
        case CONTROL_MODE_CASCADE:          mode_str = "CASCADE"; break;
        case CONTROL_MODE_OVERBOOST_RECOVERY: mode_str = "OVERBOOST_RECOVERY"; break;
    }

    snprintf(buf, sizeof(buf), "Mode: %s\r\n", mode_str);
    HAL_SerialPrint(buf);

    // Overboost events
    if (g_control_state.overboost_event_count > 0) {
        snprintf(buf, sizeof(buf), "Overboost Events: %lu (last: %.2f PSI peak)\r\n",
                 g_control_state.overboost_event_count,
                 g_control_state.peak_boost_during_event);
        HAL_SerialPrint(buf);
    }

    // ========================================================================
    // CRITICAL BRING-UP DIAGNOSTICS
    // ========================================================================
    HAL_SerialPrint("\r\n--- DUTY CYCLE PIPELINE (Shows if fighting clamp) ---\r\n");

    snprintf(buf, sizeof(buf), "  Boost Actual:       %.2f PSI\r\n", g_sensor_readings.map_psi);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "  Duty Commanded:     %.1f%%  (PID+physics, before slew/clamp)\r\n",
             g_control_state.duty_commanded * 100.0f);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "  Duty After Slew:    %.1f%%  (after slew rate limiting)\r\n",
             g_control_state.duty_after_slew * 100.0f);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "  Duty After Limits:  %.1f%%  (final output to hardware)\r\n",
             g_control_state.duty_after_limits * 100.0f);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "  Dynamic Duty Limit: %.1f%%  (physics-based safety ceiling)\r\n",
             g_control_state.dynamic_duty_limit * 100.0f);
    HAL_SerialPrint(buf);

    // Show if we're hitting limits
    if (g_control_state.duty_commanded > g_control_state.duty_after_limits + 0.01f) {
        snprintf(buf, sizeof(buf), "  *** CLAMPED: PID wants %.1f%%, limited to %.1f%% ***\r\n",
                 g_control_state.duty_commanded * 100.0f,
                 g_control_state.duty_after_limits * 100.0f);
        HAL_SerialPrint(buf);
    }

    if (fabsf(g_control_state.duty_after_slew - g_control_state.duty_commanded) > 0.01f) {
        snprintf(buf, sizeof(buf), "  *** SLEW LIMITED: %.1f%% → %.1f%% ***\r\n",
                 g_control_state.duty_commanded * 100.0f,
                 g_control_state.duty_after_slew * 100.0f);
        HAL_SerialPrint(buf);
    }

    HAL_SerialPrint("\r\n--- SYSTEM STATE ---\r\n");

    // Dynamic duty limit calculation (single source of truth)
    float dynamic_limit = CalculateMaxSafeDuty(g_sensor_readings.regulator_psi);

    snprintf(buf, sizeof(buf), "Regulator: %.2f PSI  |  User Limit: %.1f%%\r\n",
             g_sensor_readings.regulator_psi,
             g_max_duty_cycle * 100.0f);
    HAL_SerialPrint(buf);

    // Sensor readings
    snprintf(buf, sizeof(buf), "MAP: %.2f PSI  |  Dome: %.2f/%.2f PSI\r\n",
             g_sensor_readings.map_psi,
             g_sensor_readings.dome_top_psi,
             g_sensor_readings.dome_bot_psi);
    HAL_SerialPrint(buf);

    // Control outputs
    snprintf(buf, sizeof(buf), "Target: %.2f PSI  |  Error: %.2f PSI\r\n",
             g_control_state.boost_target_psi,
             g_control_state.boost_target_psi - g_sensor_readings.map_psi);
    HAL_SerialPrint(buf);

    // Inner PID state
    // NOTE: PID stores integral in Q16.16, convert to float for display
    int32_t inner_integral_q16 = PID_GetIntegral(&g_control_state.inner_pid);
    float inner_integral = Q16_TO_FLOAT(inner_integral_q16);
    bool inner_saturated = PID_IsSaturated(&g_control_state.inner_pid);

    snprintf(buf, sizeof(buf), "Inner PID: I=%.3f  Saturated=%s\r\n",
             inner_integral,
             inner_saturated ? "YES" : "NO");
    HAL_SerialPrint(buf);

    // Outer PID state (if in cascade mode)
    if (g_control_state.mode == CONTROL_MODE_CASCADE) {
        // NOTE: PID stores integral in Q16.16, convert to float for display
        int32_t outer_integral_q16 = PID_GetIntegral(&g_control_state.outer_pid);
        float outer_integral = Q16_TO_FLOAT(outer_integral_q16);
        bool outer_saturated = PID_IsSaturated(&g_control_state.outer_pid);

        snprintf(buf, sizeof(buf), "Outer PID: I=%.3f  Saturated=%s\r\n",
                 outer_integral,
                 outer_saturated ? "YES" : "NO");
        HAL_SerialPrint(buf);
    }

    // Loop counters
    snprintf(buf, sizeof(buf), "Loops: Inner=%lu  Outer=%lu\r\n",
             g_control_state.inner_loop_count,
             g_control_state.outer_loop_count);
    HAL_SerialPrint(buf);
}

void BoostControl_PrintCSV(void) {
    // CSV format for easy plotting/logging
    // Header: boost_actual,duty_commanded,duty_after_slew,duty_after_limits,dynamic_limit
    char buf[128];
    snprintf(buf, sizeof(buf), "%.2f,%.3f,%.3f,%.3f,%.3f\r\n",
             g_sensor_readings.map_psi,
             g_control_state.duty_commanded,
             g_control_state.duty_after_slew,
             g_control_state.duty_after_limits,
             g_control_state.dynamic_duty_limit);
    HAL_SerialPrint(buf);
}
