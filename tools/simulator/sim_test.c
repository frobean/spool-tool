/**
 * SpoolTool - Simulator Test Harness
 *
 * Validates cascade controller against plant simulator
 * Run this BEFORE deploying to car to catch stability issues
 *
 * Compile: gcc -o sim_test sim_test.c plant_simulator.c -lm -I../../src -I../../include
 * Run: ./sim_test (writes CSV files to out/)
 */

#include "plant_simulator.h"
#include "config_common.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

// Simulator torque is wheel torque; override cap conversion.
#undef TORQUE_CAP_USE_CRANK
#define TORQUE_CAP_USE_CRANK 0

// Simplified controller implementation for testing
// (Real controller is in BoostControl.c, this is a standalone version)

static FILE *g_out = NULL;
static bool g_use_torque_cap = true;
static float g_boost_target_ceiling = MAX_BOOST_PSI;

static float lowpass_filter(float current, float target, float tau_sec, float dt_sec) {
    if (tau_sec < 0.001f) return target;
    float alpha = 1.0f - expf(-dt_sec / tau_sec);
    return current + alpha * (target - current);
}

typedef struct {
    // Feedforward state
    float boost_required_psi;       // Boost needed based on torque deficit
    float duty_trim;                // Slow learning trim adjustment
    float duty_commanded;           // Final duty output

    // For logging/debug
    float na_torque_capability;     // NA torque at current RPM
    float torque_shortfall;         // How much torque we're short

    // Legacy fields (for compatibility)
    float boost_target_psi;
    float boost_target_filtered;
    float dome_target_psi;
    float integral_boost;
    float integral_torque;
    float prev_error_boost;
    float prev_boost_target;        // For slew detection
    float prev_boost_actual;        // For predictive backoff
    float last_error;
    float last_p_term;
    float last_i_term;
    float last_d_term;
    float last_duty_pre;
    float last_duty_post;
    float outer_p_term;
    float outer_i_term;
    bool in_overboost_recovery;
} SimpleController_t;

// Setpoint filter time constant - slower than plant to ensure stability
// Plant has ~250ms turbo spool + ~150ms pneumatic = ~400ms total
// Use 500ms to give margin for stability
#define SETPOINT_FILTER_TAU_SEC  0.5f
#define BOOST_SOFT_KNEE_PSI      (MAX_BOOST_PSI - 0.5f)

// Low-pass filter for setpoint (same math as plant_simulator)
static float setpoint_filter(float current, float target, float tau_sec, float dt_sec) {
    if (tau_sec < 0.001f) return target;
    float alpha = 1.0f - expf(-dt_sec / tau_sec);
    return current + alpha * (target - current);
}


// Torque cap table (wheel torque @ 7 PSI)
static const float g_torque_cap_table_wheel[TORQUE_CAP_SIZE] = {
    360.0f,  // 2500
    400.0f,  // 3000
    460.0f,  // 3500
    510.0f,  // 4000
    540.0f,  // 4500
    555.0f,  // 5000
    562.0f,  // 5500
    545.0f,  // 6000
    520.0f,  // 6500
    500.0f   // 7000
};

// NA torque curve (CRANK torque) from stock Gen2 Coyote dyno
// RPM:  2000  2500  3000  3500  4000  4500  5000  5500  6000  6500  7000
static const float g_na_torque_table_crank[NA_TORQUE_TABLE_SIZE] = {
    NA_TORQUE_TABLE_VALUES
};

// Lookup NA torque capability at given RPM (returns crank torque)
static float LookupNATorque(float rpm) {
    if (rpm < NA_TORQUE_RPM_MIN) rpm = NA_TORQUE_RPM_MIN;
    if (rpm > NA_TORQUE_RPM_MAX) rpm = NA_TORQUE_RPM_MAX;

    float rpm_offset = rpm - NA_TORQUE_RPM_MIN;
    float bin_float = rpm_offset / (float)NA_TORQUE_RPM_STEP;
    int bin_idx = (int)bin_float;
    float frac = bin_float - (float)bin_idx;

    if (bin_idx >= NA_TORQUE_TABLE_SIZE - 1) {
        bin_idx = NA_TORQUE_TABLE_SIZE - 1;
        frac = 0.0f;
    }

    float t_low = g_na_torque_table_crank[bin_idx];
    float t_high = g_na_torque_table_crank[bin_idx + 1 < NA_TORQUE_TABLE_SIZE ? bin_idx + 1 : bin_idx];
    return t_low + frac * (t_high - t_low);
}

// Convert desired boost (PSI) to duty cycle using physics model
static float BoostToDuty(float boost_psi, float spring_psi, float regulator_psi) {
    // Cracking pressure = boost we want to achieve
    float cracking = boost_psi;

    // Physics: Duty = (Cracking - Spring + Reg) / (2 * Reg)
    float duty = (cracking - spring_psi + regulator_psi) / (2.0f * regulator_psi);
    // Calibrate duty mapping to match plant (7 PSI target -> ~7 PSI actual)
    duty *= 0.94f;

    // Clamp to valid range
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.95f) duty = 0.95f;

    return duty;
}

static float LookupTorqueCap(uint16_t rpm) {
    if (rpm < TORQUE_CAP_RPM_MIN) rpm = TORQUE_CAP_RPM_MIN;
    if (rpm > TORQUE_CAP_RPM_MAX) rpm = TORQUE_CAP_RPM_MAX;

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

    float t_cap = t_wheel;
    if (TORQUE_CAP_USE_CRANK) {
        t_cap = t_wheel / (1.0f - TORQUE_CAP_DRIVETRAIN_LOSS);
    }
    t_cap -= TORQUE_CAP_MARGIN_LB_FT;
    if (t_cap < 0.0f) t_cap = 0.0f;
    return t_cap;
}

// PID for inner loop (boost → cracking pressure → PWM)
static float ControllerInner(SimpleController_t *ctrl,
                              float boost_actual_psi,
                              float dome_delta_psi,
                              float regulator_psi,
                              float spring_psi,
                              float dt_sec) {
    float error = ctrl->boost_target_filtered - boost_actual_psi;

    float kp = INNER_PID_KP;
    float ki = INNER_PID_KI;
    float kd = INNER_PID_KD;

    // Detect slewing: freeze integral when target is ramping UP and we're below target
    // This prevents positive windup during ramp, but allows negative correction after overshoot
    float target_rate = 0.0f;
    if (dt_sec > 0.001f) {
        target_rate = (ctrl->boost_target_filtered - ctrl->prev_boost_target) / dt_sec;
    }
    ctrl->prev_boost_target = ctrl->boost_target_filtered;

    // Smart anti-windup:
    // - If target is ramping UP and error is positive (below target): don't accumulate
    // - Otherwise: accumulate normally
    const float SLEW_THRESHOLD = 0.5f;  // PSI/sec
    bool slewing_up = target_rate > SLEW_THRESHOLD;
    bool below_target = error > 0.0f;

    if (!(slewing_up && below_target)) {
        ctrl->integral_boost += error * dt_sec;
        if (ctrl->integral_boost > INNER_PID_I_MAX) ctrl->integral_boost = INNER_PID_I_MAX;
        if (ctrl->integral_boost < -INNER_PID_I_MAX) ctrl->integral_boost = -INNER_PID_I_MAX;
    }

    float p_term = kp * error;
    float i_term = ki * ctrl->integral_boost;

    // Derivative on measurement (not error) to avoid setpoint kick
    // Negative because we want to damp changes in boost_actual
    float d_term = 0.0f;
    if (dt_sec > 0.001f) {
        float d_error = (error - ctrl->prev_error_boost) / dt_sec;
        d_term = kd * d_error;
        ctrl->prev_error_boost = error;
    }

    // Feedforward from filtered target + PID trim
    float commanded_cracking = ctrl->boost_target_filtered + p_term + i_term + d_term;
    ctrl->last_d_term = d_term;

    // Predictive backoff: reduce commanded cracking when approaching target fast
    // This anticipates overshoot and backs off early
    float boost_rate = 0.0f;
    if (dt_sec > 0.001f) {
        boost_rate = (boost_actual_psi - ctrl->prev_boost_actual) / dt_sec;
    }
    ctrl->prev_boost_actual = boost_actual_psi;

    // If boost is rising and we're close to target, back off proportionally
    const float ANTICIPATION_DISTANCE = 3.0f;  // Start backing off within 3 PSI of target
    const float ANTICIPATION_GAIN = 1.2f;      // How much to back off per PSI/sec of approach
    if (boost_rate > 0.1f && error > 0.0f && error < ANTICIPATION_DISTANCE) {
        // Approaching target - reduce commanded cracking
        float proximity = 1.0f - (error / ANTICIPATION_DISTANCE);  // 0 at edge, 1 at target
        float backoff = boost_rate * ANTICIPATION_GAIN * proximity;
        commanded_cracking -= backoff;
    }

    // Hard ceiling with anti-windup: clamp and back-calculate integrator
    if (commanded_cracking > MAX_BOOST_PSI) {
        commanded_cracking = MAX_BOOST_PSI;
        if (ki > 0.0f) {
            float i_needed = commanded_cracking - (ctrl->boost_target_filtered + p_term + d_term);
            ctrl->integral_boost = i_needed / ki;
            if (ctrl->integral_boost > INNER_PID_I_MAX) ctrl->integral_boost = INNER_PID_I_MAX;
            if (ctrl->integral_boost < -INNER_PID_I_MAX) ctrl->integral_boost = -INNER_PID_I_MAX;
            i_term = ki * ctrl->integral_boost;
        }
    }


    // Allow cracking to go negative (actively opens wastegate)
    // Duty clamp at 0% handles the physics floor

    ctrl->dome_target_psi = commanded_cracking - spring_psi;

    if (regulator_psi < 0.1f) {
        regulator_psi = 0.1f;
    }
    float duty_pre = (commanded_cracking - spring_psi + regulator_psi) / (2.0f * regulator_psi);
    float duty = duty_pre;

    // Apply predictive backoff directly to duty
    if (boost_rate > 0.1f && error > 0.0f && error < ANTICIPATION_DISTANCE) {
        float proximity = 1.0f - (error / ANTICIPATION_DISTANCE);
        float duty_backoff = boost_rate * 0.05f * proximity;  // 5% duty reduction per PSI/sec
        duty -= duty_backoff;
    }

    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.95f) duty = 0.95f;

    ctrl->last_error = error;
    ctrl->last_p_term = p_term;
    ctrl->last_i_term = i_term;
    ctrl->last_d_term = 0.0f;
    ctrl->last_duty_pre = duty_pre;
    ctrl->last_duty_post = duty;
    (void)dome_delta_psi;

    return duty;
}

// NA mode: force wastegate open and reset inner integrator
static float ControllerInnerNA(SimpleController_t *ctrl) {
    ctrl->integral_boost = 0.0f;
    ctrl->prev_error_boost = 0.0f;
    ctrl->last_error = 0.0f;
    ctrl->last_p_term = 0.0f;
    ctrl->last_i_term = 0.0f;
    ctrl->last_d_term = 0.0f;
    ctrl->last_duty_pre = 0.0f;
    ctrl->last_duty_post = 0.0f;
    ctrl->dome_target_psi = -WASTEGATE_SPRING_PSI;
    return 0.0f;  // Fully open gate
}

// Simple outer loop (torque deficit → boost target)
static void ControllerOuter(SimpleController_t *ctrl, float desired_torque, float actual_torque, float rpm, float dt_sec) {
    const float DEADBAND = TORQUE_DEADBAND_LB_FT;
    const float FF_GAIN = FF_TABLE_INITIAL_GAIN;
    const float KP_OUTER = OUTER_PID_KP;

    // Apply torque cap if enabled
    float torque_target = desired_torque;
    if (g_use_torque_cap && rpm > 0.0f) {
        float cap = LookupTorqueCap((uint16_t)rpm);
        if (cap > 0.0f && torque_target > cap) {
            torque_target = cap;
        }
    }

    // Feedforward: based on NA capability, not actual torque
    // This prevents the "chasing shrinking deficit" problem
    float na_capability = LookupNATorque(rpm);
    float shortfall = torque_target - na_capability;
    float boost_ff = 0.0f;
    if (shortfall > DEADBAND && FF_GAIN > 0.1f) {
        boost_ff = (shortfall - DEADBAND) / FF_GAIN;
    }

    // PI trim: based on actual torque error (fine-tuning)
    float error = torque_target - actual_torque;
    float error_db = 0.0f;
    if (fabsf(error) > DEADBAND) {
        error_db = error - copysignf(DEADBAND, error);
    }

    float pi_trim = 0.0f;
    if (shortfall > DEADBAND) {
        // Only accumulate integral when boost is needed
        ctrl->integral_torque += error_db * dt_sec;
        if (ctrl->integral_torque > OUTER_PID_I_MAX) ctrl->integral_torque = OUTER_PID_I_MAX;
        if (ctrl->integral_torque < -OUTER_PID_I_MAX) ctrl->integral_torque = -OUTER_PID_I_MAX;
        ctrl->outer_p_term = KP_OUTER * error_db;
        ctrl->outer_i_term = OUTER_PID_KI * ctrl->integral_torque;
        pi_trim = ctrl->outer_p_term + ctrl->outer_i_term;
    } else {
        ctrl->integral_torque = 0.0f;  // Reset when NA
        ctrl->outer_p_term = 0.0f;
        ctrl->outer_i_term = 0.0f;
    }

    float target = boost_ff + pi_trim;

    // Soft knee near max boost to gently compress targets
    if (target > BOOST_SOFT_KNEE_PSI) {
        float t = (target - BOOST_SOFT_KNEE_PSI) / (MAX_BOOST_PSI - BOOST_SOFT_KNEE_PSI);
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        target = BOOST_SOFT_KNEE_PSI + (MAX_BOOST_PSI - BOOST_SOFT_KNEE_PSI) * t * t;
    }


    // Clamp to safety limits
    if (target < 0.0f) target = 0.0f;
    if (target > g_boost_target_ceiling) target = g_boost_target_ceiling;

    // Slew limit boost target to avoid setpoint cliffs
    float max_step = BOOST_TARGET_SLEW_PSI_PER_SEC * dt_sec;
    float delta = target - ctrl->boost_target_psi;
    if (delta > max_step) delta = max_step;
    if (delta < -max_step) delta = -max_step;
    ctrl->boost_target_psi += delta;
}

// Test scenario: gradual throttle increase
void test_gradual_throttle(void) {
    fprintf(g_out, "# Test: Gradual Throttle Increase (Torque-Following Validation)\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,deficit,boost_target,boost_actual,duty,wastegate_pos,regulator_psi,dome_delta,dome_target,dome_error,boost_error,outer_p,outer_i,p_term,i_term,d_term,duty_pre,duty_post,int_boost,int_torque,overboost\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 3000.0f);

    SimpleController_t ctrl = {0};

    float sim_time = 0.0f;
    float dt_inner = 1.0f / (float)INNER_LOOP_RATE_HZ;
    float dt_outer = 1.0f / (float)OUTER_LOOP_RATE_HZ;
    int outer_counter = 0;
    int outer_divider = INNER_LOOP_RATE_HZ / OUTER_LOOP_RATE_HZ;
    if (outer_divider < 1) outer_divider = 1;

    // Gradually increase throttle from 0% to 80% over 5 seconds
    for (int step = 0; step < 1000; step++) {
        sim_time = step * dt_inner;

        // Throttle ramp: 0% → 80% over 5 seconds
        float throttle = 0.0f;
        if (sim_time < 5.0f) {
            throttle = (sim_time / 5.0f) * 0.8f;
        } else {
            throttle = 0.8f;  // Hold at 80%
        }
        PlantSim_SetThrottle(&plant, throttle);

        // Outer loop @ 20 Hz (every 5 inner steps)
        if (outer_counter++ >= outer_divider) {
            outer_counter = 0;
            ControllerOuter(&ctrl, plant.desired_torque_lb_ft, plant.actual_torque_lb_ft, plant.engine_rpm, dt_outer);
        }

        // Overboost recovery (softer approach - back off to 60% of limit instead of full dump)
        if (plant.boost_psi >= OVERBOOST_THRESHOLD_PSI && !ctrl.in_overboost_recovery) {
            ctrl.in_overboost_recovery = true;
            ctrl.boost_target_psi = MAX_BOOST_PSI * 0.6f;  // 3.0 PSI, not 0.0 (prevents limit cycle)
        }
        if (ctrl.in_overboost_recovery && plant.boost_psi < OVERBOOST_RECOVERY_PSI) {
            ctrl.in_overboost_recovery = false;
        }

        // Filter setpoint so inner loop only tracks what plant can achieve
        ctrl.boost_target_filtered = setpoint_filter(ctrl.boost_target_filtered,
                                                     ctrl.boost_target_psi,
                                                     SETPOINT_FILTER_TAU_SEC, dt_inner);

        // Inner loop @ 100 Hz - always runs, tracks filtered boost_target
        float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float duty = 0.0f;
        if (!ctrl.in_overboost_recovery) {
            duty = ControllerInner(&ctrl, plant.boost_psi, dome_delta, plant.regulator_psi,
                                   WASTEGATE_SPRING_PSI, dt_inner);
        }

        // Step plant
        PlantSim_Step(&plant, &params, duty, dt_inner);

        // Log every 10ms
        dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float deficit = fmaxf(0.0f, plant.desired_torque_lb_ft - plant.actual_torque_lb_ft - TORQUE_DEADBAND_LB_FT);
        float boost_error = ctrl.boost_target_filtered - plant.boost_psi;  // Use filtered target for error calc
        float dome_error = ctrl.dome_target_psi - dome_delta;
        fprintf(g_out, "%.3f,%.3f,%.0f,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n",
               sim_time, throttle, plant.engine_rpm,
               plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
               deficit, ctrl.boost_target_psi, plant.boost_psi,
               duty, plant.wastegate_position, plant.regulator_psi,
               dome_delta, ctrl.dome_target_psi, dome_error, boost_error,
               ctrl.outer_p_term, ctrl.outer_i_term,
               ctrl.last_p_term, ctrl.last_i_term, ctrl.last_d_term,
               ctrl.last_duty_pre, ctrl.last_duty_post,
               ctrl.integral_boost, ctrl.integral_torque,
               ctrl.in_overboost_recovery ? 1 : 0);
    }
}

// Test scenario: aggressive throttle stab (tests overshoot)
void test_throttle_stab(void) {
    fprintf(g_out, "# Test: Aggressive Throttle Stab (Overshoot Validation)\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,boost_target,boost_actual,duty,wastegate_pos,overboost,regulator_psi,dome_delta,dome_target,dome_error,boost_error,outer_p,outer_i,p_term,i_term,d_term,duty_pre,duty_post,int_boost,int_torque\n");

    bool prev_use_torque_cap = g_use_torque_cap;
    float prev_boost_ceiling = g_boost_target_ceiling;
    g_use_torque_cap = false;
    g_boost_target_ceiling = MAX_BOOST_PSI;  // Allow full 7.0 PSI target

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    SimpleController_t ctrl = {0};

    float sim_time = 0.0f;
    float dt_inner = 1.0f / (float)INNER_LOOP_RATE_HZ;
    float dt_outer = 1.0f / (float)OUTER_LOOP_RATE_HZ;
    int outer_counter = 0;
    int outer_divider = INNER_LOOP_RATE_HZ / OUTER_LOOP_RATE_HZ;
    if (outer_divider < 1) outer_divider = 1;

    // Simple throttle stab: idle -> WOT for 9.5s -> idle
    // t=0.0-0.5s: idle
    // t=0.5-10.0s: WOT (longer window for RPM dynamics)
    // t=10.0-12.0s: idle (watch boost decay)
    for (int step = 0; step < 1200; step++) {
        sim_time = step * dt_inner;

        float throttle = 0.0f;
        if (sim_time >= 0.5f && sim_time < 10.0f) {
            throttle = 1.0f;  // Full throttle
        }
        PlantSim_SetThrottle(&plant, throttle);

        // Outer loop
        if (outer_counter++ >= outer_divider) {
            outer_counter = 0;
            ControllerOuter(&ctrl, plant.desired_torque_lb_ft, plant.actual_torque_lb_ft, plant.engine_rpm, dt_outer);
        }

        // Overboost recovery
        if (plant.boost_psi >= OVERBOOST_THRESHOLD_PSI && !ctrl.in_overboost_recovery) {
            ctrl.in_overboost_recovery = true;
            ctrl.boost_target_psi = 0.0f;
        }
        if (ctrl.in_overboost_recovery && plant.boost_psi < OVERBOOST_RECOVERY_PSI) {
            ctrl.in_overboost_recovery = false;
        }

        // Filter setpoint so inner loop only tracks what plant can achieve
        ctrl.boost_target_filtered = setpoint_filter(ctrl.boost_target_filtered,
                                                     ctrl.boost_target_psi,
                                                     SETPOINT_FILTER_TAU_SEC, dt_inner);

        // Inner loop - always runs, tracks filtered boost_target
        float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float duty = 0.0f;
        if (!ctrl.in_overboost_recovery) {
            duty = ControllerInner(&ctrl, plant.boost_psi, dome_delta, plant.regulator_psi,
                                   WASTEGATE_SPRING_PSI, dt_inner);
        }

        PlantSim_Step(&plant, &params, duty, dt_inner);

        dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float boost_error = ctrl.boost_target_filtered - plant.boost_psi;
        float dome_error = ctrl.dome_target_psi - dome_delta;
        fprintf(g_out, "%.3f,%.3f,%.0f,%.1f,%.1f,%.2f,%.2f,%.3f,%.3f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
               sim_time, throttle, plant.engine_rpm,
               plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
               ctrl.boost_target_psi, plant.boost_psi,
               duty, plant.wastegate_position,
               ctrl.in_overboost_recovery ? 1 : 0,
               plant.regulator_psi,
               dome_delta, ctrl.dome_target_psi, dome_error, boost_error,
               ctrl.outer_p_term, ctrl.outer_i_term,
               ctrl.last_p_term, ctrl.last_i_term, ctrl.last_d_term,
               ctrl.last_duty_pre, ctrl.last_duty_post,
               ctrl.integral_boost, ctrl.integral_torque);
    }

    g_use_torque_cap = prev_use_torque_cap;
    g_boost_target_ceiling = prev_boost_ceiling;
}

// Test scenario: steady-state cruise (should stay NA)
void test_steady_cruise(void) {
    fprintf(g_out, "# Test: Steady Cruise (Should Stay NA)\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,deficit,boost_target,boost_actual,regulator_psi,dome_delta,dome_target,dome_error,boost_error,outer_p,outer_i,p_term,i_term,d_term,duty_pre,duty_post,int_boost,int_torque,overboost\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 2000.0f);
    PlantSim_SetThrottle(&plant, 0.3f);  // Light cruise throttle

    SimpleController_t ctrl = {0};

    float sim_time = 0.0f;
    float dt_inner = 1.0f / (float)INNER_LOOP_RATE_HZ;
    float dt_outer = 1.0f / (float)OUTER_LOOP_RATE_HZ;
    int outer_counter = 0;
    int outer_divider = INNER_LOOP_RATE_HZ / OUTER_LOOP_RATE_HZ;
    if (outer_divider < 1) outer_divider = 1;

    for (int step = 0; step < 500; step++) {
        sim_time = step * dt_inner;

        // Outer loop
        if (outer_counter++ >= outer_divider) {
            outer_counter = 0;
            ControllerOuter(&ctrl, plant.desired_torque_lb_ft, plant.actual_torque_lb_ft, plant.engine_rpm, dt_outer);
        }

        // Filter setpoint so inner loop only tracks what plant can achieve
        ctrl.boost_target_filtered = setpoint_filter(ctrl.boost_target_filtered,
                                                     ctrl.boost_target_psi,
                                                     SETPOINT_FILTER_TAU_SEC, dt_inner);

        // Inner loop - always runs, tracks filtered boost_target
        float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float duty = ControllerInner(&ctrl, plant.boost_psi, dome_delta, plant.regulator_psi,
                                     WASTEGATE_SPRING_PSI, dt_inner);

        PlantSim_Step(&plant, &params, duty, dt_inner);

        float deficit = fmaxf(0.0f, plant.desired_torque_lb_ft - plant.actual_torque_lb_ft - TORQUE_DEADBAND_LB_FT);
        dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float boost_error = ctrl.boost_target_filtered - plant.boost_psi;
        float dome_error = ctrl.dome_target_psi - dome_delta;
        fprintf(g_out, "%.3f,%.3f,%.0f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n",
               sim_time, plant.throttle_position, plant.engine_rpm,
               plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
               deficit, ctrl.boost_target_psi, plant.boost_psi, plant.regulator_psi,
               dome_delta, ctrl.dome_target_psi, dome_error, boost_error,
               ctrl.outer_p_term, ctrl.outer_i_term,
               ctrl.last_p_term, ctrl.last_i_term, ctrl.last_d_term,
               ctrl.last_duty_pre, ctrl.last_duty_post,
               ctrl.integral_boost, ctrl.integral_torque,
               ctrl.in_overboost_recovery ? 1 : 0);
    }
}

// ============================================================================
// FEEDFORWARD CONTROLLER - No PID, no oscillation
// ============================================================================

// Feedforward duty slew rate (prevents transient overshoot)
// At 100Hz loop, 2.0/sec means ~0.02 per step = ~0.5s to reach 100% duty
#define FF_DUTY_SLEW_PER_SEC  2.0f
#define FF_DUTY_DEADBAND      0.02f
#define FF_DUTY_FILTER_TAU_SEC 0.15f
#define FF_BOOST_CEILING_PSI  6.7f
#define FF_BOOST_PREDICT_TAU_SEC 0.25f

// Feedforward controller step - pure open-loop
static float FeedforwardController(SimpleController_t *ctrl,
                                    float desired_torque,
                                    float actual_torque,
                                    float boost_actual,
                                    float rpm,
                                    float spring_psi,
                                    float regulator_psi,
                                    float dt_sec) {
    (void)boost_actual;
    // Step 1: Look up NA torque capability at current RPM
    ctrl->na_torque_capability = LookupNATorque(rpm);

    // Step 2: Calculate torque shortfall vs NA capability
    // (desired_torque is what ECU wants, na_torque_capability is what we can do without boost)
    ctrl->torque_shortfall = desired_torque - ctrl->na_torque_capability;

    // Step 3: Decide if boost is needed
    float duty_target = 0.0f;
    if (ctrl->torque_shortfall > FF_TORQUE_THRESHOLD_LB_FT) {
        // Boost needed - calculate how much
        ctrl->boost_required_psi = ctrl->torque_shortfall / TORQUE_PER_PSI_BOOST;

        // Clamp to safety limits (use 75% of max for margin against overshoot)
        // Plant dynamics cause actual boost to exceed commanded by ~15-20%
        float boost_limit = FF_BOOST_CEILING_PSI;
        if (ctrl->boost_required_psi > boost_limit) {
            ctrl->boost_required_psi = boost_limit;
        }

        // Convert boost target to duty cycle (pure open-loop)
        duty_target = BoostToDuty(ctrl->boost_required_psi, spring_psi, regulator_psi);
    } else {
        // NA mode - no boost needed
        ctrl->boost_required_psi = 0.0f;
    }

    ctrl->duty_trim = 0.0f;

    // Clamp target before filtering/slewing
    if (duty_target < 0.0f) duty_target = 0.0f;
    if (duty_target > 0.95f) duty_target = 0.95f;
    if (duty_target < FF_DUTY_DEADBAND) duty_target = 0.0f;

    // Low-pass filter target to soften steps
    float duty_target_filtered = lowpass_filter(ctrl->duty_commanded, duty_target,
                                                FF_DUTY_FILTER_TAU_SEC, dt_sec);

    // Apply slew rate limiting (prevents overshoot from instant duty changes)
    float max_delta = FF_DUTY_SLEW_PER_SEC * dt_sec;
    float delta = duty_target_filtered - ctrl->duty_commanded;
    if (delta > max_delta) delta = max_delta;
    if (delta < -max_delta) delta = -max_delta;
    ctrl->duty_commanded += delta;

    // Final clamp
    if (ctrl->duty_commanded < 0.0f) ctrl->duty_commanded = 0.0f;
    if (ctrl->duty_commanded > 0.95f) ctrl->duty_commanded = 0.95f;

    return ctrl->duty_commanded;
}

// Test: Feedforward controller with throttle stab
void test_feedforward_stab(void) {
    fprintf(g_out, "# Test: Feedforward Controller - Throttle Stab\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,na_capability,torque_shortfall,boost_required,boost_actual,duty,duty_trim,wastegate_pos,dome_delta\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    SimpleController_t ctrl = {0};

    float dt = 1.0f / (float)INNER_LOOP_RATE_HZ;

    // Idle, then WOT at t=0.5s, hold for 5s, then release
    for (int step = 0; step < 800; step++) {
        float sim_time = step * dt;

        float throttle = 0.0f;
        if (sim_time >= 0.5f && sim_time < 5.5f) {
            throttle = 1.0f;  // WOT
        }
        PlantSim_SetThrottle(&plant, throttle);

        // Feedforward controller @ 100Hz
        float duty = FeedforwardController(&ctrl,
                                            plant.desired_torque_lb_ft,
                                            plant.actual_torque_lb_ft,
                                            plant.boost_psi,
                                            plant.engine_rpm,
                                            WASTEGATE_SPRING_PSI,
                                            plant.regulator_psi,
                                            dt);

        // Step plant
        PlantSim_Step(&plant, &params, duty, dt);

        // Log
        float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        fprintf(g_out, "%.3f,%.3f,%.0f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.4f,%.3f,%.2f\n",
               sim_time, throttle, plant.engine_rpm,
               plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
               ctrl.na_torque_capability, ctrl.torque_shortfall,
               ctrl.boost_required_psi, plant.boost_psi,
               duty, ctrl.duty_trim, plant.wastegate_position, dome_delta);
    }
}

// Test: Feedforward with varying RPM (acceleration scenario)
void test_feedforward_accel(void) {
    fprintf(g_out, "# Test: Feedforward Controller - Acceleration with RPM Sweep\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,na_capability,torque_shortfall,boost_required,boost_actual,duty,duty_trim,wastegate_pos\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // manual RPM ramp in this test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 3000.0f);

    SimpleController_t ctrl = {0};

    float dt = 1.0f / (float)INNER_LOOP_RATE_HZ;

    // WOT acceleration: RPM ramps from 3000 to 6500 over ~4 seconds
    for (int step = 0; step < 600; step++) {
        float sim_time = step * dt;

        // Throttle: ramp to WOT over first 0.5s
        float throttle = (sim_time < 0.5f) ? (sim_time / 0.5f) : 1.0f;
        PlantSim_SetThrottle(&plant, throttle);

        // RPM: starts ramping at 0.5s when at WOT
        float rpm = 3000.0f;
        if (sim_time >= 0.5f) {
            rpm = 3000.0f + (sim_time - 0.5f) * 700.0f;  // ~700 RPM/sec
            if (rpm > 6500.0f) rpm = 6500.0f;
        }
        PlantSim_SetRPM(&plant, rpm);

        // Feedforward controller
        float duty = FeedforwardController(&ctrl,
                                            plant.desired_torque_lb_ft,
                                            plant.actual_torque_lb_ft,
                                            plant.boost_psi,
                                            plant.engine_rpm,
                                            WASTEGATE_SPRING_PSI,
                                            plant.regulator_psi,
                                            dt);

        PlantSim_Step(&plant, &params, duty, dt);

        fprintf(g_out, "%.3f,%.3f,%.0f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.4f,%.3f\n",
               sim_time, throttle, plant.engine_rpm,
               plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
               ctrl.na_torque_capability, ctrl.torque_shortfall,
               ctrl.boost_required_psi, plant.boost_psi,
               duty, ctrl.duty_trim, plant.wastegate_position);
    }
}

// Test: WOT with wastegate forced closed (baseline boost vs RPM)
void test_wot_closed_wg(void) {
    fprintf(g_out, "# Test: WOT, Wastegate Closed (Baseline Boost vs RPM)\n");
    fprintf(g_out, "rpm,boost_psi,exhaust_psi,turbo_speed,regulator_psi,dome_top,dome_bot,wg_pos\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // fixed RPM sweep in this test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);

    float dt = 1.0f / (float)INNER_LOOP_RATE_HZ;
    float duty = 1.0f;  // Force dome-top high to keep wastegate closed
    PlantSim_SetThrottle(&plant, 1.0f);

    for (int rpm = 1500; rpm <= 7000; rpm += 250) {
        PlantSim_SetRPM(&plant, (float)rpm);

        // Settle for ~2s at each RPM
        for (int step = 0; step < 200; step++) {
            PlantSim_Step(&plant, &params, duty, dt);
        }

        fprintf(g_out, "%d,%.2f,%.2f,%.0f,%.2f,%.2f,%.2f,%.3f\n",
                rpm, plant.boost_psi, plant.exhaust_psi, plant.turbo_speed_rpm,
                plant.regulator_psi, plant.dome_top_psi, plant.dome_bot_psi,
                plant.wastegate_position);
    }
}

// Test: Throttle stab with overcap torque request (edge case)
void test_torque_overcap(void) {
    fprintf(g_out, "# Test: Torque Overcap (Throttle Stab + Over-Request)\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,torque_target,na_capability,shortfall,boost_target,boost_actual,outer_p,outer_i,int_torque,overboost\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    SimpleController_t ctrl = {0};

    float sim_time = 0.0f;
    float dt_inner = 1.0f / (float)INNER_LOOP_RATE_HZ;
    float dt_outer = 1.0f / (float)OUTER_LOOP_RATE_HZ;
    int outer_counter = 0;
    int outer_divider = INNER_LOOP_RATE_HZ / OUTER_LOOP_RATE_HZ;
    if (outer_divider < 1) outer_divider = 1;

    float base_max_desired = params.max_desired_torque_lb_ft;

    for (int step = 0; step < 1200; step++) {
        sim_time = step * dt_inner;

        float throttle = 0.0f;
        if (sim_time >= 1.0f && sim_time < 10.0f) {
            throttle = 1.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        // Over-request torque during stab window
        if (sim_time >= 1.0f && sim_time < 10.0f) {
            params.max_desired_torque_lb_ft = base_max_desired * 1.3f;
        } else {
            params.max_desired_torque_lb_ft = base_max_desired;
        }

        if (outer_counter++ >= outer_divider) {
            outer_counter = 0;
            ControllerOuter(&ctrl, plant.desired_torque_lb_ft, plant.actual_torque_lb_ft, plant.engine_rpm, dt_outer);
        }

        if (plant.boost_psi >= OVERBOOST_THRESHOLD_PSI && !ctrl.in_overboost_recovery) {
            ctrl.in_overboost_recovery = true;
            ctrl.boost_target_psi = MAX_BOOST_PSI * 0.6f;
        }
        if (ctrl.in_overboost_recovery && plant.boost_psi < OVERBOOST_RECOVERY_PSI) {
            ctrl.in_overboost_recovery = false;
        }

        ctrl.boost_target_filtered = setpoint_filter(ctrl.boost_target_filtered,
                                                     ctrl.boost_target_psi,
                                                     SETPOINT_FILTER_TAU_SEC, dt_inner);

        float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
        float duty = 0.0f;
        if (!ctrl.in_overboost_recovery) {
            duty = ControllerInner(&ctrl, plant.boost_psi, dome_delta, plant.regulator_psi,
                                   WASTEGATE_SPRING_PSI, dt_inner);
        }

        PlantSim_Step(&plant, &params, duty, dt_inner);

        float torque_target = plant.desired_torque_lb_ft;
        float cap = LookupTorqueCap((uint16_t)plant.engine_rpm);
        if (cap > 0.0f && torque_target > cap) torque_target = cap;
        float na_cap = LookupNATorque(plant.engine_rpm);
        float shortfall = torque_target - na_cap;

        fprintf(g_out, "%.3f,%.3f,%.0f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.3f,%.3f,%d\n",
                sim_time, plant.throttle_position, plant.engine_rpm,
                plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
                torque_target, na_cap, shortfall,
                ctrl.boost_target_psi, plant.boost_psi,
                ctrl.outer_p_term, ctrl.outer_i_term, ctrl.integral_torque,
                ctrl.in_overboost_recovery ? 1 : 0);
    }

    params.max_desired_torque_lb_ft = base_max_desired;
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    // Run test scenarios (write to separate CSV files)
    g_out = fopen("out/sim_gradual.csv", "w");
    if (g_out) {
        test_gradual_throttle();
        fclose(g_out);
    }

    g_out = fopen("out/sim_stab.csv", "w");
    if (g_out) {
        test_throttle_stab();
        fclose(g_out);
    }

    g_out = fopen("out/sim_cruise.csv", "w");
    if (g_out) {
        test_steady_cruise();
        fclose(g_out);
    }

    // New feedforward tests
    g_out = fopen("out/sim_ff_stab.csv", "w");
    if (g_out) {
        test_feedforward_stab();
        fclose(g_out);
    }

    g_out = fopen("out/sim_ff_accel.csv", "w");
    if (g_out) {
        test_feedforward_accel();
        fclose(g_out);
    }

    g_out = fopen("out/sim_overcap.csv", "w");
    if (g_out) {
        test_torque_overcap();
        fclose(g_out);
    }

    g_out = fopen("out/sim_wot_closed.csv", "w");
    if (g_out) {
        test_wot_closed_wg();
        fclose(g_out);
    }

    fprintf(stderr, "\n=== SIMULATION COMPLETE ===\n");
    fprintf(stderr, "Review out/sim_*.csv to validate:\n");
    fprintf(stderr, "1. Stability: No oscillation, smooth convergence\n");
    fprintf(stderr, "2. Torque-following: Stays NA when deficit < 10 lb-ft\n");
    fprintf(stderr, "3. Safety: Never exceeds 7.0 PSI (overboost recovery works)\n");
    fprintf(stderr, "4. Transient response: Reasonable overshoot (<15%%), settles within 1-2s\n");

    return 0;
}
