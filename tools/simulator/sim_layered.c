/**
 * SpoolTool - Layered Controller Simulator
 *
 * Demonstrates a safety-first architecture:
 *   Layer 1: Hard limits (cannot oscillate, protects car)
 *   Layer 2: Feedforward with slow learning (can't oscillate, does the work)
 *   Layer 3: Small bounded PI (optional, bounded so even if it oscillates, limited impact)
 *
 * Compile: gcc -o sim_layered sim_layered.c plant_simulator.c -lm -I../../include
 * Run: ./sim_layered
 */

#include "plant_simulator.h"
#include "config_common.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

// ============================================================================
// LAYER 1: HARD LIMITS (Safety - Cannot Be Overridden)
// ============================================================================

#define HARD_LIMIT_BOOST_PSI        9.0f    // Dump boost immediately above this
#define HARD_LIMIT_DUTY_MAX         0.60f   // Never exceed this duty (physics: ~7 PSI)
#define HARD_LIMIT_DUTY_MIN         0.0f    // Wastegate full open
#define HARD_LIMIT_DUTY_SLEW_UP     2.0f    // Max duty increase per second
#define HARD_LIMIT_DUTY_SLEW_DOWN   10.0f   // Max duty decrease per second (fast dump)
#define HARD_LIMIT_RECOVERY_PSI     3.5f    // Resume control below this after overboost

typedef struct {
    bool in_overboost;
    float prev_duty;
} HardLimits_t;

// Apply hard limits - this is the last line of defense
static float ApplyHardLimits(HardLimits_t *limits, float duty_requested,
                              float boost_actual, float dt_sec) {
    float duty = duty_requested;

    // 1. Overboost protection - immediate dump
    if (boost_actual >= HARD_LIMIT_BOOST_PSI) {
        limits->in_overboost = true;
    }
    if (limits->in_overboost) {
        if (boost_actual < HARD_LIMIT_RECOVERY_PSI) {
            limits->in_overboost = false;
        } else {
            duty = 0.0f;  // Force wastegate open
            limits->prev_duty = duty;
            return duty;
        }
    }

    // 2. Absolute duty clamp
    if (duty > HARD_LIMIT_DUTY_MAX) duty = HARD_LIMIT_DUTY_MAX;
    if (duty < HARD_LIMIT_DUTY_MIN) duty = HARD_LIMIT_DUTY_MIN;

    // 3. Slew rate limiting (asymmetric: fast down, slow up)
    float delta = duty - limits->prev_duty;
    float max_up = HARD_LIMIT_DUTY_SLEW_UP * dt_sec;
    float max_down = HARD_LIMIT_DUTY_SLEW_DOWN * dt_sec;

    if (delta > max_up) {
        duty = limits->prev_duty + max_up;
    } else if (delta < -max_down) {
        duty = limits->prev_duty - max_down;
    }

    limits->prev_duty = duty;
    return duty;
}

// ============================================================================
// LAYER 2: FEEDFORWARD WITH SLOW LEARNING
// ============================================================================

#define FF_INITIAL_DERATING         0.70f   // Start 30% conservative (expect over-boost)
#define FF_LEARN_TAU_SEC            2.0f    // 2-second learning time constant (faster convergence)
#define FF_LEARN_TRIM_MAX           0.4f    // Max correction: ±40% of base
#define FF_STEADY_STATE_THRESHOLD   0.1f    // Boost rate of change threshold (PSI/sec)
#define FF_STEADY_STATE_TIME_SEC    0.5f    // Must be stable for 500ms to learn

typedef struct {
    float duty_scale;           // Learned multiplier (starts at FF_INITIAL_DERATING)
    float boost_history[10];    // Ring buffer for steady-state detection
    int history_idx;
    float steady_state_timer;
    bool is_steady_state;

    // For logging
    float last_duty_base;
    float last_duty_scaled;
    float last_boost_error;
} Feedforward_t;

// NA torque lookup (from config)
static const float g_na_torque[NA_TORQUE_TABLE_SIZE] = { NA_TORQUE_TABLE_VALUES };

static float LookupNATorque(float rpm) {
    if (rpm < NA_TORQUE_RPM_MIN) rpm = NA_TORQUE_RPM_MIN;
    if (rpm > NA_TORQUE_RPM_MAX) rpm = NA_TORQUE_RPM_MAX;

    float idx = (rpm - NA_TORQUE_RPM_MIN) / NA_TORQUE_RPM_STEP;
    int i = (int)idx;
    float frac = idx - i;

    if (i >= NA_TORQUE_TABLE_SIZE - 1) return g_na_torque[NA_TORQUE_TABLE_SIZE - 1];
    return g_na_torque[i] + frac * (g_na_torque[i + 1] - g_na_torque[i]);
}

// Physics-based duty calculation
static float BoostToDutyBase(float boost_target, float spring_psi, float regulator_psi) {
    if (regulator_psi < 1.0f) regulator_psi = 1.0f;
    float duty = (boost_target - spring_psi + regulator_psi) / (2.0f * regulator_psi);
    return duty;
}

// Initialize feedforward state
static void Feedforward_Init(Feedforward_t *ff) {
    memset(ff, 0, sizeof(Feedforward_t));
    ff->duty_scale = FF_INITIAL_DERATING;
}

// Detect if we're at steady state (boost not changing much)
static void Feedforward_UpdateSteadyState(Feedforward_t *ff, float boost_actual, float dt_sec) {
    // Store in ring buffer
    ff->boost_history[ff->history_idx] = boost_actual;
    ff->history_idx = (ff->history_idx + 1) % 10;

    // Calculate rate of change over buffer
    float min_boost = boost_actual, max_boost = boost_actual;
    for (int i = 0; i < 10; i++) {
        if (ff->boost_history[i] < min_boost) min_boost = ff->boost_history[i];
        if (ff->boost_history[i] > max_boost) max_boost = ff->boost_history[i];
    }
    float range = max_boost - min_boost;

    // Steady state if range is small
    if (range < FF_STEADY_STATE_THRESHOLD) {
        ff->steady_state_timer += dt_sec;
        if (ff->steady_state_timer >= FF_STEADY_STATE_TIME_SEC) {
            ff->is_steady_state = true;
        }
    } else {
        ff->steady_state_timer = 0.0f;
        ff->is_steady_state = false;
    }
}

// Slow learning - only updates when at steady state
static void Feedforward_Learn(Feedforward_t *ff, float boost_target, float boost_actual, float dt_sec) {
    if (!ff->is_steady_state) return;
    if (boost_target < 0.5f) return;  // Don't learn at near-zero targets

    // Error: positive means we're under-boosting (need more duty)
    float error = boost_target - boost_actual;
    ff->last_boost_error = error;

    // Proportional correction to duty_scale
    // If error is +1 PSI and target is 6 PSI, we're ~17% short, need ~17% more duty
    float relative_error = error / boost_target;

    // Slow exponential filter toward correction
    float alpha = 1.0f - expf(-dt_sec / FF_LEARN_TAU_SEC);
    ff->duty_scale += alpha * relative_error;

    // Clamp to sane range
    if (ff->duty_scale > 1.0f + FF_LEARN_TRIM_MAX) {
        ff->duty_scale = 1.0f + FF_LEARN_TRIM_MAX;
    }
    if (ff->duty_scale < 1.0f - FF_LEARN_TRIM_MAX) {
        ff->duty_scale = 1.0f - FF_LEARN_TRIM_MAX;
    }
}

// Calculate feedforward duty
static float Feedforward_Calculate(Feedforward_t *ff, float desired_torque, float rpm,
                                    float spring_psi, float regulator_psi,
                                    float boost_actual, float dt_sec) {
    // Step 1: Calculate torque shortfall vs NA capability
    float na_capability = LookupNATorque(rpm);
    float shortfall = desired_torque - na_capability;

    // Step 2: If no shortfall (or within deadband), no boost needed
    if (shortfall < TORQUE_DEADBAND_LB_FT) {
        ff->last_duty_base = 0.0f;
        ff->last_duty_scaled = 0.0f;
        return 0.0f;
    }

    // Step 3: Convert torque shortfall to boost needed
    float boost_needed = (shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI_BOOST;

    // Step 4: Cap boost target
    if (boost_needed > MAX_BOOST_PSI) boost_needed = MAX_BOOST_PSI;

    // Step 5: Physics model for base duty
    float duty_base = BoostToDutyBase(boost_needed, spring_psi, regulator_psi);
    ff->last_duty_base = duty_base;

    // Step 6: Apply learned scale factor
    float duty_scaled = duty_base * ff->duty_scale;
    ff->last_duty_scaled = duty_scaled;

    // Step 7: Update steady-state detection and learning
    Feedforward_UpdateSteadyState(ff, boost_actual, dt_sec);
    Feedforward_Learn(ff, boost_needed, boost_actual, dt_sec);

    return duty_scaled;
}

// ============================================================================
// LAYER 3: SMALL BOUNDED PI (Optional Polish)
// ============================================================================

#define PI_KP                       0.02f   // Very small - just polish
#define PI_KI                       0.01f   // Very small integral
#define PI_OUTPUT_MAX_PSI           1.0f    // Bounded to ±1 PSI correction
#define PI_ENABLE_THRESHOLD_PSI     0.5f    // Only engage when boost > 0.5 PSI

typedef struct {
    float integral;
    float last_output_psi;
    bool enabled;
} SmallPI_t;

static void SmallPI_Init(SmallPI_t *pi) {
    memset(pi, 0, sizeof(SmallPI_t));
}

static float SmallPI_Update(SmallPI_t *pi, float boost_target, float boost_actual, float dt_sec) {
    // Only engage when we're actively boosting
    if (boost_target < PI_ENABLE_THRESHOLD_PSI || boost_actual < PI_ENABLE_THRESHOLD_PSI * 0.5f) {
        pi->integral = 0.0f;
        pi->last_output_psi = 0.0f;
        pi->enabled = false;
        return 0.0f;
    }
    pi->enabled = true;

    float error = boost_target - boost_actual;

    // Proportional
    float p_term = PI_KP * error;

    // Integral with anti-windup
    pi->integral += error * dt_sec;
    float i_term = PI_KI * pi->integral;

    // Combine
    float output_psi = p_term + i_term;

    // Bound output (this is the key safety feature)
    if (output_psi > PI_OUTPUT_MAX_PSI) {
        output_psi = PI_OUTPUT_MAX_PSI;
        // Anti-windup: back-calculate integral
        pi->integral = (output_psi - p_term) / PI_KI;
    }
    if (output_psi < -PI_OUTPUT_MAX_PSI) {
        output_psi = -PI_OUTPUT_MAX_PSI;
        pi->integral = (output_psi - p_term) / PI_KI;
    }

    pi->last_output_psi = output_psi;
    return output_psi;
}

// Convert PI output (PSI adjustment) to duty adjustment
static float PsiToDutyDelta(float psi_delta, float regulator_psi) {
    // From physics: d(duty)/d(boost) = 1 / (2 * regulator)
    if (regulator_psi < 1.0f) regulator_psi = 1.0f;
    return psi_delta / (2.0f * regulator_psi);
}

// ============================================================================
// COMPLETE LAYERED CONTROLLER
// ============================================================================

typedef struct {
    HardLimits_t hard_limits;
    Feedforward_t feedforward;
    SmallPI_t small_pi;
    bool use_pi;  // Toggle for testing with/without PI layer
} LayeredController_t;

static void LayeredController_Init(LayeredController_t *ctrl, bool use_pi) {
    memset(ctrl, 0, sizeof(LayeredController_t));
    Feedforward_Init(&ctrl->feedforward);
    SmallPI_Init(&ctrl->small_pi);
    ctrl->use_pi = use_pi;
}

static float LayeredController_Update(LayeredController_t *ctrl,
                                       float desired_torque,
                                       float rpm,
                                       float boost_actual,
                                       float regulator_psi,
                                       float dt_sec) {
    const float spring_psi = WASTEGATE_SPRING_PSI;

    // Layer 2: Feedforward (does 95% of the work)
    float duty_ff = Feedforward_Calculate(&ctrl->feedforward, desired_torque, rpm,
                                           spring_psi, regulator_psi, boost_actual, dt_sec);

    // Calculate what boost we're targeting (for PI layer)
    float na_cap = LookupNATorque(rpm);
    float shortfall = desired_torque - na_cap;
    float boost_target = 0.0f;
    if (shortfall > TORQUE_DEADBAND_LB_FT) {
        boost_target = (shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI_BOOST;
        if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;
    }

    // Layer 3: Small bounded PI (optional polish)
    float duty_pi = 0.0f;
    if (ctrl->use_pi) {
        float pi_psi = SmallPI_Update(&ctrl->small_pi, boost_target, boost_actual, dt_sec);
        duty_pi = PsiToDutyDelta(pi_psi, regulator_psi);
    }

    // Combine
    float duty_total = duty_ff + duty_pi;

    // Layer 1: Hard limits (final safety gate)
    float duty_final = ApplyHardLimits(&ctrl->hard_limits, duty_total, boost_actual, dt_sec);

    return duty_final;
}

// ============================================================================
// TEST SCENARIOS
// ============================================================================

static FILE *g_out = NULL;

// Test 1: Feedforward only - watch learning converge
void test_ff_learning(void) {
    fprintf(g_out, "# Test: Feedforward with Slow Learning (No PI)\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,boost_target,boost_actual,");
    fprintf(g_out, "duty_base,duty_scale,duty_scaled,duty_final,");
    fprintf(g_out, "is_steady,learn_error,overboost\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    LayeredController_t ctrl;
    LayeredController_Init(&ctrl, false);  // No PI

    float dt = 0.01f;  // 100 Hz

    // Run for 15 seconds: idle -> WOT -> idle -> WOT
    // This lets us see learning across multiple events
    for (int step = 0; step < 1500; step++) {
        float t = step * dt;

        // Throttle pattern: WOT from 1-5s, idle 5-7s, WOT from 7-12s, idle after
        float throttle = 0.0f;
        if ((t >= 1.0f && t < 5.0f) || (t >= 7.0f && t < 12.0f)) {
            throttle = 1.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        // Controller update
        float duty = LayeredController_Update(&ctrl, plant.desired_torque_lb_ft, plant.engine_rpm,
                                               plant.boost_psi, plant.regulator_psi, dt);

        // Plant update
        PlantSim_Step(&plant, &params, duty, dt);

        // Calculate boost target for logging
        float na_cap = LookupNATorque(plant.engine_rpm);
        float shortfall = plant.desired_torque_lb_ft - na_cap;
        float boost_target = 0.0f;
        if (shortfall > TORQUE_DEADBAND_LB_FT) {
            boost_target = (shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI_BOOST;
            if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;
        }

        // Log every step
        fprintf(g_out, "%.3f,%.2f,%.0f,%.1f,%.1f,%.2f,%.2f,",
                t, throttle, plant.engine_rpm,
                plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
                boost_target, plant.boost_psi);
        fprintf(g_out, "%.3f,%.3f,%.3f,%.3f,",
                ctrl.feedforward.last_duty_base,
                ctrl.feedforward.duty_scale,
                ctrl.feedforward.last_duty_scaled,
                duty);
        fprintf(g_out, "%d,%.3f,%d\n",
                ctrl.feedforward.is_steady_state ? 1 : 0,
                ctrl.feedforward.last_boost_error,
                ctrl.hard_limits.in_overboost ? 1 : 0);
    }
}

// Test 2: With small PI for comparison
void test_ff_with_pi(void) {
    fprintf(g_out, "# Test: Feedforward + Small Bounded PI\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,boost_target,boost_actual,");
    fprintf(g_out, "duty_ff,duty_scale,pi_output,duty_final,");
    fprintf(g_out, "is_steady,pi_enabled,overboost\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    LayeredController_t ctrl;
    LayeredController_Init(&ctrl, true);  // With PI

    float dt = 0.01f;

    for (int step = 0; step < 1500; step++) {
        float t = step * dt;

        float throttle = 0.0f;
        if ((t >= 1.0f && t < 5.0f) || (t >= 7.0f && t < 12.0f)) {
            throttle = 1.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        float duty = LayeredController_Update(&ctrl, plant.desired_torque_lb_ft, plant.engine_rpm,
                                               plant.boost_psi, plant.regulator_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        float na_cap = LookupNATorque(plant.engine_rpm);
        float shortfall = plant.desired_torque_lb_ft - na_cap;
        float boost_target = 0.0f;
        if (shortfall > TORQUE_DEADBAND_LB_FT) {
            boost_target = (shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI_BOOST;
            if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;
        }

        fprintf(g_out, "%.3f,%.2f,%.0f,%.1f,%.1f,%.2f,%.2f,",
                t, throttle, plant.engine_rpm,
                plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
                boost_target, plant.boost_psi);
        fprintf(g_out, "%.3f,%.3f,%.3f,%.3f,",
                ctrl.feedforward.last_duty_scaled,
                ctrl.feedforward.duty_scale,
                ctrl.small_pi.last_output_psi,
                duty);
        fprintf(g_out, "%d,%d,%d\n",
                ctrl.feedforward.is_steady_state ? 1 : 0,
                ctrl.small_pi.enabled ? 1 : 0,
                ctrl.hard_limits.in_overboost ? 1 : 0);
    }
}

// Test 3: Deliberate overboost to show hard limits working
void test_hard_limits(void) {
    fprintf(g_out, "# Test: Hard Limits Protection (Deliberate Overboost)\n");
    fprintf(g_out, "time,throttle,boost_actual,duty_requested,duty_final,in_overboost,wastegate_pos\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 5000.0f);  // Higher RPM = more boost capability

    HardLimits_t limits = {0};

    float dt = 0.01f;

    for (int step = 0; step < 800; step++) {
        float t = step * dt;

        // Full throttle the whole time
        PlantSim_SetThrottle(&plant, 1.0f);

        // Deliberately request too much duty (simulating a broken controller)
        float duty_requested = 0.0f;
        if (t >= 0.5f) {
            duty_requested = 0.90f;  // Way too high - would cause massive overboost
        }

        // Hard limits protect us
        float duty_final = ApplyHardLimits(&limits, duty_requested, plant.boost_psi, dt);

        PlantSim_Step(&plant, &params, duty_final, dt);

        fprintf(g_out, "%.3f,%.2f,%.2f,%.3f,%.3f,%d,%.3f\n",
                t, plant.throttle_position, plant.boost_psi,
                duty_requested, duty_final,
                limits.in_overboost ? 1 : 0,
                plant.wastegate_position);
    }
}

// Test 4: RPM sweep to show learning adapts
void test_rpm_sweep(void) {
    fprintf(g_out, "# Test: RPM Sweep with Learning\n");
    fprintf(g_out, "time,rpm,boost_target,boost_actual,duty_scale,boost_error,is_steady\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);

    LayeredController_t ctrl;
    LayeredController_Init(&ctrl, false);  // FF only

    float dt = 0.01f;

    // WOT with RPM ramp from 3000 to 6500 over 6 seconds
    for (int step = 0; step < 800; step++) {
        float t = step * dt;

        PlantSim_SetThrottle(&plant, 1.0f);

        // RPM ramp
        float rpm = 3000.0f;
        if (t >= 1.0f && t < 7.0f) {
            rpm = 3000.0f + (t - 1.0f) * 583.0f;  // ~3500 RPM over 6 sec
        } else if (t >= 7.0f) {
            rpm = 6500.0f;
        }
        PlantSim_SetRPM(&plant, rpm);

        float duty = LayeredController_Update(&ctrl, plant.desired_torque_lb_ft, plant.engine_rpm,
                                               plant.boost_psi, plant.regulator_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        float na_cap = LookupNATorque(plant.engine_rpm);
        float shortfall = plant.desired_torque_lb_ft - na_cap;
        float boost_target = 0.0f;
        if (shortfall > TORQUE_DEADBAND_LB_FT) {
            boost_target = (shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI_BOOST;
            if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;
        }

        fprintf(g_out, "%.3f,%.0f,%.2f,%.2f,%.3f,%.3f,%d\n",
                t, plant.engine_rpm,
                boost_target, plant.boost_psi,
                ctrl.feedforward.duty_scale,
                ctrl.feedforward.last_boost_error,
                ctrl.feedforward.is_steady_state ? 1 : 0);
    }
}

// Test 5: Compare first WOT vs second WOT (learning should help)
void test_learning_improvement(void) {
    fprintf(g_out, "# Test: Learning Improvement - First vs Second WOT\n");
    fprintf(g_out, "time,throttle,boost_target,boost_actual,duty_scale,boost_error\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4500.0f);

    LayeredController_t ctrl;
    LayeredController_Init(&ctrl, false);

    float dt = 0.01f;

    // Pattern: WOT 2-5s, idle 5-8s, WOT 8-11s
    // Second WOT should track better due to learning
    for (int step = 0; step < 1300; step++) {
        float t = step * dt;

        float throttle = 0.0f;
        if ((t >= 2.0f && t < 5.0f) || (t >= 8.0f && t < 11.0f)) {
            throttle = 1.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        float duty = LayeredController_Update(&ctrl, plant.desired_torque_lb_ft, plant.engine_rpm,
                                               plant.boost_psi, plant.regulator_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        float na_cap = LookupNATorque(plant.engine_rpm);
        float shortfall = plant.desired_torque_lb_ft - na_cap;
        float boost_target = 0.0f;
        if (shortfall > TORQUE_DEADBAND_LB_FT) {
            boost_target = (shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI_BOOST;
            if (boost_target > MAX_BOOST_PSI) boost_target = MAX_BOOST_PSI;
        }

        fprintf(g_out, "%.3f,%.2f,%.2f,%.2f,%.3f,%.3f\n",
                t, throttle,
                boost_target, plant.boost_psi,
                ctrl.feedforward.duty_scale,
                boost_target - plant.boost_psi);
    }
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    printf("Running layered controller simulations...\n\n");

    g_out = fopen("out/layered_ff_learning.csv", "w");
    if (g_out) {
        test_ff_learning();
        fclose(g_out);
        printf("  wrote out/layered_ff_learning.csv\n");
    }

    g_out = fopen("out/layered_ff_with_pi.csv", "w");
    if (g_out) {
        test_ff_with_pi();
        fclose(g_out);
        printf("  wrote out/layered_ff_with_pi.csv\n");
    }

    g_out = fopen("out/layered_hard_limits.csv", "w");
    if (g_out) {
        test_hard_limits();
        fclose(g_out);
        printf("  wrote out/layered_hard_limits.csv\n");
    }

    g_out = fopen("out/layered_rpm_sweep.csv", "w");
    if (g_out) {
        test_rpm_sweep();
        fclose(g_out);
        printf("  wrote out/layered_rpm_sweep.csv\n");
    }

    g_out = fopen("out/layered_learning_improvement.csv", "w");
    if (g_out) {
        test_learning_improvement();
        fclose(g_out);
        printf("  wrote out/layered_learning_improvement.csv\n");
    }

    printf("\n=== LAYERED CONTROLLER TESTS COMPLETE ===\n");
    printf("\nKey things to check in the output:\n");
    printf("1. layered_ff_learning.csv: duty_scale should increase from 0.85 toward ~1.0\n");
    printf("2. layered_hard_limits.csv: boost should never exceed 9 PSI despite 90%% duty request\n");
    printf("3. layered_learning_improvement.csv: second WOT should track better than first\n");

    return 0;
}
