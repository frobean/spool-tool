/**
 * SpoolTool - Ceiling Controller Simulator
 *
 * A truly conservative controller that treats boost target as a CEILING,
 * not a setpoint to chase. Cannot overshoot even on first WOT.
 *
 * Core principle: Only increase duty when it's SAFE to do so.
 * - Start at 0% duty
 * - Only ramp up if boost is well below target
 * - Back off immediately if approaching target
 * - Never trust feedforward more than actual sensor
 *
 * Compile: gcc -o sim_ceiling sim_ceiling.c plant_simulator.c -lm -I../../include
 * Run: ./sim_ceiling
 */

#include "plant_simulator.h"
#include "config_common.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

// ============================================================================
// CEILING CONTROLLER PARAMETERS
// ============================================================================

// Safety margins
#define BOOST_CEILING_PSI           7.0f    // Never exceed this
#define BOOST_BACKOFF_MARGIN_PSI    1.0f    // Start backing off this far below ceiling
#define BOOST_HOLD_MARGIN_PSI       0.3f    // Hold steady within this band of target

// Duty rate limits (per second)
#define DUTY_RAMP_UP_RATE           0.5f    // Slow increase: 0% to 50% in 1 second
#define DUTY_RAMP_DOWN_RATE         5.0f    // Fast decrease: 50% to 0% in 0.1 second
#define DUTY_BACKOFF_RATE           2.0f    // Medium decrease when approaching ceiling

// Boost rate monitoring
#define BOOST_RISE_RATE_LIMIT       3.0f    // PSI/sec - if rising faster, stop increasing
#define BOOST_RISE_RATE_FAST        5.0f    // PSI/sec - if rising this fast, actively back off

// Absolute limits
#define DUTY_ABSOLUTE_MAX           0.65f   // Never exceed this duty
#define DUTY_ABSOLUTE_MIN           0.0f    // Wastegate fully open

// Torque-to-boost conversion (must match plant's torque_per_psi_boost)
#define TORQUE_PER_PSI              37.0f

// ============================================================================
// CONTROLLER STATE
// ============================================================================

typedef struct {
    float duty;                     // Current duty output
    float boost_target;             // Current ceiling target
    float prev_boost;               // For rate calculation
    float boost_rate;               // PSI/sec

    // State machine
    enum {
        STATE_IDLE,                 // No boost requested
        STATE_RAMPING,              // Increasing duty toward target
        STATE_HOLDING,              // At target, maintaining
        STATE_BACKING_OFF,          // Reducing duty (approaching ceiling)
        STATE_EMERGENCY             // Rapid dump (exceeded ceiling)
    } state;

    // Diagnostics
    float time_in_state;
    int state_changes;
} CeilingController_t;

// ============================================================================
// NA TORQUE LOOKUP
// ============================================================================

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

// ============================================================================
// CEILING CONTROLLER
// ============================================================================

static void CeilingController_Init(CeilingController_t *ctrl) {
    memset(ctrl, 0, sizeof(CeilingController_t));
    ctrl->state = STATE_IDLE;
    ctrl->duty = 0.0f;
}

static const char* StateToString(int state) {
    switch (state) {
        case STATE_IDLE: return "IDLE";
        case STATE_RAMPING: return "RAMP";
        case STATE_HOLDING: return "HOLD";
        case STATE_BACKING_OFF: return "BACK";
        case STATE_EMERGENCY: return "EMRG";
        default: return "????";
    }
}

static float CeilingController_Update(CeilingController_t *ctrl,
                                       float desired_torque,
                                       float rpm,
                                       float boost_actual,
                                       float dt_sec) {
    // Calculate boost rate
    ctrl->boost_rate = (boost_actual - ctrl->prev_boost) / dt_sec;
    ctrl->prev_boost = boost_actual;

    // Determine boost target from torque request
    float na_capability = LookupNATorque(rpm);
    float torque_shortfall = desired_torque - na_capability;

    if (torque_shortfall < TORQUE_DEADBAND_LB_FT) {
        // No boost needed
        ctrl->boost_target = 0.0f;
    } else {
        // Calculate boost needed, cap at ceiling
        ctrl->boost_target = (torque_shortfall - TORQUE_DEADBAND_LB_FT) / TORQUE_PER_PSI;
        if (ctrl->boost_target > BOOST_CEILING_PSI) {
            ctrl->boost_target = BOOST_CEILING_PSI;
        }
    }

    // Calculate margins
    float headroom = ctrl->boost_target - boost_actual;  // Positive = below target
    float ceiling_headroom = BOOST_CEILING_PSI - boost_actual;

    // State machine
    int prev_state = ctrl->state;
    float duty_delta = 0.0f;

    // Emergency check first (overrides everything)
    if (boost_actual >= BOOST_CEILING_PSI || ceiling_headroom < 0.0f) {
        ctrl->state = STATE_EMERGENCY;
    }

    switch (ctrl->state) {
        case STATE_IDLE:
            // Transition to ramping if boost is needed
            if (ctrl->boost_target > 0.5f && headroom > BOOST_BACKOFF_MARGIN_PSI) {
                ctrl->state = STATE_RAMPING;
            }
            // Ensure duty stays at 0 in idle
            duty_delta = -DUTY_RAMP_DOWN_RATE * dt_sec;
            break;

        case STATE_RAMPING:
            // Check if we should stop ramping
            if (ctrl->boost_target < 0.5f) {
                // Target removed
                ctrl->state = STATE_IDLE;
            } else if (headroom < BOOST_HOLD_MARGIN_PSI) {
                // Reached target
                ctrl->state = STATE_HOLDING;
            } else if (headroom < BOOST_BACKOFF_MARGIN_PSI) {
                // Approaching target, slow down
                ctrl->state = STATE_BACKING_OFF;
            } else if (ctrl->boost_rate > BOOST_RISE_RATE_FAST) {
                // Rising too fast, back off
                ctrl->state = STATE_BACKING_OFF;
            } else if (ctrl->boost_rate > BOOST_RISE_RATE_LIMIT) {
                // Rising fast, hold steady (don't increase)
                duty_delta = 0.0f;
            } else {
                // Safe to increase
                duty_delta = DUTY_RAMP_UP_RATE * dt_sec;
            }
            break;

        case STATE_HOLDING:
            // Maintain current duty, make small adjustments
            if (ctrl->boost_target < 0.5f) {
                ctrl->state = STATE_IDLE;
            } else if (headroom < -BOOST_HOLD_MARGIN_PSI) {
                // Above target, back off
                ctrl->state = STATE_BACKING_OFF;
            } else if (headroom > BOOST_BACKOFF_MARGIN_PSI) {
                // Dropped well below target, resume ramping
                ctrl->state = STATE_RAMPING;
            } else if (headroom < 0) {
                // Slightly above target, small decrease
                duty_delta = -DUTY_BACKOFF_RATE * 0.5f * dt_sec;
            } else if (headroom > BOOST_HOLD_MARGIN_PSI) {
                // Below target, small increase
                duty_delta = DUTY_RAMP_UP_RATE * 0.5f * dt_sec;
            }
            // else: within hold margin, no change
            break;

        case STATE_BACKING_OFF:
            // Reduce duty until we have headroom
            if (ctrl->boost_target < 0.5f) {
                ctrl->state = STATE_IDLE;
            } else if (headroom > BOOST_BACKOFF_MARGIN_PSI && ctrl->boost_rate < BOOST_RISE_RATE_LIMIT) {
                // Have headroom again, resume ramping
                ctrl->state = STATE_RAMPING;
            } else if (headroom > BOOST_HOLD_MARGIN_PSI && ctrl->boost_rate < BOOST_RISE_RATE_LIMIT * 0.5f) {
                // Close to target and rate is low, try holding
                ctrl->state = STATE_HOLDING;
            }
            // Always decrease duty in backoff
            duty_delta = -DUTY_BACKOFF_RATE * dt_sec;
            break;

        case STATE_EMERGENCY:
            // Maximum dump rate
            duty_delta = -DUTY_RAMP_DOWN_RATE * dt_sec;
            // Only exit emergency when well below ceiling
            if (boost_actual < BOOST_CEILING_PSI - BOOST_BACKOFF_MARGIN_PSI) {
                if (ctrl->boost_target > 0.5f) {
                    ctrl->state = STATE_RAMPING;
                } else {
                    ctrl->state = STATE_IDLE;
                }
            }
            break;
    }

    // Track state changes
    if (ctrl->state != prev_state) {
        ctrl->state_changes++;
        ctrl->time_in_state = 0.0f;
    } else {
        ctrl->time_in_state += dt_sec;
    }

    // Apply duty change
    ctrl->duty += duty_delta;

    // Absolute clamps
    if (ctrl->duty > DUTY_ABSOLUTE_MAX) ctrl->duty = DUTY_ABSOLUTE_MAX;
    if (ctrl->duty < DUTY_ABSOLUTE_MIN) ctrl->duty = DUTY_ABSOLUTE_MIN;

    return ctrl->duty;
}

// ============================================================================
// TEST SCENARIOS
// ============================================================================

static FILE *g_out = NULL;

// Test 1: First WOT ever - should NOT overshoot
void test_first_wot(void) {
    fprintf(g_out, "# Test: First WOT Ever (Must Not Overshoot)\n");
    fprintf(g_out, "time,throttle,rpm,desired_torque,actual_torque,boost_target,boost_actual,duty,state,boost_rate,headroom\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // Fixed RPM test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    CeilingController_t ctrl;
    CeilingController_Init(&ctrl);

    float dt = 0.01f;

    // Idle -> WOT -> Idle
    for (int step = 0; step < 800; step++) {
        float t = step * dt;

        float throttle = 0.0f;
        if (t >= 0.5f && t < 6.0f) {
            throttle = 1.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        float duty = CeilingController_Update(&ctrl, plant.desired_torque_lb_ft,
                                               plant.engine_rpm, plant.boost_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        float headroom = ctrl.boost_target - plant.boost_psi;

        fprintf(g_out, "%.3f,%.2f,%.0f,%.1f,%.1f,%.2f,%.2f,%.3f,%s,%.2f,%.2f\n",
                t, throttle, plant.engine_rpm,
                plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
                ctrl.boost_target, plant.boost_psi,
                duty, StateToString(ctrl.state),
                ctrl.boost_rate, headroom);
    }
}

// Test 2: Multiple WOT events - consistent behavior
void test_multiple_wot(void) {
    fprintf(g_out, "# Test: Multiple WOT Events\n");
    fprintf(g_out, "time,throttle,boost_target,boost_actual,duty,state,boost_rate\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // Fixed RPM test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    CeilingController_t ctrl;
    CeilingController_Init(&ctrl);

    float dt = 0.01f;

    // Three WOT events
    for (int step = 0; step < 1500; step++) {
        float t = step * dt;

        float throttle = 0.0f;
        if ((t >= 1.0f && t < 4.0f) ||
            (t >= 6.0f && t < 9.0f) ||
            (t >= 11.0f && t < 14.0f)) {
            throttle = 1.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        float duty = CeilingController_Update(&ctrl, plant.desired_torque_lb_ft,
                                               plant.engine_rpm, plant.boost_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        fprintf(g_out, "%.3f,%.2f,%.2f,%.2f,%.3f,%s,%.2f\n",
                t, throttle,
                ctrl.boost_target, plant.boost_psi,
                duty, StateToString(ctrl.state),
                ctrl.boost_rate);
    }
}

// Test 3: Varying RPM during WOT
void test_rpm_change(void) {
    fprintf(g_out, "# Test: RPM Change During WOT\n");
    fprintf(g_out, "time,throttle,rpm,boost_target,boost_actual,duty,state\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // Manual RPM ramp in this test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);

    CeilingController_t ctrl;
    CeilingController_Init(&ctrl);

    float dt = 0.01f;

    for (int step = 0; step < 1000; step++) {
        float t = step * dt;

        // WOT from 1s onwards
        float throttle = (t >= 1.0f) ? 1.0f : 0.0f;
        PlantSim_SetThrottle(&plant, throttle);

        // RPM ramps 3000 -> 6000 during WOT
        float rpm = 3000.0f;
        if (t >= 1.0f && t < 6.0f) {
            rpm = 3000.0f + (t - 1.0f) * 600.0f;  // 600 RPM/sec
        } else if (t >= 6.0f) {
            rpm = 6000.0f;
        }
        PlantSim_SetRPM(&plant, rpm);

        float duty = CeilingController_Update(&ctrl, plant.desired_torque_lb_ft,
                                               plant.engine_rpm, plant.boost_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        fprintf(g_out, "%.3f,%.2f,%.0f,%.2f,%.2f,%.3f,%s\n",
                t, throttle, plant.engine_rpm,
                ctrl.boost_target, plant.boost_psi,
                duty, StateToString(ctrl.state));
    }
}

// Test 4: Partial throttle (lower boost target)
void test_partial_throttle(void) {
    fprintf(g_out, "# Test: Partial Throttle (Lower Target)\n");
    fprintf(g_out, "time,throttle,boost_target,boost_actual,duty,state,headroom\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // Fixed RPM test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4500.0f);

    CeilingController_t ctrl;
    CeilingController_Init(&ctrl);

    float dt = 0.01f;

    for (int step = 0; step < 800; step++) {
        float t = step * dt;

        // 50% throttle from 1-6s
        float throttle = 0.0f;
        if (t >= 1.0f && t < 6.0f) {
            throttle = 0.5f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        float duty = CeilingController_Update(&ctrl, plant.desired_torque_lb_ft,
                                               plant.engine_rpm, plant.boost_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        float headroom = ctrl.boost_target - plant.boost_psi;

        fprintf(g_out, "%.3f,%.2f,%.2f,%.2f,%.3f,%s,%.2f\n",
                t, throttle,
                ctrl.boost_target, plant.boost_psi,
                duty, StateToString(ctrl.state),
                headroom);
    }
}

// Test 5: Stress test - rapid throttle changes
void test_rapid_throttle(void) {
    fprintf(g_out, "# Test: Rapid Throttle Changes (Stress Test)\n");
    fprintf(g_out, "time,throttle,boost_target,boost_actual,duty,state,boost_rate\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;  // Fixed RPM test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 5000.0f);

    CeilingController_t ctrl;
    CeilingController_Init(&ctrl);

    float dt = 0.01f;

    for (int step = 0; step < 1000; step++) {
        float t = step * dt;

        // Rapid on/off cycling
        float throttle = 0.0f;
        if (t >= 1.0f) {
            // 1 second on, 0.5 second off, repeat
            float cycle_t = fmodf(t - 1.0f, 1.5f);
            throttle = (cycle_t < 1.0f) ? 1.0f : 0.0f;
        }
        PlantSim_SetThrottle(&plant, throttle);

        float duty = CeilingController_Update(&ctrl, plant.desired_torque_lb_ft,
                                               plant.engine_rpm, plant.boost_psi, dt);

        PlantSim_Step(&plant, &params, duty, dt);

        fprintf(g_out, "%.3f,%.2f,%.2f,%.2f,%.3f,%s,%.2f\n",
                t, throttle,
                ctrl.boost_target, plant.boost_psi,
                duty, StateToString(ctrl.state),
                ctrl.boost_rate);
    }
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    printf("Running ceiling controller simulations...\n\n");

    printf("Configuration:\n");
    printf("  Boost ceiling:      %.1f PSI\n", BOOST_CEILING_PSI);
    printf("  Backoff margin:     %.1f PSI\n", BOOST_BACKOFF_MARGIN_PSI);
    printf("  Hold margin:        %.1f PSI\n", BOOST_HOLD_MARGIN_PSI);
    printf("  Duty ramp up:       %.1f/sec (%.0f%% to max in %.1fs)\n",
           DUTY_RAMP_UP_RATE, DUTY_ABSOLUTE_MAX*100, DUTY_ABSOLUTE_MAX/DUTY_RAMP_UP_RATE);
    printf("  Duty ramp down:     %.1f/sec\n", DUTY_RAMP_DOWN_RATE);
    printf("  Duty max:           %.0f%%\n", DUTY_ABSOLUTE_MAX*100);
    printf("  Boost rate limit:   %.1f PSI/sec\n", BOOST_RISE_RATE_LIMIT);
    printf("\n");

    g_out = fopen("out/ceiling_first_wot.csv", "w");
    if (g_out) {
        test_first_wot();
        fclose(g_out);
        printf("  wrote out/ceiling_first_wot.csv\n");
    }

    g_out = fopen("out/ceiling_multiple_wot.csv", "w");
    if (g_out) {
        test_multiple_wot();
        fclose(g_out);
        printf("  wrote out/ceiling_multiple_wot.csv\n");
    }

    g_out = fopen("out/ceiling_rpm_change.csv", "w");
    if (g_out) {
        test_rpm_change();
        fclose(g_out);
        printf("  wrote out/ceiling_rpm_change.csv\n");
    }

    g_out = fopen("out/ceiling_partial_throttle.csv", "w");
    if (g_out) {
        test_partial_throttle();
        fclose(g_out);
        printf("  wrote out/ceiling_partial_throttle.csv\n");
    }

    g_out = fopen("out/ceiling_rapid_throttle.csv", "w");
    if (g_out) {
        test_rapid_throttle();
        fclose(g_out);
        printf("  wrote out/ceiling_rapid_throttle.csv\n");
    }

    printf("\n=== CEILING CONTROLLER TESTS COMPLETE ===\n");
    printf("\nKey validation:\n");
    printf("  - boost_actual should NEVER exceed %.1f PSI\n", BOOST_CEILING_PSI);
    printf("  - First WOT should behave same as subsequent WOTs\n");
    printf("  - No learning required - works correctly from first use\n");

    return 0;
}
