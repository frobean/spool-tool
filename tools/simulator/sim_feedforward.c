/**
 * SpoolTool - Feedforward Controller Simulator
 *
 * Implements target-RPM feedforward controller from docs/feedforward_control_theory.md
 * Uses calibration tables (baseline torque/boost, torque per PSI, duty->boost).
 *
 * Compile: gcc -o sim_feedforward sim_feedforward.c plant_simulator.c -lm -I../../include
 * Run: ./sim_feedforward
 */

#include "plant_simulator.h"
#include "config_common.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Calibration tables (placeholder defaults for sim)
// In real use, these come from calibration pulls.
// ---------------------------------------------------------------------------

// Baseline torque (0% duty) - use NA torque table as a proxy
static const float g_baseline_torque[NA_TORQUE_TABLE_SIZE] = { NA_TORQUE_TABLE_VALUES };

// Baseline/phase boost tables (filled from plant calibration sweep)
static float g_cal_boost_0[NA_TORQUE_TABLE_SIZE];
static float g_cal_boost_50[NA_TORQUE_TABLE_SIZE];
static float g_cal_boost_60[NA_TORQUE_TABLE_SIZE];

// Torque per PSI (phase2/phase3 derived; use config gain as proxy)
static const float g_torque_per_psi[NA_TORQUE_TABLE_SIZE] = {
    32.0f, 33.0f, 34.0f, 35.0f, 36.0f, 37.0f, 37.0f, 36.0f, 35.0f, 34.0f, 33.0f
};

// Duty/boost calibration points at each RPM (0%, 50%, 60%)
// For sim: assume baseline_boost at 0%, ~5 PSI at 50%, ~6.5 PSI at 60%
static const float g_cal_duty[3] = {0.0f, 0.50f, 0.60f};

static float lookup_table(const float *table, float rpm) {
    if (rpm < NA_TORQUE_RPM_MIN) rpm = NA_TORQUE_RPM_MIN;
    if (rpm > NA_TORQUE_RPM_MAX) rpm = NA_TORQUE_RPM_MAX;

    float idx = (rpm - NA_TORQUE_RPM_MIN) / NA_TORQUE_RPM_STEP;
    int i = (int)idx;
    float frac = idx - i;

    if (i >= NA_TORQUE_TABLE_SIZE - 1) return table[NA_TORQUE_TABLE_SIZE - 1];
    return table[i] + frac * (table[i + 1] - table[i]);
}

static float find_target_rpm(float desired_torque) {
    for (int i = 0; i < NA_TORQUE_TABLE_SIZE; i++) {
        float rpm = NA_TORQUE_RPM_MIN + i * NA_TORQUE_RPM_STEP;
        float baseline = g_baseline_torque[i];
        float tq_per_psi = g_torque_per_psi[i];
        float max_torque = baseline + MAX_BOOST_PSI * tq_per_psi;
        if (max_torque >= desired_torque) {
            return rpm;
        }
    }
    return NA_TORQUE_RPM_MAX;
}

static void BuildCalibrationTables(void) {
    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;

    const float duties[3] = {0.0f, 0.50f, 0.60f};
    for (int i = 0; i < NA_TORQUE_TABLE_SIZE; i++) {
        float rpm = NA_TORQUE_RPM_MIN + i * NA_TORQUE_RPM_STEP;
        float boosts[3] = {0};

        for (int d = 0; d < 3; d++) {
            PlantState_t plant;
            PlantSim_Init(&plant, &params);
            PlantSim_SetRPM(&plant, rpm);
            PlantSim_SetThrottle(&plant, 1.0f);

            const float dt = 0.01f;
            const int steps = (int)(3.0f / dt);
            for (int s = 0; s < steps; s++) {
                PlantSim_Step(&plant, &params, duties[d], dt);
            }
            boosts[d] = plant.boost_psi;
        }

        g_cal_boost_0[i] = boosts[0];
        g_cal_boost_50[i] = boosts[1];
        g_cal_boost_60[i] = boosts[2];
    }
}

static float lookup_duty_for_boost(float rpm, float boost_target) {
    float b0 = lookup_table(g_cal_boost_0, rpm);
    float b1 = lookup_table(g_cal_boost_50, rpm);
    float b2 = lookup_table(g_cal_boost_60, rpm);

    float d0 = g_cal_duty[0];
    float d1 = g_cal_duty[1];
    float d2 = g_cal_duty[2];

    float duty;
    if (boost_target <= b1) {
        float slope = (d1 - d0) / (b1 - b0);
        duty = d0 + slope * (boost_target - b0);
    } else {
        float slope = (d2 - d1) / (b2 - b1);
        duty = d1 + slope * (boost_target - b1);
    }

    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.95f) duty = 0.95f;
    return duty;
}

typedef struct {
    float duty;
    float boost_target;
    float target_rpm;
    float duty_trim;        // Slow learning trim for steady-state error
} FFController_t;

// Slow trim parameters
#define TRIM_RATE_PER_SEC   0.005f   // 0.5% per second (faster for sim, tune down for real hardware)
#define TRIM_MAX            0.10f    // Max +/- 10% trim
#define TRIM_DEADBAND_PSI   0.1f     // Don't trim if within 0.1 PSI of target

static float FF_Update(FFController_t *ctrl,
                       float desired_torque,
                       float current_rpm,
                       float boost_actual,
                       float dt_sec) {
    // Protection thresholds
    const float CEILING_PSI = MAX_BOOST_PSI;     // 7 PSI - start backing off
    const float OVERBOOST_PSI = 9.0f;            // Hard cutoff

    float target_rpm = find_target_rpm(desired_torque);
    if (target_rpm < current_rpm) target_rpm = current_rpm;
    ctrl->target_rpm = target_rpm;

    float baseline = lookup_table(g_baseline_torque, target_rpm);
    float tq_per_psi = lookup_table(g_torque_per_psi, target_rpm);
    float shortfall = desired_torque - baseline;

    float boost_needed = 0.0f;
    if (shortfall > 0.0f && tq_per_psi > 0.1f) {
        boost_needed = shortfall / tq_per_psi;
    }
    if (boost_needed > MAX_BOOST_PSI) boost_needed = MAX_BOOST_PSI;
    ctrl->boost_target = boost_needed;

    float duty = lookup_duty_for_boost(target_rpm, boost_needed);

    // Slow trim: adjust for steady-state error (only when actively boosting)
    if (boost_needed > 0.5f && boost_actual < OVERBOOST_PSI) {
        float error = boost_needed - boost_actual;
        if (error > TRIM_DEADBAND_PSI) {
            // Below target - increase trim
            ctrl->duty_trim += TRIM_RATE_PER_SEC * dt_sec;
        } else if (error < -TRIM_DEADBAND_PSI) {
            // Above target - decrease trim
            ctrl->duty_trim -= TRIM_RATE_PER_SEC * dt_sec;
        }
        // Clamp trim
        if (ctrl->duty_trim > TRIM_MAX) ctrl->duty_trim = TRIM_MAX;
        if (ctrl->duty_trim < -TRIM_MAX) ctrl->duty_trim = -TRIM_MAX;
    } else if (boost_needed < 0.1f) {
        // Not boosting - slowly decay trim toward zero
        ctrl->duty_trim *= 0.99f;
    }

    // Apply trim
    duty += ctrl->duty_trim;

    // Layered boost protection
    if (boost_actual > OVERBOOST_PSI) {
        // Hard overboost dump
        duty = 0.0f;
    } else if (boost_actual > CEILING_PSI) {
        // Proportional ceiling backoff
        float overage = boost_actual - CEILING_PSI;
        float backoff = overage / (OVERBOOST_PSI - CEILING_PSI);  // 0-1 range
        duty = duty * (1.0f - backoff);
    }

    // Final clamp
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.95f) duty = 0.95f;

    ctrl->duty = duty;
    return duty;
}

static void run_ff_stab(FILE *out) {
    fprintf(out, "# Test: Feedforward Target-RPM Stab\n");
    fprintf(out, "time,throttle,rpm,desired_torque,actual_torque,target_rpm,boost_target,boost_actual,duty,trim,wg_pos,turbo_rpm\n");

    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = true;  // dynamic RPM for this test
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 4000.0f);

    FFController_t ctrl = {0};

    float dt = 0.01f;
    for (int step = 0; step < 800; step++) {
        float t = step * dt;

        float throttle = 0.0f;
        if (t >= 0.5f && t < 6.0f) throttle = 1.0f;
        PlantSim_SetThrottle(&plant, throttle);

        float duty = FF_Update(&ctrl, plant.desired_torque_lb_ft, plant.engine_rpm, plant.boost_psi, dt);
        PlantSim_Step(&plant, &params, duty, dt);

        fprintf(out, "%.3f,%.2f,%.0f,%.1f,%.1f,%.0f,%.2f,%.2f,%.3f,%.4f,%.3f,%.0f\n",
                t, throttle, plant.engine_rpm,
                plant.desired_torque_lb_ft, plant.actual_torque_lb_ft,
                ctrl.target_rpm, ctrl.boost_target, plant.boost_psi, duty,
                ctrl.duty_trim, plant.wastegate_position, plant.turbo_speed_rpm);
    }
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    BuildCalibrationTables();

    FILE *out = fopen("out/sim_ff_targetrpm.csv", "w");
    if (out) {
        run_ff_stab(out);
        fclose(out);
    }

    printf("Feedforward sim complete. See out/sim_ff_targetrpm.csv\n");

    // Dump calibration tables for debugging
    printf("\nCalibration tables (RPM -> boost at 0%%, 50%%, 60%% duty):\n");
    for (int i = 0; i < NA_TORQUE_TABLE_SIZE; i++) {
        float rpm = NA_TORQUE_RPM_MIN + i * NA_TORQUE_RPM_STEP;
        printf("  %5.0f RPM: %5.2f / %5.2f / %5.2f PSI\n",
               rpm, g_cal_boost_0[i], g_cal_boost_50[i], g_cal_boost_60[i]);
    }

    // Check what plant produces beyond calibration range
    printf("\nPlant steady-state at 50%% duty (beyond calibration):\n");
    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = false;
    float test_rpms[] = {7000, 7500, 8000};
    for (int r = 0; r < 3; r++) {
        PlantState_t plant;
        PlantSim_Init(&plant, &params);
        PlantSim_SetRPM(&plant, test_rpms[r]);
        PlantSim_SetThrottle(&plant, 1.0f);
        for (int s = 0; s < 300; s++) {
            PlantSim_Step(&plant, &params, 0.50f, 0.01f);
        }
        printf("  %5.0f RPM: %.2f PSI\n", test_rpms[r], plant.boost_psi);
    }

    return 0;
}
