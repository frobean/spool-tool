/**
 * SpoolTool - Plant Simulator Implementation
 *
 * First-order physics approximations for controller testing
 */

#include "plant_simulator.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// VE curve (dimensionless) vs RPM for a 5.0L V8 (approximate shape)
#define VE_TABLE_SIZE 8
static const float g_ve_rpm[VE_TABLE_SIZE] = {1500.0f, 2000.0f, 3000.0f, 4000.0f, 4500.0f, 5500.0f, 6500.0f, 7000.0f};
static const float g_ve_table[VE_TABLE_SIZE] = {0.70f, 0.78f, 0.88f, 0.93f, 0.94f, 1.06f, 1.00f, 0.95f};
#define VE_REF 0.95f

// Helper: First-order low-pass filter (exponential smoothing)
// y_new = y_old + (1 - exp(-dt/tau)) * (target - y_old)
static float lowpass_filter(float current, float target, float tau_sec, float dt_sec) {
    if (tau_sec < 0.001f) {
        return target;  // Instant response
    }
    float alpha = 1.0f - expf(-dt_sec / tau_sec);
    return current + alpha * (target - current);
}

// Helper: Clamp value to range
static float clamp(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

static float lookup_ve(float rpm) {
    if (rpm <= g_ve_rpm[0]) return g_ve_table[0];
    if (rpm >= g_ve_rpm[VE_TABLE_SIZE - 1]) return g_ve_table[VE_TABLE_SIZE - 1];
    for (int i = 0; i < VE_TABLE_SIZE - 1; i++) {
        if (rpm >= g_ve_rpm[i] && rpm <= g_ve_rpm[i + 1]) {
            float t = (rpm - g_ve_rpm[i]) / (g_ve_rpm[i + 1] - g_ve_rpm[i]);
            return g_ve_table[i] + t * (g_ve_table[i + 1] - g_ve_table[i]);
        }
    }
    return g_ve_table[VE_TABLE_SIZE - 1];
}

// ========================================================================
// Driver Demand Table (RPM x Pedal) - optional TSV load
// ========================================================================

#define DD_MAX_RPM 64
#define DD_MAX_PEDAL 32

typedef struct {
    int loaded;
    int rpm_count;
    int pedal_count;
    float rpm[DD_MAX_RPM];
    float pedal[DD_MAX_PEDAL];        // percent (0-100)
    float torque[DD_MAX_RPM][DD_MAX_PEDAL];  // lb-ft
} DriverDemandTable_t;

static DriverDemandTable_t g_dd_table = {0};

static void DriverDemand_LoadOnce(void) {
    if (g_dd_table.loaded) return;
    g_dd_table.loaded = 1;

    FILE *f = fopen("data/dd-table.tsv", "r");
    if (!f) return;

    char line[4096];
    int have_header = 0;
    int row = 0;

    while (fgets(line, sizeof(line), f)) {
        // Trim newline
        size_t len = strlen(line);
        if (len && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[len - 1] = '\0';
        }

        // Skip empty lines
        if (line[0] == '\0') continue;

        // Header row: first token is non-numeric
        if (!have_header) {
            // Header row: first token is a label, remaining tokens are pedal % columns.
            char *save = NULL;
            char *tok = strtok_r(line, "\t", &save);
            (void)tok; // discard first token

            float vals[DD_MAX_PEDAL] = {0};
            int n = 0;
            while ((tok = strtok_r(NULL, "\t", &save)) && n < DD_MAX_PEDAL) {
                char *end = NULL;
                float val = strtof(tok, &end);
                if (end != tok) {
                    vals[n++] = val;
                }
            }

            if (n > 0) {
                g_dd_table.pedal_count = n;
                for (int i = 0; i < n; i++) {
                    g_dd_table.pedal[i] = vals[i];
                }
                have_header = 1;
            }
            continue;
        }

        // Data rows: first column should be RPM
        char *save = NULL;
        char *tok = strtok_r(line, "\t", &save);
        if (!tok) continue;
        char *end = NULL;
        float rpm = strtof(tok, &end);
        if (end == tok) {
            // Non-numeric row (e.g., footer)
            continue;
        }

        if (row >= DD_MAX_RPM) break;
        g_dd_table.rpm[row] = rpm;

        for (int col = 0; col < g_dd_table.pedal_count; col++) {
            tok = strtok_r(NULL, "\t", &save);
            if (!tok) break;
            end = NULL;
            float val = strtof(tok, &end);
            if (end == tok) break;
            g_dd_table.torque[row][col] = val;
        }
        row++;
    }

    g_dd_table.rpm_count = row;
    fclose(f);
}

static float DriverDemand_Lookup(float rpm, float pedal_pct) {
    if (!g_dd_table.loaded) return 0.0f;
    if (g_dd_table.rpm_count < 2 || g_dd_table.pedal_count < 2) return 0.0f;

    // Clamp
    if (rpm < g_dd_table.rpm[0]) rpm = g_dd_table.rpm[0];
    if (rpm > g_dd_table.rpm[g_dd_table.rpm_count - 1]) rpm = g_dd_table.rpm[g_dd_table.rpm_count - 1];
    if (pedal_pct < g_dd_table.pedal[0]) pedal_pct = g_dd_table.pedal[0];
    if (pedal_pct > g_dd_table.pedal[g_dd_table.pedal_count - 1]) pedal_pct = g_dd_table.pedal[g_dd_table.pedal_count - 1];

    int i = 0;
    while (i < g_dd_table.rpm_count - 1 && rpm > g_dd_table.rpm[i + 1]) i++;
    int j = 0;
    while (j < g_dd_table.pedal_count - 1 && pedal_pct > g_dd_table.pedal[j + 1]) j++;

    float r0 = g_dd_table.rpm[i];
    float r1 = g_dd_table.rpm[i + 1];
    float p0 = g_dd_table.pedal[j];
    float p1 = g_dd_table.pedal[j + 1];
    float tr = (r1 > r0) ? (rpm - r0) / (r1 - r0) : 0.0f;
    float tp = (p1 > p0) ? (pedal_pct - p0) / (p1 - p0) : 0.0f;

    float q00 = g_dd_table.torque[i][j];
    float q10 = g_dd_table.torque[i + 1][j];
    float q01 = g_dd_table.torque[i][j + 1];
    float q11 = g_dd_table.torque[i + 1][j + 1];

    float q0 = q00 + tr * (q10 - q00);
    float q1 = q01 + tr * (q11 - q01);
    return q0 + tp * (q1 - q0);
}

void PlantSim_Init(PlantState_t *state, const PlantParams_t *params) {
    memset(state, 0, sizeof(PlantState_t));

    DriverDemand_LoadOnce();

    // Set reasonable initial conditions
    state->ambient_pressure_psi = 14.7f;  // Sea level
    state->regulator_psi = params->regulator_nominal_psi;
    state->engine_rpm = 1000.0f;          // Idle
    state->throttle_position = 0.0f;      // Closed throttle
    state->wastegate_position = 1.0f;     // Fully open (no boost)
    state->boost_psi = 0.0f;              // Atmospheric
    state->exhaust_psi = 0.0f;            // No load
    state->dt_sec = 0.01f;                // 100 Hz default
}

void PlantSim_Step(PlantState_t *state, const PlantParams_t *params, float pwm_duty, float dt_sec) {
    state->dt_sec = dt_sec;
    state->time_sec += dt_sec;

    // ========================================================================
    // 1. PNEUMATIC SYSTEM - Solenoid proportions air to wastegate domes
    // ========================================================================

    // Regulator pressure (with realistic sag under flow)
    float regulator_target = params->regulator_nominal_psi;
    float regulator_sag = params->regulator_sag_coeff * fabs(pwm_duty - 0.5f) * 2.0f;  // Max sag at 0% or 100%
    regulator_target -= regulator_sag;
    state->regulator_psi = lowpass_filter(state->regulator_psi, regulator_target, 0.05f, dt_sec);

    // 4-port proportional solenoid physics
    // Top dome gets: pwm_duty × regulator_psi
    // Bottom dome gets: (1 - pwm_duty) × regulator_psi
    float dome_top_target = pwm_duty * state->regulator_psi;
    float dome_bot_target = (1.0f - pwm_duty) * state->regulator_psi;

    // Dome pressures respond with pneumatic lag
    state->dome_top_psi = lowpass_filter(state->dome_top_psi, dome_top_target, params->wastegate_tau_sec, dt_sec);
    state->dome_bot_psi = lowpass_filter(state->dome_bot_psi, dome_bot_target, params->wastegate_tau_sec, dt_sec);

    // ========================================================================
    // 2. WASTEGATE DYNAMICS - Dome pressure → wastegate position
    // ========================================================================

    // Net force on wastegate diaphragm (PSI equivalent)
    // Positive delta_p → helps close wastegate
    // Negative delta_p → helps open wastegate
    float delta_p_dome = state->dome_top_psi - state->dome_bot_psi;

    // Wastegate cracking pressure (when it starts to open)
    // cracking_psi = spring + delta_p_dome
    float cracking_psi = params->wastegate_spring_psi + delta_p_dome;

    // Wastegate opening curve (smooth, nonlinear)
    // Transition from closed to open over a span of pressure above cracking
    float overpressure = state->boost_psi - cracking_psi;
    float span = fmaxf(0.5f, params->wastegate_open_span_psi);
    float x = overpressure / span;
    float wastegate_target = 0.5f * (1.0f + tanhf(x));
    if (fabsf(wastegate_target - state->wastegate_position) < params->wastegate_stiction) {
        wastegate_target = state->wastegate_position;
    }

    // Apply damped second-order dynamics (prevents oscillation)
    float position_error = wastegate_target - state->wastegate_position;
    float accel = position_error / (params->wastegate_tau_sec * params->wastegate_tau_sec);
    accel -= params->wastegate_damping * state->wastegate_velocity / params->wastegate_tau_sec;

    state->wastegate_velocity += accel * dt_sec;
    state->wastegate_position += state->wastegate_velocity * dt_sec;
    state->wastegate_position = clamp(state->wastegate_position, 0.0f, 1.0f);

    // Limit velocity (physical stops)
    if (state->wastegate_position <= 0.0f || state->wastegate_position >= 1.0f) {
        state->wastegate_velocity = 0.0f;
    }

    // ========================================================================
    // 3. TURBO SPOOL DYNAMICS - Wastegate position → boost pressure
    // ========================================================================

    // Exhaust energy available (function of throttle and RPM)
    float rpm_factor = 0.0f;
    if (params->spool_rpm_full > params->spool_rpm_start) {
        rpm_factor = (state->engine_rpm - params->spool_rpm_start) /
                     (params->spool_rpm_full - params->spool_rpm_start);
    }
    rpm_factor = clamp(rpm_factor, 0.0f, 1.0f);
    float ve = lookup_ve(state->engine_rpm);
    float exhaust_energy = clamp(state->throttle_position, 0.0f, 1.0f) * rpm_factor * (ve / VE_REF);

    // Pre-turbine exhaust pressure (rises with energy, drops as wastegate opens)
    float exhaust_target = params->exhaust_pressure_psi * exhaust_energy;
    float wg_effective = state->wastegate_position * state->wastegate_position;
    // Stronger bypass effect: open gate should dump most exhaust energy
    exhaust_target *= (1.0f - 0.95f * wg_effective);
    state->exhaust_psi = lowpass_filter(state->exhaust_psi, exhaust_target, params->exhaust_tau_sec, dt_sec);
    state->exhaust_psi = clamp(state->exhaust_psi, 0.0f, params->exhaust_pressure_psi);

    // Turbo speed responds to exhaust pressure and wastegate flow
    // With wastegate fully open, nearly all exhaust bypasses turbine
    float turbo_speed_target = 150000.0f * exhaust_energy * (1.0f - 0.98f * wg_effective);
    float turbo_tau = (turbo_speed_target > state->turbo_speed_rpm) ? params->turbo_spool_tau_sec : params->turbo_despool_tau_sec;
    state->turbo_speed_rpm = lowpass_filter(state->turbo_speed_rpm, turbo_speed_target, turbo_tau, dt_sec);

    // Boost target derived from turbo speed and exhaust pressure
    float boost_target = params->max_boost_psi * (state->turbo_speed_rpm / 150000.0f);
    boost_target *= (0.6f + 0.4f * (state->exhaust_psi / fmaxf(1.0f, params->exhaust_pressure_psi)));

    // Turbo spool lag (asymmetric: spooling slower than despooling)
    float tau = (boost_target > state->boost_psi) ? params->turbo_spool_tau_sec : params->turbo_despool_tau_sec;
    state->boost_psi = lowpass_filter(state->boost_psi, boost_target, tau, dt_sec);
    state->boost_psi = clamp(state->boost_psi, 0.0f, params->max_boost_psi);

    // ========================================================================
    // 4. ENGINE TORQUE DYNAMICS - Throttle + Boost → Torque
    // ========================================================================

    // ECU desired torque (from driver demand table if available)
    if (g_dd_table.rpm_count > 0 && g_dd_table.pedal_count > 0) {
        float pedal_pct = state->throttle_position * 100.0f;
        state->desired_torque_lb_ft = DriverDemand_Lookup(state->engine_rpm, pedal_pct);
    } else {
        // Fallback: linear throttle scaling
        float max_torque_request = params->max_desired_torque_lb_ft;
        state->desired_torque_lb_ft = state->throttle_position * max_torque_request;
        // Simulate engine braking / negative torque at closed throttle
        if (state->throttle_position < 0.05f) {
            float rpm_norm = state->engine_rpm / 6000.0f;
            if (rpm_norm > 1.0f) rpm_norm = 1.0f;
        float neg_torque = -200.0f * rpm_norm;  // up to -200 lb-ft
        state->desired_torque_lb_ft = neg_torque;
        }
    }

    // Actual torque production (ECU controls spark/fuel to hit desired)
    // NA component + boost contribution
    float na_torque = state->throttle_position * params->base_na_torque_lb_ft * (ve / VE_REF);
    float boost_torque = state->boost_psi * params->torque_per_psi_boost;
    float achievable_torque = na_torque + boost_torque;

    // ECU torque control lag (measured: ~50-90ms initial, ~200-250ms full convergence)
    // Actual torque lags desired, but is also limited by boost available
    float torque_target = fminf(state->desired_torque_lb_ft, achievable_torque);
    state->actual_torque_lb_ft = lowpass_filter(state->actual_torque_lb_ft, torque_target,
                                                 params->torque_response_tau_sec, dt_sec);

    // ========================================================================
    // 5. RPM DYNAMICS - Single-mass drivetrain model
    // ========================================================================
    if (params->rpm_dynamics_enable) {
        // Net torque at crank (lb-ft)
        // Scale aero load by throttle (proxy for vehicle speed - more throttle = faster = more drag)
        float throttle_load_factor = 0.3f + 0.7f * state->throttle_position;
        float load_torque = params->load_torque_lb_ft +
                            params->load_torque_per_rpm * state->engine_rpm * throttle_load_factor;
        float net_torque_lb_ft = state->actual_torque_lb_ft - load_torque;

        // Convert to angular acceleration (rad/s^2)
        const float LBFT_TO_NM = 1.3558179f;
        float net_torque_nm = net_torque_lb_ft * LBFT_TO_NM;
        float alpha = net_torque_nm / fmaxf(0.01f, params->engine_inertia_kg_m2);

        // Integrate RPM
        float rpm = state->engine_rpm;
        rpm += alpha * dt_sec * (60.0f / (2.0f * (float)M_PI));
        state->engine_rpm = clamp(rpm, 500.0f, 8000.0f);
    }
}

void PlantSim_SetThrottle(PlantState_t *state, float throttle) {
    state->throttle_position = clamp(throttle, 0.0f, 1.0f);
}

void PlantSim_SetRPM(PlantState_t *state, float rpm) {
    state->engine_rpm = clamp(rpm, 500.0f, 8000.0f);
}

PlantParams_t PlantSim_GetDefaultParams(void) {
    PlantParams_t params;

    // Turbo dynamics (from experience with twin-turbo Coyote)
    params.turbo_spool_tau_sec = 0.25f;     // ~250ms to build boost (swag)
    params.turbo_despool_tau_sec = 0.15f;   // ~150ms to dump boost (swag)
    params.max_boost_psi = 20.0f;           // Plant physical limit (well above controller limits)

    // Wastegate pneumatics
    params.wastegate_tau_sec = 0.05f;       // ~50ms pneumatic lag (faster actuator response)
    params.wastegate_spring_psi = 5.0f;     // CompGate 40 with 5 PSI spring
    params.wastegate_damping = 0.7f;        // Moderate damping
    params.wastegate_open_span_psi = 6.0f;  // Smooth opening over ~6 PSI
    params.wastegate_stiction = 0.01f;      // 1% deadband

    // Engine/ECU (MAF-based Coyote 5.0L)
    params.torque_response_tau_sec = 0.16f;   // ~160ms lag from log 66.csv (cross-correlation)
    params.base_na_torque_lb_ft = 402.5f;     // NA crank torque median @ 3500-5000 RPM, TPS>=50% (log 66.csv)
    params.max_desired_torque_lb_ft = 661.0f; // Crank torque @ 7 PSI (dyno: 562 wheel / 0.85 drivetrain loss)
    params.torque_per_psi_boost = 37.0f;      // Crank: (661 - 402.5) / 7 PSI = 36.9 ≈ 37.0

    // Pneumatic supply
    params.regulator_nominal_psi = 10.0f;   // 10 PSI regulated air supply
    params.regulator_sag_coeff = 0.08f;     // 8% pressure drop under max flow (swag)

    // Exhaust/turbine (rough dynamics)
    params.exhaust_tau_sec = 0.10f;         // ~100ms lag
    params.exhaust_pressure_psi = 34.0f;    // Peak pre-turbine pressure at WOT (target ~16-18 PSI boost)
    params.spool_rpm_start = 1700.0f;       // Spool begins
    params.spool_rpm_full = 5600.0f;        // Full exhaust energy

    // RPM dynamics (single-mass)
    params.rpm_dynamics_enable = true;
    params.engine_inertia_kg_m2 = 0.8f;     // Coyote + flywheel + drivetrain (was 7.0 - way too slow)
    params.load_torque_lb_ft = 50.0f;        // Base load (rolling resistance, drivetrain)
    params.load_torque_per_rpm = 0.025f;     // RPM-dependent (with throttle scaling)

    return params;
}
