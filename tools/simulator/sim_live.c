/**
 * SpoolTool - Live Interactive Simulator
 *
 * Real-time controller testing with interactive throttle/RPM control
 *
 * Compile: gcc -o sim_live sim_live.c plant_simulator.c -lm -lncurses -I../../src -I../../include
 * Run: ./sim_live
 */

#include "plant_simulator.h"
#include "config_common.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <ncurses.h>
#include <unistd.h>
#include <time.h>

// Simulator torque is crank torque; use crank-based cap conversion.
#undef TORQUE_CAP_USE_CRANK
#define TORQUE_CAP_USE_CRANK 1

// Override gains for single-loop boost control with feedforward
#undef INNER_PID_KP
#undef INNER_PID_KI
#undef OUTER_PID_KP
#undef OUTER_PID_KI
#define INNER_PID_KP 0.01f   // Small P gain for trim (feedforward does heavy lifting)
#define INNER_PID_KI 0.005f  // Small I gain
#define OUTER_PID_KP 0.01f   // Outer loop gains
#define OUTER_PID_KI 0.001f

// Ring buffer for historical data (sparkline graphs)
#define HISTORY_SIZE 200
typedef struct {
    float data[HISTORY_SIZE];
    int head;
    int count;
} RingBuffer_t;

static void RingBuffer_Push(RingBuffer_t *buf, float value) {
    buf->data[buf->head] = value;
    buf->head = (buf->head + 1) % HISTORY_SIZE;
    if (buf->count < HISTORY_SIZE) buf->count++;
}

static float RingBuffer_Get(RingBuffer_t *buf, int index) {
    if (index >= buf->count) return 0.0f;
    int pos = (buf->head - buf->count + index + HISTORY_SIZE) % HISTORY_SIZE;
    return buf->data[pos];
}

// Controller state - SINGLE LOOP BOOST CONTROL
typedef struct {
    float boost_target_psi;
    float boost_target_filtered;
    float dome_target_psi;
    float integral_duty;            // Integral of duty adjustment
    float integral_boost;
    float integral_torque;
    float prev_error_boost;
    float prev_boost_target;
    float prev_boost_actual;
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

// Feedforward controller state
typedef struct {
    float duty;
    float boost_target;
    float target_rpm;
    float duty_trim;        // Slow learning trim
} FFController_t;

// Slow trim parameters
#define FF_TRIM_RATE_PER_SEC   0.005f   // 0.5% per second
#define FF_TRIM_MAX            0.10f    // Max +/- 10% trim
#define FF_TRIM_DEADBAND_PSI   0.3f     // Don't trim if within 0.3 PSI

// Ceiling controller state machine
typedef struct {
    float duty;
    float boost_target;
    float prev_boost;
    float boost_rate;
    float safe_duty_limit;    // Learned limit - duty that caused last overshoot
    enum {
        STATE_IDLE,
        STATE_RAMPING,
        STATE_HOLDING,
        STATE_BACKING_OFF,
        STATE_EMERGENCY
    } state;
    float time_in_state;
    int state_changes;
} CeilingController_t;

// Ceiling controller parameters
#define CEIL_BOOST_PSI             7.0f
#define CEIL_BACKOFF_MARGIN_PSI    1.0f
#define CEIL_HOLD_MARGIN_PSI       0.3f
#define CEIL_DUTY_RAMP_UP_RATE     1.0f    // Faster ramp
#define CEIL_DUTY_RAMP_DOWN_RATE   5.0f
#define CEIL_DUTY_BACKOFF_RATE     2.0f
#define CEIL_BOOST_RISE_LIMIT      15.0f   // Much less sensitive - 15 PSI/sec is very fast
#define CEIL_BOOST_RISE_FAST       25.0f   // Only back off if insanely fast
#define CEIL_DUTY_ABS_MAX          0.65f
#define CEIL_DUTY_ABS_MIN          0.0f
#define CEIL_TORQUE_PER_PSI        37.0f

static const float g_na_torque_table[NA_TORQUE_TABLE_SIZE] = { NA_TORQUE_TABLE_VALUES };
static const float g_torque_per_psi[NA_TORQUE_TABLE_SIZE] = {
    32.0f, 33.0f, 34.0f, 35.0f, 36.0f, 37.0f, 37.0f, 36.0f, 35.0f, 34.0f, 33.0f
};
static const float g_cal_duty[3] = {0.0f, 0.50f, 0.60f};

static float LookupTable(const float *table, float rpm) {
    if (rpm < NA_TORQUE_RPM_MIN) rpm = NA_TORQUE_RPM_MIN;
    if (rpm > NA_TORQUE_RPM_MAX) rpm = NA_TORQUE_RPM_MAX;
    float idx = (rpm - NA_TORQUE_RPM_MIN) / NA_TORQUE_RPM_STEP;
    int i = (int)idx;
    float frac = idx - i;
    if (i >= NA_TORQUE_TABLE_SIZE - 1) return table[NA_TORQUE_TABLE_SIZE - 1];
    return table[i] + frac * (table[i + 1] - table[i]);
}

static float LookupNATorque(float rpm) {
    if (rpm < NA_TORQUE_RPM_MIN) rpm = NA_TORQUE_RPM_MIN;
    if (rpm > NA_TORQUE_RPM_MAX) rpm = NA_TORQUE_RPM_MAX;
    float idx = (rpm - NA_TORQUE_RPM_MIN) / NA_TORQUE_RPM_STEP;
    int i = (int)idx;
    float frac = idx - i;
    if (i >= NA_TORQUE_TABLE_SIZE - 1) return g_na_torque_table[NA_TORQUE_TABLE_SIZE - 1];
    return g_na_torque_table[i] + frac * (g_na_torque_table[i + 1] - g_na_torque_table[i]);
}

static bool g_use_torque_cap = true;
static float g_boost_target_ceiling = MAX_BOOST_PSI;

// Setpoint filter time constant - slower than plant to ensure stability
#define SETPOINT_FILTER_TAU_SEC  0.5f
#define BOOST_SOFT_KNEE_PSI      (MAX_BOOST_PSI - 0.5f)

static float setpoint_filter(float current, float target, float tau_sec, float dt_sec) {
    if (tau_sec < 0.001f) return target;
    float alpha = 1.0f - expf(-dt_sec / tau_sec);
    return current + alpha * (target - current);
}


static float FF_FindTargetRPM(float desired_torque) {
    for (int i = 0; i < NA_TORQUE_TABLE_SIZE; i++) {
        float rpm = NA_TORQUE_RPM_MIN + i * NA_TORQUE_RPM_STEP;
        float baseline = g_na_torque_table[i];
        float tq_per_psi = g_torque_per_psi[i];
        float max_torque = baseline + MAX_BOOST_PSI * tq_per_psi;
        if (max_torque >= desired_torque) {
            return rpm;
        }
    }
    return NA_TORQUE_RPM_MAX;
}

// Calibration tables - built at startup from plant model
static float g_cal_boost_0[NA_TORQUE_TABLE_SIZE];
static float g_cal_boost_50[NA_TORQUE_TABLE_SIZE];
static float g_cal_boost_60[NA_TORQUE_TABLE_SIZE];
static bool g_cal_built = false;

static void FF_BuildCalibration(PlantParams_t *params) {
    const float duties[3] = {0.0f, 0.50f, 0.60f};
    for (int i = 0; i < NA_TORQUE_TABLE_SIZE; i++) {
        float rpm = NA_TORQUE_RPM_MIN + i * NA_TORQUE_RPM_STEP;
        float boosts[3] = {0};
        for (int d = 0; d < 3; d++) {
            PlantState_t p;
            PlantParams_t cal_params = *params;
            cal_params.rpm_dynamics_enable = false;
            PlantSim_Init(&p, &cal_params);
            PlantSim_SetRPM(&p, rpm);
            PlantSim_SetThrottle(&p, 1.0f);
            for (int s = 0; s < 300; s++) {
                PlantSim_Step(&p, &cal_params, duties[d], 0.01f);
            }
            boosts[d] = p.boost_psi;
        }
        g_cal_boost_0[i] = boosts[0];
        g_cal_boost_50[i] = boosts[1];
        g_cal_boost_60[i] = boosts[2];
    }
    g_cal_built = true;
}

static float FF_LookupDutyForBoost(float rpm, float boost_target) {
    float b0 = LookupTable(g_cal_boost_0, rpm);
    float b1 = LookupTable(g_cal_boost_50, rpm);
    float b2 = LookupTable(g_cal_boost_60, rpm);

    float d0 = g_cal_duty[0];
    float d1 = g_cal_duty[1];
    float d2 = g_cal_duty[2];

    float duty;
    if (boost_target <= b1) {
        if (b1 - b0 > 0.01f) {
            float slope = (d1 - d0) / (b1 - b0);
            duty = d0 + slope * (boost_target - b0);
        } else {
            duty = d0;
        }
    } else {
        if (b2 - b1 > 0.01f) {
            float slope = (d2 - d1) / (b2 - b1);
            duty = d1 + slope * (boost_target - b1);
        } else {
            duty = d1;
        }
    }

    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.95f) duty = 0.95f;
    return duty;
}

static float FF_Update(FFController_t *ctrl,
                       float desired_torque,
                       float current_rpm,
                       float boost_actual,
                       float dt_sec) {
    // Protection thresholds
    const float CEILING_PSI = MAX_BOOST_PSI;
    const float OVERBOOST_PSI = 9.0f;

    float target_rpm = FF_FindTargetRPM(desired_torque);
    if (target_rpm < current_rpm) target_rpm = current_rpm;
    ctrl->target_rpm = target_rpm;

    float baseline = LookupTable(g_na_torque_table, target_rpm);
    float tq_per_psi = LookupTable(g_torque_per_psi, target_rpm);
    float shortfall = desired_torque - baseline;

    float boost_needed = 0.0f;
    if (shortfall > 0.0f && tq_per_psi > 0.1f) {
        boost_needed = shortfall / tq_per_psi;
    }
    if (boost_needed > MAX_BOOST_PSI) boost_needed = MAX_BOOST_PSI;
    ctrl->boost_target = boost_needed;

    float duty = FF_LookupDutyForBoost(target_rpm, boost_needed);

    // Slow trim for steady-state error correction
    if (boost_needed > 0.5f && boost_actual < OVERBOOST_PSI) {
        float error = boost_needed - boost_actual;
        if (error > FF_TRIM_DEADBAND_PSI) {
            ctrl->duty_trim += FF_TRIM_RATE_PER_SEC * dt_sec;
        } else if (error < -FF_TRIM_DEADBAND_PSI) {
            ctrl->duty_trim -= FF_TRIM_RATE_PER_SEC * dt_sec;
        }
        if (ctrl->duty_trim > FF_TRIM_MAX) ctrl->duty_trim = FF_TRIM_MAX;
        if (ctrl->duty_trim < -FF_TRIM_MAX) ctrl->duty_trim = -FF_TRIM_MAX;
    } else if (boost_needed < 0.1f) {
        ctrl->duty_trim *= 0.99f;  // Decay when not boosting
    }

    duty += ctrl->duty_trim;

    // Layered boost protection (proportional backoff, then hard cutoff)
    if (boost_actual > OVERBOOST_PSI) {
        duty = 0.0f;
    } else if (boost_actual > CEILING_PSI) {
        float overage = boost_actual - CEILING_PSI;
        float backoff = overage / (OVERBOOST_PSI - CEILING_PSI);
        duty = duty * (1.0f - backoff);
    }

    if (duty < 0.0f) duty = 0.0f;
    if (duty > 0.95f) duty = 0.95f;

    ctrl->duty = duty;
    return duty;
}

static void CeilingController_Init(CeilingController_t *ctrl) {
    memset(ctrl, 0, sizeof(CeilingController_t));
    ctrl->state = STATE_IDLE;
    ctrl->duty = 0.0f;
    ctrl->safe_duty_limit = CEIL_DUTY_ABS_MAX;  // Start optimistic
}

static const char* CeilingStateToString(int state) {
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
    // Calculate boost target from torque demand
    float na_capability = LookupNATorque(rpm);
    float torque_shortfall = desired_torque - na_capability;
    if (torque_shortfall < TORQUE_DEADBAND_LB_FT) {
        ctrl->boost_target = 0.0f;
    } else {
        ctrl->boost_target = (torque_shortfall - TORQUE_DEADBAND_LB_FT) / CEIL_TORQUE_PER_PSI;
        if (ctrl->boost_target > CEIL_BOOST_PSI) ctrl->boost_target = CEIL_BOOST_PSI;
    }

    // Dead simple control:
    // - Below target: ramp up
    // - Above target: back off
    // - Above ceiling: dump fast
    // - No target: ramp down

    if (ctrl->boost_target < 0.1f) {
        // No boost requested - ramp down
        ctrl->duty -= 2.0f * dt_sec;
        ctrl->state = STATE_IDLE;
    } else if (boost_actual >= CEIL_BOOST_PSI) {
        // EMERGENCY - above ceiling, dump fast
        ctrl->duty -= 5.0f * dt_sec;
        ctrl->state = STATE_EMERGENCY;
    } else if (boost_actual > ctrl->boost_target) {
        // Above target but below ceiling - back off
        ctrl->duty -= 2.0f * dt_sec;
        ctrl->state = STATE_BACKING_OFF;
    } else if (boost_actual < ctrl->boost_target - 1.0f) {
        // Well below target - ramp up
        ctrl->duty += 0.5f * dt_sec;
        ctrl->state = STATE_RAMPING;
    } else {
        // Close to target (within 1 PSI) - hold or small adjustments
        float error = ctrl->boost_target - boost_actual;
        ctrl->duty += error * 0.1f * dt_sec;  // Gentle proportional
        ctrl->state = STATE_HOLDING;
    }

    // Clamp duty
    if (ctrl->duty > CEIL_DUTY_ABS_MAX) ctrl->duty = CEIL_DUTY_ABS_MAX;
    if (ctrl->duty < 0.0f) ctrl->duty = 0.0f;

    return ctrl->duty;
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

// Single-loop PI controller with feedforward: boost error → duty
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

    float target_rate = 0.0f;
    if (dt_sec > 0.001f) {
        target_rate = (ctrl->boost_target_filtered - ctrl->prev_boost_target) / dt_sec;
    }
    ctrl->prev_boost_target = ctrl->boost_target_filtered;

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

    float d_term = 0.0f;
    if (dt_sec > 0.001f) {
        float d_error = (error - ctrl->prev_error_boost) / dt_sec;
        d_term = kd * d_error;
        ctrl->prev_error_boost = error;
    }

    float commanded_cracking = ctrl->boost_target_filtered + p_term + i_term + d_term;
    ctrl->last_d_term = d_term;

    float boost_rate = 0.0f;
    if (dt_sec > 0.001f) {
        boost_rate = (boost_actual_psi - ctrl->prev_boost_actual) / dt_sec;
    }
    ctrl->prev_boost_actual = boost_actual_psi;

    const float ANTICIPATION_DISTANCE = 3.0f;
    const float ANTICIPATION_GAIN = 1.2f;
    if (boost_rate > 0.1f && error > 0.0f && error < ANTICIPATION_DISTANCE) {
        float proximity = 1.0f - (error / ANTICIPATION_DISTANCE);
        float backoff = boost_rate * ANTICIPATION_GAIN * proximity;
        commanded_cracking -= backoff;
    }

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

    ctrl->dome_target_psi = commanded_cracking - spring_psi;

    if (regulator_psi < 0.1f) {
        regulator_psi = 0.1f;
    }
    float duty_pre = (commanded_cracking - spring_psi + regulator_psi) / (2.0f * regulator_psi);
    float duty = duty_pre;

    if (boost_rate > 0.1f && error > 0.0f && error < ANTICIPATION_DISTANCE) {
        float proximity = 1.0f - (error / ANTICIPATION_DISTANCE);
        float duty_backoff = boost_rate * 0.05f * proximity;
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

// Simple outer loop (torque deficit → boost target)
static void ControllerOuter(SimpleController_t *ctrl, float desired_torque, float actual_torque, float rpm, float dt_sec) {
    const float DEADBAND = TORQUE_DEADBAND_LB_FT;
    const float FF_GAIN = FF_TABLE_INITIAL_GAIN;
    const float KP_OUTER = OUTER_PID_KP;

    float torque_target = desired_torque;
    if (g_use_torque_cap && rpm > 0.0f) {
        float cap = LookupTorqueCap((uint16_t)rpm);
        if (cap > 0.0f && torque_target > cap) {
            torque_target = cap;
        }
    }

    float na_capability = LookupNATorque(rpm);
    float shortfall = torque_target - na_capability;
    float boost_ff = 0.0f;
    if (shortfall > DEADBAND && FF_GAIN > 0.1f) {
        boost_ff = (shortfall - DEADBAND) / FF_GAIN;
    }

    float error = torque_target - actual_torque;
    float error_db = 0.0f;
    if (fabsf(error) > DEADBAND) {
        error_db = error - copysignf(DEADBAND, error);
    }

    float pi_trim = 0.0f;
    if (shortfall > DEADBAND) {
        ctrl->integral_torque += error_db * dt_sec;
        if (ctrl->integral_torque > OUTER_PID_I_MAX) ctrl->integral_torque = OUTER_PID_I_MAX;
        if (ctrl->integral_torque < -OUTER_PID_I_MAX) ctrl->integral_torque = -OUTER_PID_I_MAX;
        ctrl->outer_p_term = KP_OUTER * error_db;
        ctrl->outer_i_term = OUTER_PID_KI * ctrl->integral_torque;
        pi_trim = ctrl->outer_p_term + ctrl->outer_i_term;
    } else {
        ctrl->integral_torque = 0.0f;
        ctrl->outer_p_term = 0.0f;
        ctrl->outer_i_term = 0.0f;
    }

    float target = boost_ff + pi_trim;

    if (target > BOOST_SOFT_KNEE_PSI) {
        float t = (target - BOOST_SOFT_KNEE_PSI) / (MAX_BOOST_PSI - BOOST_SOFT_KNEE_PSI);
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        target = BOOST_SOFT_KNEE_PSI + (MAX_BOOST_PSI - BOOST_SOFT_KNEE_PSI) * t * t;
    }

    if (target < 0.0f) target = 0.0f;
    if (target > g_boost_target_ceiling) target = g_boost_target_ceiling;

    // Slew limit boost target to avoid setpoint cliffs
    float max_step = BOOST_TARGET_SLEW_PSI_PER_SEC * dt_sec;
    float delta = target - ctrl->boost_target_psi;
    if (delta > max_step) delta = max_step;
    if (delta < -max_step) delta = -max_step;
    ctrl->boost_target_psi += delta;
}

// Draw a simple ASCII bar
static void draw_bar(int y, int x, const char *label, float value, float max_val, int width) {
    mvprintw(y, x, "%s: ", label);
    int bar_width = (int)((value / max_val) * width);
    if (bar_width < 0) bar_width = 0;
    if (bar_width > width) bar_width = width;

    addch('[');
    for (int i = 0; i < width; i++) {
        if (i < bar_width) {
            addch('=');
        } else {
            addch(' ');
        }
    }
    printw("] %.1f%%", value * 100.0f);
}

// Draw sparkline graph
static void draw_sparkline(int y, int x, int width, int height, RingBuffer_t *buf, float min_val, float max_val) {
    // Y-axis labels
    mvprintw(y, x, "%4.1f |", max_val);
    mvprintw(y + height/2, x, "%4.1f |", (max_val + min_val) / 2.0f);
    mvprintw(y + height, x, "%4.1f |", min_val);

    x += 7;  // Move past labels

    // Draw axes
    for (int i = 0; i <= height; i++) {
        mvaddch(y + i, x - 1, '|');
    }
    for (int i = 0; i < width; i++) {
        mvaddch(y + height, x + i, '-');
    }

    // Plot data
    if (buf->count < 2) return;

    int samples = buf->count < width ? buf->count : width;
    for (int i = 0; i < samples; i++) {
        int data_idx = buf->count - samples + i;
        float val = RingBuffer_Get(buf, data_idx);

        // Normalize to screen coordinates
        float norm = (val - min_val) / (max_val - min_val);
        int plot_y = y + height - (int)(norm * height);

        // Clamp
        if (plot_y < y) plot_y = y;
        if (plot_y > y + height) plot_y = y + height;

        // Draw point
        mvaddch(plot_y, x + i, '*');
    }
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    // Initialize ncurses
    initscr();
    cbreak();
    noecho();
    nodelay(stdscr, TRUE);
    keypad(stdscr, TRUE);
    curs_set(0);

    // Check terminal size
    int max_y, max_x;
    getmaxyx(stdscr, max_y, max_x);
    if (max_y < 35 || max_x < 80) {
        endwin();
        fprintf(stderr, "Terminal too small! Need at least 80x35, got %dx%d\n", max_x, max_y);
        return 1;
    }

    // Initialize simulator
    PlantParams_t params = PlantSim_GetDefaultParams();
    params.rpm_dynamics_enable = true;  // enable RPM dynamics by default
    PlantState_t plant;
    PlantSim_Init(&plant, &params);
    PlantSim_SetRPM(&plant, 3000.0f);
    PlantSim_SetThrottle(&plant, 0.0f);

    // Build feedforward calibration tables from plant model
    FF_BuildCalibration(&params);

    SimpleController_t ctrl = {0};
    CeilingController_t ceil_ctrl;
    CeilingController_Init(&ceil_ctrl);
    FFController_t ff_ctrl = {0};

    enum { MODE_CASCADE, MODE_CEILING, MODE_FEEDFORWARD } mode = MODE_FEEDFORWARD;

    // Historical data buffers
    RingBuffer_t boost_history = {0};
    RingBuffer_t torque_history = {0};
    RingBuffer_t duty_history = {0};

    // Simulation state
    float sim_time = 0.0f;
    float dt_inner = 1.0f / (float)INNER_LOOP_RATE_HZ;
    float dt_outer = 1.0f / (float)OUTER_LOOP_RATE_HZ;
    int outer_counter = 0;
    int outer_divider = INNER_LOOP_RATE_HZ / OUTER_LOOP_RATE_HZ;
    if (outer_divider < 1) outer_divider = 1;

    float time_accel = 1.0f;  // Time acceleration factor
    bool paused = false;
    bool logging = false;
    FILE *log_file = NULL;

    // User inputs
    float user_throttle = 0.0f;
    float user_rpm = 3000.0f;
    bool rpm_freeze = false;

    // Main loop
    struct timespec last_update, now;
    clock_gettime(CLOCK_MONOTONIC, &last_update);

    while (1) {
        // Handle keyboard input
        int ch = getch();
        if (ch == 'q' || ch == 'Q') {
            break;
        } else if (ch == 'w' || ch == 'W') {
            user_throttle = 1.0f;  // WOT (mat the throttle)
        } else if (ch == '0') {
            user_throttle = 0.0f;  // Close throttle
        } else if (ch == KEY_UP) {
            user_throttle += 0.05f;
            if (user_throttle > 1.0f) user_throttle = 1.0f;
        } else if (ch == KEY_DOWN) {
            user_throttle -= 0.05f;
            if (user_throttle < 0.0f) user_throttle = 0.0f;
        } else if (ch == ']' || ch == '}') {
            user_rpm += 100.0f;
            if (user_rpm > 7000.0f) user_rpm = 7000.0f;
        } else if (ch == '[' || ch == '{') {
            user_rpm -= 100.0f;
            if (user_rpm < 1000.0f) user_rpm = 1000.0f;
        } else if (ch == 'c' || ch == 'C') {
            mode = (mode + 1) % 3;
        } else if (ch == 'f' || ch == 'F') {
            rpm_freeze = !rpm_freeze;
            if (rpm_freeze) {
                user_rpm = plant.engine_rpm;
            }
        } else if (ch == ' ') {
            paused = !paused;
        } else if (ch == 'r' || ch == 'R') {
            // Reset simulation
            PlantSim_Init(&plant, &params);
            memset(&ctrl, 0, sizeof(ctrl));
            CeilingController_Init(&ceil_ctrl);
            sim_time = 0.0f;
            outer_counter = 0;
            boost_history.count = 0;
            boost_history.head = 0;
            torque_history.count = 0;
            torque_history.head = 0;
            duty_history.count = 0;
            duty_history.head = 0;
        } else if (ch == 'l' || ch == 'L') {
            // Toggle logging
            if (logging) {
                if (log_file) {
                    fclose(log_file);
                    log_file = NULL;
                }
                logging = false;
            } else {
                log_file = fopen("out/sim_live_log.csv", "w");
                if (log_file) {
                    fprintf(log_file, "time,mode,throttle,rpm,desired_torque,actual_torque,deficit,boost_target,boost_actual,duty,wastegate_pos,dome_top,dome_bot,dome_delta,overboost,ceiling_state,ceiling_rate\n");
                    logging = true;
                }
            }
        } else if (ch == '+' || ch == '=') {
            time_accel *= 2.0f;
            if (time_accel > 16.0f) time_accel = 16.0f;
        } else if (ch == '-' || ch == '_') {
            time_accel /= 2.0f;
            if (time_accel < 0.25f) time_accel = 0.25f;
        }

        // Update simulation
        if (!paused) {
            PlantSim_SetThrottle(&plant, user_throttle);
            if (rpm_freeze) {
                PlantSim_SetRPM(&plant, user_rpm);
            }

            float duty = 0.0f;
            if (mode == MODE_CASCADE) {
                // Outer loop @ 20 Hz
                if (outer_counter++ >= outer_divider) {
                    outer_counter = 0;
                    ControllerOuter(&ctrl, plant.desired_torque_lb_ft, plant.actual_torque_lb_ft, plant.engine_rpm, dt_outer);
                }

                // Overboost recovery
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

                if (!ctrl.in_overboost_recovery) {
                    float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
                    duty = ControllerInner(&ctrl, plant.boost_psi, dome_delta, plant.regulator_psi,
                                           WASTEGATE_SPRING_PSI, dt_inner);
                }
            } else if (mode == MODE_CEILING) {
                duty = CeilingController_Update(&ceil_ctrl, plant.desired_torque_lb_ft,
                                                plant.engine_rpm, plant.boost_psi, dt_inner);
                ctrl.boost_target_psi = ceil_ctrl.boost_target;
            } else {
                duty = FF_Update(&ff_ctrl, plant.desired_torque_lb_ft, plant.engine_rpm, plant.boost_psi, dt_inner);
                ctrl.boost_target_psi = ff_ctrl.boost_target;
            }

            // Step plant
            PlantSim_Step(&plant, &params, duty, dt_inner);
            sim_time += dt_inner;

            // Log to CSV if enabled
            if (logging && log_file) {
                float deficit = fmaxf(0.0f, plant.desired_torque_lb_ft - plant.actual_torque_lb_ft - TORQUE_DEADBAND_LB_FT);
                float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
                float log_boost_target = (mode == MODE_CEILING) ? ceil_ctrl.boost_target : ctrl.boost_target_psi;
                fprintf(log_file, "%.3f,%s,%.3f,%.0f,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%s,%.2f\n",
                       sim_time, mode == MODE_CASCADE ? "CASCADE" : (mode == MODE_CEILING ? "CEILING" : "FEEDFORWARD"),
                       user_throttle, user_rpm,
                       plant.desired_torque_lb_ft, plant.actual_torque_lb_ft, deficit,
                       log_boost_target,
                       plant.boost_psi, duty, plant.wastegate_position,
                       plant.dome_top_psi, plant.dome_bot_psi, dome_delta,
                       ctrl.in_overboost_recovery ? 1 : 0,
                       (mode == MODE_CEILING) ? CeilingStateToString(ceil_ctrl.state) : "-",
                       (mode == MODE_CEILING) ? ceil_ctrl.boost_rate : 0.0f);
            }

            // Update history buffers (every 20ms for higher resolution)
            static int history_counter = 0;
            if (++history_counter >= 2) {
                history_counter = 0;
                RingBuffer_Push(&boost_history, plant.boost_psi);
                RingBuffer_Push(&torque_history, plant.actual_torque_lb_ft);
                RingBuffer_Push(&duty_history, duty);
            }
        }

        // Render UI (at ~20 Hz)
        clock_gettime(CLOCK_MONOTONIC, &now);
        double elapsed = (now.tv_sec - last_update.tv_sec) + (now.tv_nsec - last_update.tv_nsec) / 1e9;
        if (elapsed >= 0.05 / time_accel) {
            last_update = now;

            clear();

            // Header
            mvprintw(0, 0, "=== SpoolTool Live Simulator ===");
            mvprintw(0, 50, "Time: %.2fs", sim_time);
            mvprintw(1, 0, "Speed: %.1fx   %s   %s   Mode: %s",
                    time_accel,
                    paused ? "[PAUSED]" : "[RUNNING]",
                    logging ? "[LOGGING]" : "",
                    mode == MODE_CASCADE ? "CASCADE" : (mode == MODE_CEILING ? "CEILING" : "FEEDFORWARD"));

            // Inputs section
            mvprintw(3, 0, "--- INPUTS ---");
            draw_bar(4, 0, "Throttle", user_throttle, 1.0f, 30);
            mvprintw(5, 0, "RPM: %.0f  %s", rpm_freeze ? user_rpm : plant.engine_rpm,
                     rpm_freeze ? "[FROZEN]" : "[DYNAMIC]");

            // Primary telemetry
            mvprintw(7, 0, "--- TELEMETRY ---");
            mvprintw(8, 0, "Boost:  %.2f PSI  (target: %.2f)  error: %+.2f",
                    plant.boost_psi, ctrl.boost_target_filtered, ctrl.boost_target_filtered - plant.boost_psi);
            mvprintw(9, 0, "Torque: %.0f lbft  (desired: %.0f)  deficit: %.0f",
                    plant.actual_torque_lb_ft, plant.desired_torque_lb_ft,
                    fmaxf(0.0f, plant.desired_torque_lb_ft - plant.actual_torque_lb_ft - TORQUE_DEADBAND_LB_FT));

            float dome_delta = plant.dome_top_psi - plant.dome_bot_psi;
            float duty = (mode == MODE_CEILING) ? ceil_ctrl.duty : (mode == MODE_FEEDFORWARD ? ff_ctrl.duty : ctrl.last_duty_post);
            mvprintw(10, 0, "Duty: %.1f%%   Wastegate: %.2f   Regulator: %.1f PSI",
                    duty * 100.0f, plant.wastegate_position, plant.regulator_psi);
            mvprintw(11, 0, "Domes: Top=%.2f  Bot=%.2f  Delta=%.2f",
                    plant.dome_top_psi, plant.dome_bot_psi, dome_delta);

            if (ctrl.in_overboost_recovery) {
                mvprintw(12, 0, "*** OVERBOOST RECOVERY ***");
            }

            // Controller details
            mvprintw(14, 0, "--- CONTROLLER ---");
            if (mode == MODE_CASCADE) {
                mvprintw(15, 0, "Inner PID:  P=%+.2f  I=%+.2f  D=%+.2f  (error: %+.2f)",
                        ctrl.last_p_term, ctrl.last_i_term, ctrl.last_d_term, ctrl.last_error);
                mvprintw(16, 0, "Outer PID:  P=%+.3f  I=%+.3f",
                        ctrl.outer_p_term, ctrl.outer_i_term);
                mvprintw(17, 0, "Integrals:  Duty=%+.3f  Torque=%+.2f",
                        ctrl.integral_duty, ctrl.integral_torque);
            } else if (mode == MODE_CEILING) {
                mvprintw(15, 0, "Ceiling: target=%.2f  rate=%+.2f",
                        ceil_ctrl.boost_target, ceil_ctrl.boost_rate);
                mvprintw(16, 0, "State: %s  Duty: %.1f%%",
                        CeilingStateToString(ceil_ctrl.state), ceil_ctrl.duty * 100.0f);
                mvprintw(17, 0, "Headroom: %.2f",
                        ceil_ctrl.boost_target - plant.boost_psi);
            } else {
                mvprintw(15, 0, "FF: target_rpm=%.0f  boost_target=%.2f",
                        ff_ctrl.target_rpm, ff_ctrl.boost_target);
                mvprintw(16, 0, "Duty: %.1f%%  Boost: %.2f",
                        ff_ctrl.duty * 100.0f, plant.boost_psi);
                mvprintw(17, 0, "Shortfall: %.1f  NA@rpm: %.1f",
                        plant.desired_torque_lb_ft - plant.actual_torque_lb_ft,
                        LookupNATorque(plant.engine_rpm));
            }

            // Simplified graph
            mvprintw(19, 0, "--- BOOST HISTORY (last 10s) ---");
            draw_sparkline(20, 0, 70, 10, &boost_history, 0.0f, 10.0f);

            // Controls help
            mvprintw(32, 0, "================================================================================");
            mvprintw(33, 0, "W=WOT  0=Idle  UP/DOWN=Throttle  [/]=RPM  F=FreezeRPM  C=CycleMode  SPACE=Pause  R=Reset  L=Log  Q=Quit");

            refresh();
        }

        // Sleep to maintain approximate real-time rate
        usleep((int)(10000.0f / time_accel));  // 10ms base, adjusted by time_accel
    }

    // Cleanup
    if (log_file) fclose(log_file);
    endwin();

    return 0;
}
