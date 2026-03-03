/**
 * SpoolTool - Safety System Implementation
 *
 * CRITICAL CODE - PROTECTS $15K ENGINE
 *
 * Every function in this file exists to prevent catastrophic overboost
 * Test thoroughly before running on engine
 */

#include "Safety.h"
#include "hal/HAL.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

// ============================================================================
// GLOBAL STATE
// ============================================================================

// System state
static SystemState_t g_system_state = STATE_OFF;
static uint32_t g_state_entry_time = 0;

// Fault tracking
static FaultInfo_t g_faults[FAULT_COUNT];

// Sensor validation state
static SensorValidation_t g_sensor_validation;

// Overboost detection
static uint32_t g_overboost_start_time = 0;
static bool g_overboost_sustained = false;

// Lockout tracking
static uint32_t g_fault_window_start = 0;
static uint32_t g_critical_faults_in_window = 0;

// Watchdog reset flag
static bool g_watchdog_reset_detected = false;

// ============================================================================
// FAULT SEVERITY AND MESSAGES
// ============================================================================

static const struct {
    FaultType_t type;
    FaultSeverity_t severity;
    const char* message;
} FAULT_DEFINITIONS[FAULT_COUNT] = {
    {FAULT_NONE,                    SEVERITY_NONE,      "No fault"},

    // Critical faults
    {FAULT_OVERBOOST,               SEVERITY_CRITICAL,  "OVERBOOST - Exceeded 9 PSI threshold"},
    {FAULT_MAP_SENSOR_RANGE,        SEVERITY_CRITICAL,  "MAP sensor out of range"},
    {FAULT_MAP_SENSOR_STUCK,        SEVERITY_CRITICAL,  "MAP sensor stuck"},
    {FAULT_CROSS_SENSOR_MISMATCH,   SEVERITY_CRITICAL,  "MAP/Dome sensor mismatch"},
    {FAULT_BARO_SENSOR_RANGE,       SEVERITY_CRITICAL,  "Barometric sensor out of range"},

    // Warning faults
    {FAULT_REGULATOR_LOW,           SEVERITY_WARNING,   "Pneumatic supply pressure low"},
    {FAULT_REGULATOR_HIGH,          SEVERITY_WARNING,   "Pneumatic supply pressure high"},
    {FAULT_DOME_TOP_RANGE,          SEVERITY_WARNING,   "Dome top sensor out of range"},
    {FAULT_DOME_BOT_RANGE,          SEVERITY_WARNING,   "Dome bottom sensor out of range"},
    {FAULT_DOME_TOP_STUCK,          SEVERITY_WARNING,   "Dome top sensor stuck"},
    {FAULT_DOME_BOT_STUCK,          SEVERITY_WARNING,   "Dome bottom sensor stuck"},
    {FAULT_TORQUE_DATA_STALE,       SEVERITY_WARNING,   "OBD2 torque data stale"},

    // System faults
    {FAULT_WATCHDOG_RESET,          SEVERITY_CRITICAL,  "System reset by watchdog"}
};

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================

static void SetFault(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return;

    FaultInfo_t* f = &g_faults[fault];

    if (!f->active) {
        // First occurrence of this fault
        f->active = true;
        f->timestamp = HAL_GetMillis();
        f->count++;

        // Log to serial
        char msg[128];
        snprintf(msg, sizeof(msg), "[FAULT] %s (count=%lu)\r\n",
                 f->message, (unsigned long)f->count);
        HAL_SerialPrint(msg);

        // Track critical faults for lockout
        if (f->severity == SEVERITY_CRITICAL) {
            uint32_t now = HAL_GetMillis();

            // Reset window if enough time passed
            if (now - g_fault_window_start > FAULT_LOCKOUT_WINDOW_MS) {
                g_fault_window_start = now;
                g_critical_faults_in_window = 0;
            }

            g_critical_faults_in_window++;

            // Check for lockout
            if (g_critical_faults_in_window >= MAX_FAULT_COUNT) {
                HAL_SerialPrint("[LOCKOUT] Too many critical faults - POWER CYCLE REQUIRED\r\n");
                g_system_state = STATE_LOCKOUT;
            } else {
                g_system_state = STATE_FAULT;
            }
        }
    }
}

static void ClearFaultInternal(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return;

    FaultInfo_t* f = &g_faults[fault];
    if (f->active) {
        f->active = false;
        HAL_SerialPrint("[INFO] Fault cleared: ");
        HAL_SerialPrint(f->message);
        HAL_SerialPrint("\r\n");
    }
}

static void SetState(SystemState_t new_state) {
    if (new_state != g_system_state) {
        g_system_state = new_state;
        g_state_entry_time = HAL_GetMillis();

        const char* state_names[] = {
            "OFF", "INIT", "STANDBY", "ACTIVE", "FAULT", "LOCKOUT"
        };

        char msg[64];
        snprintf(msg, sizeof(msg), "[STATE] %s\r\n", state_names[new_state]);
        HAL_SerialPrint(msg);
    }
}

// ============================================================================
// SENSOR VALIDATION
// ============================================================================

static bool ValidateSensorRange(float value, float min, float max, FaultType_t fault) {
    if (value < min || value > max) {
        SetFault(fault);
        return false;
    }
    return true;
}

static bool ValidateSensorStuck(float current, float* last, uint32_t* timer, FaultType_t fault) {
    uint32_t now = HAL_GetMillis();

    // Check if value changed
    if (fabsf(current - *last) > SENSOR_STUCK_TOLERANCE_PSI) {
        *timer = now;  // Reset stuck timer
        *last = current;
        return true;
    }

    // Value hasn't changed - check timeout
    if (now - *timer > SENSOR_STUCK_TIMEOUT_MS) {
        SetFault(fault);
        return false;
    }

    return true;  // Not stuck yet, but hasn't changed
}

static bool ValidateSensors(const SensorReadings_t* sensors) {
    bool all_ok = true;

    // Range validation
    all_ok &= ValidateSensorRange(sensors->map_psi,
                                   MAP_SENSOR_MIN_PSI,
                                   MAP_SENSOR_MAX_PSI,
                                   FAULT_MAP_SENSOR_RANGE);

    all_ok &= ValidateSensorRange(sensors->ambient_psi,
                                   BARO_SENSOR_MIN_PSI,
                                   BARO_SENSOR_MAX_PSI,
                                   FAULT_BARO_SENSOR_RANGE);

    all_ok &= ValidateSensorRange(sensors->regulator_psi,
                                   REGULATOR_MIN_PSI,
                                   REGULATOR_MAX_PSI,
                                   sensors->regulator_psi < REGULATOR_MIN_PSI ?
                                       FAULT_REGULATOR_LOW : FAULT_REGULATOR_HIGH);

    all_ok &= ValidateSensorRange(sensors->dome_top_psi,
                                   DOME_PRESSURE_MIN_PSI,
                                   DOME_PRESSURE_MAX_PSI,
                                   FAULT_DOME_TOP_RANGE);

    all_ok &= ValidateSensorRange(sensors->dome_bot_psi,
                                   DOME_PRESSURE_MIN_PSI,
                                   DOME_PRESSURE_MAX_PSI,
                                   FAULT_DOME_BOT_RANGE);

    // Stuck sensor detection (only for MAP - critical)
    all_ok &= ValidateSensorStuck(sensors->map_psi,
                                   &g_sensor_validation.map_last_value,
                                   &g_sensor_validation.map_stuck_timer,
                                   FAULT_MAP_SENSOR_STUCK);

    // Optional: Stuck detection for dome sensors (warnings only)
    ValidateSensorStuck(sensors->dome_top_psi,
                       &g_sensor_validation.dome_top_last_value,
                       &g_sensor_validation.dome_top_stuck_timer,
                       FAULT_DOME_TOP_STUCK);

    ValidateSensorStuck(sensors->dome_bot_psi,
                       &g_sensor_validation.dome_bot_last_value,
                       &g_sensor_validation.dome_bot_stuck_timer,
                       FAULT_DOME_BOT_STUCK);

    // Cross-sensor validation
    // If gauge boost shows high boost but dome ΔP is negative, sensors disagree
    float delta_p = sensors->dome_top_psi - sensors->dome_bot_psi;
    if (sensors->boost_gauge_psi > CROSS_CHECK_BOOST_THRESHOLD_PSI &&
        delta_p < CROSS_CHECK_DELTA_P_THRESHOLD_PSI) {
        SetFault(FAULT_CROSS_SENSOR_MISMATCH);
        all_ok = false;
    }

    return all_ok;
}

// ============================================================================
// OVERBOOST DETECTION
// ============================================================================

static bool CheckOverboost(const SensorReadings_t* sensors) {
    uint32_t now = HAL_GetMillis();

    if (sensors->boost_gauge_psi > OVERBOOST_THRESHOLD_PSI) {
        // Above threshold
        if (g_overboost_start_time == 0) {
            // First time over threshold
            g_overboost_start_time = now;
        } else if (now - g_overboost_start_time >= OVERBOOST_DURATION_MS) {
            // Sustained overboost - CRITICAL FAULT
            if (!g_overboost_sustained) {
                g_overboost_sustained = true;
                SetFault(FAULT_OVERBOOST);

                char msg[128];
                snprintf(msg, sizeof(msg),
                         "[CRITICAL] OVERBOOST: %.1f PSI gauge (threshold=%.1f PSI)\r\n",
                         sensors->boost_gauge_psi, OVERBOOST_THRESHOLD_PSI);
                HAL_SerialPrint(msg);
            }
            return false;  // FAULTED
        }
    } else {
        // Below threshold - clear tracking
        g_overboost_start_time = 0;
        g_overboost_sustained = false;
    }

    return true;  // OK
}

// ============================================================================
// PUBLIC API
// ============================================================================

void Safety_Init(void) {
    // Initialize fault tracking
    memset(g_faults, 0, sizeof(g_faults));

    for (int i = 0; i < FAULT_COUNT; i++) {
        g_faults[i].type = FAULT_DEFINITIONS[i].type;
        g_faults[i].severity = FAULT_DEFINITIONS[i].severity;
        g_faults[i].message = FAULT_DEFINITIONS[i].message;
    }

    // Initialize sensor validation
    memset(&g_sensor_validation, 0, sizeof(g_sensor_validation));
    g_sensor_validation.map_stuck_timer = HAL_GetMillis();
    g_sensor_validation.dome_top_stuck_timer = HAL_GetMillis();
    g_sensor_validation.dome_bot_stuck_timer = HAL_GetMillis();

    // Check if this was a watchdog reset
    g_watchdog_reset_detected = HAL_WatchdogCausedReset();
    if (g_watchdog_reset_detected) {
        HAL_SerialPrint("[WARNING] System was reset by watchdog!\r\n");
        SetFault(FAULT_WATCHDOG_RESET);
    }

    // Initialize watchdog (must pet within WATCHDOG_TIMEOUT_MS)
    HAL_WatchdogInit(WATCHDOG_TIMEOUT_MS);

    // Initial state
    SetState(STATE_INIT);

    HAL_SerialPrint("[SAFETY] Safety system initialized\r\n");
    HAL_SerialPrint("[SAFETY] Max duty cycle: ");
    char msg[32];
    snprintf(msg, sizeof(msg), "%.0f%%\r\n", g_max_duty_cycle * 100.0f);
    HAL_SerialPrint(msg);
}

bool Safety_Update(const SensorReadings_t* sensors, bool torque_stale) {
    // Update torque staleness fault
    if (torque_stale) {
        SetFault(FAULT_TORQUE_DATA_STALE);
    } else {
        ClearFaultInternal(FAULT_TORQUE_DATA_STALE);
    }

    // Don't process if locked out
    if (g_system_state == STATE_LOCKOUT) {
        return false;
    }

    // Validate sensors
    bool sensors_ok = ValidateSensors(sensors);

    // Check overboost (most critical check)
    bool boost_ok = CheckOverboost(sensors);

    // Determine if safe to control
    bool safe = sensors_ok && boost_ok;

    // Update state machine
    if (!safe) {
        if (g_system_state != STATE_FAULT) {
            SetState(STATE_FAULT);
        }
    } else {
        // Clear warning faults that auto-recover
        for (int i = 0; i < FAULT_COUNT; i++) {
            if (g_faults[i].active && g_faults[i].severity == SEVERITY_WARNING) {
                // Check if condition still exists, if not, clear
                // This is simplified - real implementation would check each condition
                // For now, we rely on SetFault() being called if condition persists
            }
        }

        // Transition from fault to standby if recoverable
        if (g_system_state == STATE_FAULT) {
            bool has_critical_fault = false;
            for (int i = 0; i < FAULT_COUNT; i++) {
                if (g_faults[i].active && g_faults[i].severity == SEVERITY_CRITICAL) {
                    has_critical_fault = true;
                    break;
                }
            }

            if (!has_critical_fault) {
                // Wait for recovery cooldown
                uint32_t time_in_fault = HAL_GetMillis() - g_state_entry_time;
                if (time_in_fault > FAULT_RECOVERY_COOLDOWN_MS) {
                    SetState(STATE_STANDBY);
                }
            }
        }
    }

    // Pet watchdog if system is healthy
    if (safe && g_system_state != STATE_FAULT) {
        Safety_PetWatchdog();
    }

    return safe;
}

SystemState_t Safety_GetState(void) {
    return g_system_state;
}

bool Safety_IsFaultActive(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return false;
    return g_faults[fault].active;
}

const FaultInfo_t* Safety_GetFaultInfo(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return NULL;
    return &g_faults[fault];
}

bool Safety_ClearFault(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return false;

    FaultInfo_t* f = &g_faults[fault];

    // Can't clear if still active or if lockout
    if (g_system_state == STATE_LOCKOUT) {
        HAL_SerialPrint("[ERROR] Cannot clear fault - system locked out\r\n");
        return false;
    }

    // Can't clear critical faults while they're still triggering
    if (f->severity == SEVERITY_CRITICAL && f->active) {
        HAL_SerialPrint("[ERROR] Cannot clear critical fault while condition exists\r\n");
        return false;
    }

    ClearFaultInternal(fault);
    return true;
}

void Safety_ClearAllFaults(void) {
    for (int i = 0; i < FAULT_COUNT; i++) {
        if (g_faults[i].severity == SEVERITY_WARNING) {
            ClearFaultInternal((FaultType_t)i);
        }
    }
    HAL_SerialPrint("[INFO] All clearable faults cleared\r\n");
}

void Safety_ForceFault(FaultType_t fault, const char* reason) {
    SetFault(fault);
    if (reason) {
        HAL_SerialPrint("[FAULT] Forced: ");
        HAL_SerialPrint(reason);
        HAL_SerialPrint("\r\n");
    }
}

float Safety_ClampDuty(float requested_duty) {
    // If faulted, always return 0
    if (g_system_state == STATE_FAULT || g_system_state == STATE_LOCKOUT) {
        return 0.0f;
    }

    // Clamp to configured max
    if (requested_duty > g_max_duty_cycle) {
        requested_duty = g_max_duty_cycle;
    }

    // Clamp to absolute hardware max
    if (requested_duty > MAX_DUTY_CYCLE_ABSOLUTE) {
        requested_duty = MAX_DUTY_CYCLE_ABSOLUTE;
    }

    // Clamp to valid range
    if (requested_duty < 0.0f) requested_duty = 0.0f;
    if (requested_duty > 1.0f) requested_duty = 1.0f;

    return requested_duty;
}

void Safety_PetWatchdog(void) {
    HAL_WatchdogPet();
}

bool Safety_WasWatchdogReset(void) {
    bool was_reset = g_watchdog_reset_detected;
    g_watchdog_reset_detected = false;  // Clear flag
    return was_reset;
}

FaultSeverity_t Safety_GetFaultSeverity(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return SEVERITY_NONE;
    return FAULT_DEFINITIONS[fault].severity;
}

const char* Safety_GetFaultMessage(FaultType_t fault) {
    if (fault >= FAULT_COUNT) return "Unknown fault";
    return FAULT_DEFINITIONS[fault].message;
}

uint32_t Safety_GetTotalFaultCount(void) {
    uint32_t total = 0;
    for (int i = 0; i < FAULT_COUNT; i++) {
        total += g_faults[i].count;
    }
    return total;
}

uint32_t Safety_GetTimeInState(void) {
    return HAL_GetMillis() - g_state_entry_time;
}

void Safety_PrintFaultSummary(void) {
    HAL_SerialPrint("\r\n=== FAULT SUMMARY ===\r\n");

    bool any_active = false;
    for (int i = 0; i < FAULT_COUNT; i++) {
        if (g_faults[i].active) {
            any_active = true;
            char msg[128];
            snprintf(msg, sizeof(msg), "[%s] %s (count=%lu)\r\n",
                     g_faults[i].severity == SEVERITY_CRITICAL ? "CRITICAL" : "WARNING",
                     g_faults[i].message,
                     (unsigned long)g_faults[i].count);
            HAL_SerialPrint(msg);
        }
    }

    if (!any_active) {
        HAL_SerialPrint("No active faults\r\n");
    }

    char msg[64];
    snprintf(msg, sizeof(msg), "Total faults: %lu\r\n",
             (unsigned long)Safety_GetTotalFaultCount());
    HAL_SerialPrint(msg);
    HAL_SerialPrint("=====================\r\n\r\n");
}
