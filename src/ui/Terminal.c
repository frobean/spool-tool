/**
 * SpoolTool - Serial Terminal UI Implementation
 *
 * Simple command-line interface for Phase A testing
 */

#include "Terminal.h"
#include "hal/HAL.h"
#include "config.h"
#include "control/BoostControl.h"
#include "safety/Safety.h"
#include "sensors/Sensors.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// ============================================================================
// Private State
// ============================================================================

static char g_cmd_buffer[TERMINAL_CMD_BUFFER_SIZE];
static uint8_t g_cmd_index = 0;
static bool g_stream_enabled = false;
static uint32_t g_last_stream_time = 0;

// ============================================================================
// Forward Declarations
// ============================================================================

static void ProcessCommand(const char* cmd);
static void PrintPrompt(void);

// Command handlers
static void Cmd_Help(void);
static void Cmd_Status(void);
static void Cmd_Version(void);
static void Cmd_Mode(const char* args);
static void Cmd_Duty(const char* args);
static void Cmd_Target(const char* args);
static void Cmd_Faults(void);
static void Cmd_Clear(void);
static void Cmd_Limits(void);
static void Cmd_MaxDuty(const char* args);
static void Cmd_InnerPID(const char* args);
static void Cmd_OuterPID(const char* args);
static void Cmd_ResetPID(void);
static void Cmd_Sensors(void);
static void Cmd_SelfTest(void);
static void Cmd_Telemetry(void);
static void Cmd_Stream(const char* args);
static void Cmd_SlewInc(const char* args);
static void Cmd_SlewDec(const char* args);
static void Cmd_SlewStatus(void);
static void Cmd_CSV(void);

// ============================================================================
// Initialization
// ============================================================================

void Terminal_Init(void) {
    // Clear command buffer
    memset(g_cmd_buffer, 0, sizeof(g_cmd_buffer));
    g_cmd_index = 0;
    g_stream_enabled = false;

    // Print banner
    Terminal_PrintBanner();
    PrintPrompt();
}

void Terminal_PrintBanner(void) {
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("========================================\r\n");
    HAL_SerialPrint("   SpoolTool Boost Controller v0.1\r\n");
    HAL_SerialPrint("   Phase A: Safety + PID Baseline\r\n");
    HAL_SerialPrint("========================================\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("WARNING: 700 whp on STOCK INTERNALS\r\n");
    HAL_SerialPrint("Max boost: 7 PSI | Fault threshold: 9 PSI\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("Type 'help' for commands\r\n");
    HAL_SerialPrint("\r\n");
}

// ============================================================================
// Main Loop
// ============================================================================

void Terminal_Update(void) {
    // Check for streaming mode
    if (g_stream_enabled) {
        uint32_t now = HAL_GetMillis();
        if (now - g_last_stream_time >= TELEMETRY_PERIOD_MS) {
            Terminal_PrintStatus();
            g_last_stream_time = now;
        }
    }

    // Process incoming serial data
    while (HAL_SerialAvailable()) {
        char c = HAL_SerialRead();

        // Echo character
        char echo[2] = {c, '\0'};
        HAL_SerialPrint(echo);

        // Handle backspace
        if (c == '\b' || c == 127) {
            if (g_cmd_index > 0) {
                g_cmd_index--;
                g_cmd_buffer[g_cmd_index] = '\0';
                HAL_SerialPrint(" \b");  // Erase character on terminal
            }
            continue;
        }

        // Handle newline (command complete)
        if (c == '\r' || c == '\n') {
            HAL_SerialPrint("\r\n");

            // Process command if not empty
            if (g_cmd_index > 0) {
                g_cmd_buffer[g_cmd_index] = '\0';
                ProcessCommand(g_cmd_buffer);
                g_cmd_index = 0;
                memset(g_cmd_buffer, 0, sizeof(g_cmd_buffer));
            }

            PrintPrompt();
            continue;
        }

        // Add character to buffer
        if (g_cmd_index < TERMINAL_MAX_CMD_LEN - 1) {
            g_cmd_buffer[g_cmd_index++] = c;
        }
    }
}

// ============================================================================
// Command Processing
// ============================================================================

static void ProcessCommand(const char* cmd) {
    // Skip leading whitespace
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    // Empty command
    if (*cmd == '\0') return;

    // Extract command and arguments
    char cmd_name[32] = {0};
    const char* args = NULL;

    // Find first space
    const char* space = strchr(cmd, ' ');
    if (space) {
        size_t len = space - cmd;
        if (len >= sizeof(cmd_name)) len = sizeof(cmd_name) - 1;
        strncpy(cmd_name, cmd, len);
        args = space + 1;
    } else {
        strncpy(cmd_name, cmd, sizeof(cmd_name) - 1);
    }

    // Dispatch command
    if (strcmp(cmd_name, "help") == 0) {
        Cmd_Help();
    } else if (strcmp(cmd_name, "status") == 0) {
        Cmd_Status();
    } else if (strcmp(cmd_name, "version") == 0) {
        Cmd_Version();
    } else if (strcmp(cmd_name, "mode") == 0) {
        Cmd_Mode(args);
    } else if (strcmp(cmd_name, "duty") == 0) {
        Cmd_Duty(args);
    } else if (strcmp(cmd_name, "target") == 0) {
        Cmd_Target(args);
    } else if (strcmp(cmd_name, "faults") == 0) {
        Cmd_Faults();
    } else if (strcmp(cmd_name, "clear") == 0) {
        Cmd_Clear();
    } else if (strcmp(cmd_name, "limits") == 0) {
        Cmd_Limits();
    } else if (strcmp(cmd_name, "maxduty") == 0) {
        Cmd_MaxDuty(args);
    } else if (strcmp(cmd_name, "inner") == 0) {
        Cmd_InnerPID(args);
    } else if (strcmp(cmd_name, "outer") == 0) {
        Cmd_OuterPID(args);
    } else if (strcmp(cmd_name, "reset_pid") == 0) {
        Cmd_ResetPID();
    } else if (strcmp(cmd_name, "sensors") == 0) {
        Cmd_Sensors();
    } else if (strcmp(cmd_name, "selftest") == 0) {
        Cmd_SelfTest();
    } else if (strcmp(cmd_name, "telem") == 0) {
        Cmd_Telemetry();
    } else if (strcmp(cmd_name, "stream") == 0) {
        Cmd_Stream(args);
    } else if (strcmp(cmd_name, "slew_inc") == 0) {
        Cmd_SlewInc(args);
    } else if (strcmp(cmd_name, "slew_dec") == 0) {
        Cmd_SlewDec(args);
    } else if (strcmp(cmd_name, "slew") == 0) {
        Cmd_SlewStatus();
    } else if (strcmp(cmd_name, "csv") == 0) {
        Cmd_CSV();
    } else {
        HAL_SerialPrint("Unknown command: ");
        HAL_SerialPrint(cmd_name);
        HAL_SerialPrint("\r\nType 'help' for available commands\r\n");
    }
}

static void PrintPrompt(void) {
    HAL_SerialPrint("> ");
}

// ============================================================================
// Command Handlers
// ============================================================================

void Terminal_PrintHelp(void) {
    Cmd_Help();
}

static void Cmd_Help(void) {
    HAL_SerialPrint("\r\nAvailable Commands:\r\n");
    HAL_SerialPrint("------------------\r\n");
    HAL_SerialPrint("System:\r\n");
    HAL_SerialPrint("  help              - Show this help\r\n");
    HAL_SerialPrint("  status            - Print system status\r\n");
    HAL_SerialPrint("  version           - Print firmware version\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("Control:\r\n");
    HAL_SerialPrint("  mode <off|manual|boost|cascade>\r\n");
    HAL_SerialPrint("  duty <0-100>      - Set manual duty (%)\r\n");
    HAL_SerialPrint("  target <psi>      - Set boost target\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("Safety:\r\n");
    HAL_SerialPrint("  faults            - List active faults\r\n");
    HAL_SerialPrint("  clear             - Clear faults\r\n");
    HAL_SerialPrint("  limits            - Show safety limits\r\n");
    HAL_SerialPrint("  maxduty <0-100>   - Set max duty (%)\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("PID Tuning:\r\n");
    HAL_SerialPrint("  inner <kp> <ki> <kd>\r\n");
    HAL_SerialPrint("  outer <kp> <ki> <kd>\r\n");
    HAL_SerialPrint("  reset_pid         - Reset PID state\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("Slew Rate Tuning (Empirical):\r\n");
    HAL_SerialPrint("  slew              - Show slew rate status\r\n");
    HAL_SerialPrint("  slew_inc <rate>   - Set increase rate (building boost)\r\n");
    HAL_SerialPrint("  slew_dec <rate>   - Set decrease rate (dumping boost)\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("Sensors:\r\n");
    HAL_SerialPrint("  sensors           - Print sensor readings\r\n");
    HAL_SerialPrint("  selftest          - Run sensor test\r\n");
    HAL_SerialPrint("\r\n");
    HAL_SerialPrint("Telemetry:\r\n");
    HAL_SerialPrint("  telem             - Print telemetry\r\n");
    HAL_SerialPrint("  stream <on|off>   - Stream data @ 10 Hz\r\n");
    HAL_SerialPrint("  csv               - Print CSV (boost,duty_cmd,duty_slew,duty_out,limit)\r\n");
    HAL_SerialPrint("\r\n");
}

void Terminal_PrintStatus(void) {
    Cmd_Status();
}

static void Cmd_Status(void) {
    char buf[128];

    // System state
    SystemState_t state = Safety_GetState();
    const char* state_str = "UNKNOWN";
    switch (state) {
        case STATE_OFF: state_str = "OFF"; break;
        case STATE_INIT: state_str = "INIT"; break;
        case STATE_STANDBY: state_str = "STANDBY"; break;
        case STATE_ACTIVE: state_str = "ACTIVE"; break;
        case STATE_FAULT: state_str = "FAULT"; break;
        case STATE_LOCKOUT: state_str = "LOCKOUT"; break;
    }

    snprintf(buf, sizeof(buf), "State: %s\r\n", state_str);
    HAL_SerialPrint(buf);

    // Control mode
    ControlMode_t mode = BoostControl_GetMode();
    const char* mode_str = "UNKNOWN";
    switch (mode) {
        case CONTROL_MODE_OFF: mode_str = "OFF"; break;
        case CONTROL_MODE_MANUAL: mode_str = "MANUAL"; break;
        case CONTROL_MODE_BOOST_ONLY: mode_str = "BOOST_ONLY"; break;
        case CONTROL_MODE_CASCADE: mode_str = "CASCADE"; break;
    }

    snprintf(buf, sizeof(buf), "Mode: %s\r\n", mode_str);
    HAL_SerialPrint(buf);

    // Sensors
    const SensorReadings_t* sensors = BoostControl_GetSensorReadings();
    snprintf(buf, sizeof(buf), "MAP: %.2f PSI | Reg: %.2f | Dome: %.2f/%.2f\r\n",
             sensors->map_psi,
             sensors->regulator_psi,
             sensors->dome_top_psi,
             sensors->dome_bot_psi);
    HAL_SerialPrint(buf);

    // Control output
    float target = BoostControl_GetBoostTarget();
    float duty = BoostControl_GetDuty();

    snprintf(buf, sizeof(buf), "Target: %.2f PSI | Duty: %.1f%%\r\n",
             target, duty * 100.0f);
    HAL_SerialPrint(buf);

    // Faults
    uint32_t fault_count = Safety_GetTotalFaultCount();
    snprintf(buf, sizeof(buf), "Total Faults: %lu\r\n", fault_count);
    HAL_SerialPrint(buf);
}

static void Cmd_Version(void) {
    HAL_SerialPrint("SpoolTool v0.1 - Phase A Baseline\r\n");
    HAL_SerialPrint("Build: " __DATE__ " " __TIME__ "\r\n");
    HAL_SerialPrint("Target: STM32F103C8T6 Blue Pill\r\n");
}

static void Cmd_Mode(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: mode <off|manual|boost|cascade>\r\n");
        return;
    }

    ControlMode_t mode;
    if (strcmp(args, "off") == 0) {
        mode = CONTROL_MODE_OFF;
    } else if (strcmp(args, "manual") == 0) {
        mode = CONTROL_MODE_MANUAL;
    } else if (strcmp(args, "boost") == 0) {
        mode = CONTROL_MODE_BOOST_ONLY;
    } else if (strcmp(args, "cascade") == 0) {
        mode = CONTROL_MODE_CASCADE;
    } else {
        HAL_SerialPrint("Invalid mode. Use: off, manual, boost, or cascade\r\n");
        return;
    }

    BoostControl_SetMode(mode);
    HAL_SerialPrint("Mode updated\r\n");
}

static void Cmd_Duty(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: duty <0-100>\r\n");
        return;
    }

    float duty_pct = atof(args);
    if (duty_pct < 0.0f || duty_pct > 100.0f) {
        HAL_SerialPrint("Error: Duty must be 0-100\r\n");
        return;
    }

    float duty = duty_pct / 100.0f;
    BoostControl_SetManualDuty(duty);

    char buf[64];
    snprintf(buf, sizeof(buf), "Manual duty set to %.1f%%\r\n", duty_pct);
    HAL_SerialPrint(buf);
}

static void Cmd_Target(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: target <psi>\r\n");
        return;
    }

    float target = atof(args);
    if (target < 0.0f || target > MAX_BOOST_PSI) {
        char buf[64];
        snprintf(buf, sizeof(buf), "Error: Target must be 0-%.1f PSI\r\n", MAX_BOOST_PSI);
        HAL_SerialPrint(buf);
        return;
    }

    BoostControl_SetBoostTarget(target);

    char buf[64];
    snprintf(buf, sizeof(buf), "Boost target set to %.2f PSI\r\n", target);
    HAL_SerialPrint(buf);
}

static void Cmd_Faults(void) {
    HAL_SerialPrint("\r\nActive Faults:\r\n");
    Safety_PrintFaultSummary();
}

static void Cmd_Clear(void) {
    Safety_ClearAllFaults();
    HAL_SerialPrint("Faults cleared\r\n");
}

static void Cmd_Limits(void) {
    char buf[128];

    HAL_SerialPrint("\r\nSafety Limits:\r\n");
    snprintf(buf, sizeof(buf), "Max Boost: %.1f PSI\r\n", MAX_BOOST_PSI);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "Overboost Threshold: %.1f PSI\r\n", OVERBOOST_THRESHOLD_PSI);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "Max Duty (current): %.1f%%\r\n", g_max_duty_cycle * 100.0f);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "Max Duty (absolute): %.1f%%\r\n", MAX_DUTY_CYCLE_ABSOLUTE * 100.0f);
    HAL_SerialPrint(buf);
}

static void Cmd_MaxDuty(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: maxduty <0-100>\r\n");
        return;
    }

    float duty_pct = atof(args);
    if (duty_pct < 0.0f || duty_pct > 100.0f) {
        HAL_SerialPrint("Error: Duty must be 0-100\r\n");
        return;
    }

    float duty = duty_pct / 100.0f;

    // Clamp to absolute maximum
    if (duty > MAX_DUTY_CYCLE_ABSOLUTE) {
        duty = MAX_DUTY_CYCLE_ABSOLUTE;
        HAL_SerialPrint("WARNING: Clamped to absolute maximum\r\n");
    }

    g_max_duty_cycle = duty;

    char buf[64];
    snprintf(buf, sizeof(buf), "Max duty updated to %.1f%%\r\n", g_max_duty_cycle * 100.0f);
    HAL_SerialPrint(buf);
}

static void Cmd_InnerPID(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: inner <kp> <ki> <kd>\r\n");
        return;
    }

    float kp, ki, kd;
    if (sscanf(args, "%f %f %f", &kp, &ki, &kd) != 3) {
        HAL_SerialPrint("Error: Need 3 values (kp, ki, kd)\r\n");
        return;
    }

    BoostControl_SetInnerGains(kp, ki, kd);
}

static void Cmd_OuterPID(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: outer <kp> <ki> <kd>\r\n");
        return;
    }

    float kp, ki, kd;
    if (sscanf(args, "%f %f %f", &kp, &ki, &kd) != 3) {
        HAL_SerialPrint("Error: Need 3 values (kp, ki, kd)\r\n");
        return;
    }

    BoostControl_SetOuterGains(kp, ki, kd);
}

static void Cmd_ResetPID(void) {
    BoostControl_ResetPID();
}

static void Cmd_Sensors(void) {
    SensorReadings_t readings;
    if (Sensors_Read(&readings)) {
        char buf[128];
        snprintf(buf, sizeof(buf), "\r\nSensor Readings:\r\n");
        HAL_SerialPrint(buf);

        snprintf(buf, sizeof(buf), "  MAP:       %.2f PSI\r\n", readings.map_psi);
        HAL_SerialPrint(buf);

        snprintf(buf, sizeof(buf), "  Regulator: %.2f PSI\r\n", readings.regulator_psi);
        HAL_SerialPrint(buf);

        snprintf(buf, sizeof(buf), "  Dome Top:  %.2f PSI\r\n", readings.dome_top_psi);
        HAL_SerialPrint(buf);

        snprintf(buf, sizeof(buf), "  Dome Bot:  %.2f PSI\r\n", readings.dome_bot_psi);
        HAL_SerialPrint(buf);
    } else {
        HAL_SerialPrint("Error reading sensors\r\n");
    }
}

static void Cmd_SelfTest(void) {
    HAL_SerialPrint("Running sensor self-test...\r\n");
    Sensors_SelfTest();
}

static void Cmd_Telemetry(void) {
    BoostControl_PrintTelemetry();
}

static void Cmd_Stream(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: stream <on|off>\r\n");
        return;
    }

    if (strcmp(args, "on") == 0) {
        g_stream_enabled = true;
        g_last_stream_time = HAL_GetMillis();
        HAL_SerialPrint("Streaming enabled @ 10 Hz\r\n");
    } else if (strcmp(args, "off") == 0) {
        g_stream_enabled = false;
        HAL_SerialPrint("Streaming disabled\r\n");
    } else {
        HAL_SerialPrint("Usage: stream <on|off>\r\n");
    }
}

static void Cmd_SlewInc(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: slew_inc <rate>\r\n");
        HAL_SerialPrint("  rate: 0.1 to 10.0 (duty %/sec)\r\n");
        HAL_SerialPrint("  Example: slew_inc 2.5  (250%/sec increase)\r\n");
        return;
    }

    float rate = atof(args);

    // Sanity check
    if (rate < 0.1f || rate > 10.0f) {
        HAL_SerialPrint("Error: Rate must be between 0.1 and 10.0\r\n");
        return;
    }

    g_slew_rate_increase = rate;

    char buf[64];
    snprintf(buf, sizeof(buf), "Slew rate (increase) updated to %.2f (%.0f%%/sec)\r\n",
             g_slew_rate_increase, g_slew_rate_increase * 100.0f);
    HAL_SerialPrint(buf);
}

static void Cmd_SlewDec(const char* args) {
    if (args == NULL) {
        HAL_SerialPrint("Usage: slew_dec <rate>\r\n");
        HAL_SerialPrint("  rate: 0.1 to 10.0 (duty %/sec)\r\n");
        HAL_SerialPrint("  Example: slew_dec 5.0  (500%/sec decrease)\r\n");
        return;
    }

    float rate = atof(args);

    // Sanity check
    if (rate < 0.1f || rate > 10.0f) {
        HAL_SerialPrint("Error: Rate must be between 0.1 and 10.0\r\n");
        return;
    }

    g_slew_rate_decrease = rate;

    char buf[64];
    snprintf(buf, sizeof(buf), "Slew rate (decrease) updated to %.2f (%.0f%%/sec)\r\n",
             g_slew_rate_decrease, g_slew_rate_decrease * 100.0f);
    HAL_SerialPrint(buf);
}

static void Cmd_SlewStatus(void) {
    char buf[128];

    HAL_SerialPrint("\r\nSlew Rate Limiting Status:\r\n");

    snprintf(buf, sizeof(buf), "  Increase (building boost): %.2f (%.0f%%/sec)\r\n",
             g_slew_rate_increase, g_slew_rate_increase * 100.0f);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "    → 0%% to 100%% in %.0f ms\r\n",
             1000.0f / g_slew_rate_increase);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "  Decrease (dumping boost):  %.2f (%.0f%%/sec)\r\n",
             g_slew_rate_decrease, g_slew_rate_decrease * 100.0f);
    HAL_SerialPrint(buf);

    snprintf(buf, sizeof(buf), "    → 100%% to 0%% in %.0f ms\r\n",
             1000.0f / g_slew_rate_decrease);
    HAL_SerialPrint(buf);

    HAL_SerialPrint("\r\nCommands:\r\n");
    HAL_SerialPrint("  slew_inc <rate>  - Set increase rate (slower, building boost)\r\n");
    HAL_SerialPrint("  slew_dec <rate>  - Set decrease rate (faster, dumping boost)\r\n");
    HAL_SerialPrint("\r\nEMPIRICAL TUNING:\r\n");
    HAL_SerialPrint("  1. Apply step duty change (e.g., 30%% → 60%%)\r\n");
    HAL_SerialPrint("  2. Measure dome pressure 10-90%% rise time\r\n");
    HAL_SerialPrint("  3. Set slew rate to match pneumatic response\r\n");
    HAL_SerialPrint("  4. If boost overshoots: decrease slew_inc (slower)\r\n");
    HAL_SerialPrint("  5. If boost dumps too slowly: increase slew_dec (faster)\r\n");
}

static void Cmd_CSV(void) {
    // Print CSV header first
    HAL_SerialPrint("boost_actual,duty_commanded,duty_after_slew,duty_after_limits,dynamic_limit\r\n");

    // Print current data
    BoostControl_PrintCSV();
}
