/**
 * SpoolTool - Serial Terminal UI
 *
 * Command-line interface for testing, tuning, and debugging
 * via USB serial connection (115200 baud)
 *
 * Phase A: Simple text-based commands
 * Future: Consider adding binary protocol for data logging
 */

#ifndef TERMINAL_H
#define TERMINAL_H

#include <stdint.h>
#include <stdbool.h>

// ============================================================================
// TERMINAL CONFIGURATION
// ============================================================================

/**
 * Maximum command line length
 */
#define TERMINAL_MAX_CMD_LEN    64

/**
 * Command buffer size
 */
#define TERMINAL_CMD_BUFFER_SIZE 128

// ============================================================================
// TERMINAL API
// ============================================================================

/**
 * Initialize terminal
 * - Sets up serial communication
 * - Prints welcome banner
 */
void Terminal_Init(void);

/**
 * Process incoming serial data
 * - Call this from main loop
 * - Reads serial input, parses commands
 * - Non-blocking
 */
void Terminal_Update(void);

/**
 * Print help text
 * - Lists all available commands
 */
void Terminal_PrintHelp(void);

/**
 * Print system status
 * - Sensor readings
 * - Control state
 * - Fault status
 */
void Terminal_PrintStatus(void);

/**
 * Print welcome banner
 */
void Terminal_PrintBanner(void);

// ============================================================================
// AVAILABLE COMMANDS (for reference)
// ============================================================================

/*
System Commands:
  help              - Show this help message
  status            - Print system status
  version           - Print firmware version
  reset             - Reset microcontroller

Control Commands:
  mode <off|manual|boost|cascade>  - Set control mode
  duty <0-100>      - Set manual duty cycle (%)
  target <psi>      - Set boost target (PSI)
  start             - Start control (enter ACTIVE state)
  stop              - Stop control (enter STANDBY)

Safety Commands:
  faults            - List active faults
  clear             - Clear all clearable faults
  limits            - Show current safety limits
  maxduty <0-100>   - Update max duty cycle limit (%)

PID Tuning:
  inner <kp> <ki> <kd>   - Set inner PID gains
  outer <kp> <ki> <kd>   - Set outer PID gains
  reset_pid              - Reset PID integrators

Sensors:
  sensors           - Print raw sensor readings
  selftest          - Run sensor self-test
  cal <ch> <vmin> <vmax> <psimax>  - Update sensor calibration

Telemetry:
  telem             - Print detailed telemetry
  stream <on|off>   - Enable/disable continuous streaming (10 Hz)
*/

#endif // TERMINAL_H
