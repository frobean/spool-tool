/**
 * UDS Protocol Layer (Ford-specific)
 *
 * Implements Unified Diagnostic Services (ISO 14229-1) over CAN
 * with Ford-specific response IDs and behaviors
 */

#ifndef UDS_H
#define UDS_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Send diagnostic session control (0x10)
 * Switches ECU to extended diagnostic session
 *
 * @return true if ECU responded positively
 */
bool uds_send_session_control(void);

/**
 * Start periodic torque data transmission (0x2A)
 * Requests ECU to broadcast torque data on 0x6A0/0x6A1
 *
 * @return true if ECU accepted the request
 */
bool uds_send_periodic_start(void);

/**
 * Stop periodic torque data transmission (0x2A)
 *
 * @return true if ECU accepted the request
 */
bool uds_send_periodic_stop(void);

/**
 * Define dynamic data identifiers (0x2C)
 * Defines composite torque DIDs used by HPTuners:
 * - 0xF200 -> RPM (from DID 0xF40C, 2 bytes) + desired torque (RAM 0xD000B2, 4 bytes)
 * - 0xF201 -> engine torque (RAM 0xD000B3, 4 bytes)
 *
 * @return true if ECU accepted both DIDs
 */
bool uds_define_torque_dids(void);

/**
 * Send UDS tester present / keepalive (0x3E)
 * Prevents ECU from timing out the diagnostic session
 */
void uds_send_keepalive(void);

#endif // UDS_H
