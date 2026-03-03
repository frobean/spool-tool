/**
 * UDS Protocol Layer (Ford-specific)
 *
 * Implements Unified Diagnostic Services (ISO 14229-1) over CAN
 */

#include "uds.h"
#include "canbus.h"
#include "uart_comm.h"
#include "stm32f1xx_hal.h"

// UDS CAN IDs
#define UDS_REQUEST_ID   0x7E0    // Client -> ECU
#define UDS_RESPONSE_ID  0x7E8    // ECU -> Client (standard)
#define FORD_RESPONSE_ID 0x242    // ECU -> Client (Ford-specific)

// UDS Services
#define SID_SESSION_CONTROL  0x10
#define SID_PERIODIC_DATA    0x2A
#define SID_DEFINE_DID       0x2C
#define SID_TESTER_PRESENT   0x3E

// Negative Response Codes
#define NRC_RESPONSE_PENDING 0x78

// ============================================================================
// Internal Helper Functions
// ============================================================================

/**
 * Wait for ISO-TP flow control frame (0x30)
 * Used when sending multi-frame UDS messages
 */
static bool wait_for_flow_control(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint32_t id = 0;
    uint8_t data[8] = {0};

    // Loop until timeout, filtering for UDS response IDs only
    while ((HAL_GetTick() - start) < timeout_ms) {
        if (!canbus_receive(&id, data, 10)) {
            continue;  // No frame available, keep waiting
        }

        // Filter: only look at UDS response IDs
        if (id != UDS_RESPONSE_ID && id != FORD_RESPONSE_ID) {
            continue;  // Ignore non-UDS frames (like 0x6A0/0x6A1)
        }

        uart_printf("#DEBUG: FC RX 0x%lX: %02X %02X %02X ...\r\n", id, data[0], data[1], data[2]);

        // Check if it's a flow control frame (PCI 0x30)
        if ((data[0] & 0xF0) == 0x30) {
            return true;
        }
    }

    uart_printf("#WARN: No flow control (timeout)\r\n");
    return false;
}

/**
 * Wait for UDS positive/negative response
 * Handles Ford-specific behaviors:
 * - Accepts both 0x7E8 and 0x242 response IDs
 * - Continues waiting on NRC 0x78 (response pending)
 * - Filters out torque stream frames (0x6A0/0x6A1)
 */
static bool wait_for_uds_response(uint32_t timeout_ms, uint8_t expected_service)
{
    uint32_t start = HAL_GetTick();
    uint32_t id = 0;
    uint8_t data[8] = {0};

    // Loop until timeout, filtering for UDS response IDs only
    while ((HAL_GetTick() - start) < timeout_ms) {
        if (!canbus_receive(&id, data, 10)) {
            continue;  // No frame available, keep waiting
        }

        // Filter: only look at UDS response IDs
        if (id != UDS_RESPONSE_ID && id != FORD_RESPONSE_ID) {
            continue;  // Ignore non-UDS frames (like 0x6A0/0x6A1)
        }

        // Log UDS response
        uart_printf("#DEBUG: RX 0x%lX: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                    id, data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);

        // Check for positive response (service + 0x40)
        uint8_t pci = data[0];
        if ((pci & 0xF0) == 0x00) {  // Single frame
            if (data[1] == (expected_service + 0x40)) {
                uart_printf("#OK: Positive response for service 0x%02X from 0x%lX\r\n", expected_service, id);
                return true;
            } else if (data[1] == 0x7F) {
                // Negative response
                uint8_t nrc = data[3];
                if (nrc == NRC_RESPONSE_PENDING) {
                    // Response Pending - ECU is still processing, keep waiting
                    uart_printf("#INFO: Response pending (NRC 0x78), waiting...\r\n");
                    continue;
                } else {
                    // Real error
                    uart_printf("#ERROR: Negative response! Service=0x%02X, NRC=0x%02X\r\n", data[2], nrc);
                    return false;
                }
            }
        }
        // Ignore other frame types (multi-frame, flow control, etc.) and keep waiting
    }

    uart_printf("#WARN: No response (timeout %lums)\r\n", timeout_ms);
    return false;
}

// ============================================================================
// Public UDS Functions
// ============================================================================

bool uds_send_session_control(void)
{
    uart_printf("#Sending: DiagnosticSessionControl (0x10 0x03)\r\n");
    uint8_t request[8] = {0x02, SID_SESSION_CONTROL, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00};
    if (!canbus_send(UDS_REQUEST_ID, request, 8)) {
        uart_printf("#ERROR: Failed to send session control\r\n");
        return false;
    }
    return wait_for_uds_response(200, SID_SESSION_CONTROL);
}

bool uds_send_periodic_start(void)
{
    uart_printf("#Sending: ReadDataByPeriodicIdentifier (0x2A start)\r\n");
    uint8_t request[8] = {0x04, SID_PERIODIC_DATA, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00};
    if (!canbus_send(UDS_REQUEST_ID, request, 8)) {
        uart_printf("#ERROR: Failed to send periodic start\r\n");
        return false;
    }
    return wait_for_uds_response(200, SID_PERIODIC_DATA);
}

bool uds_send_periodic_stop(void)
{
    uart_printf("#Sending: ReadDataByPeriodicIdentifier (0x2A stop)\r\n");
    uint8_t request[8] = {0x04, SID_PERIODIC_DATA, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00};
    if (!canbus_send(UDS_REQUEST_ID, request, 8)) {
        uart_printf("#ERROR: Failed to send periodic stop\r\n");
        return false;
    }
    return wait_for_uds_response(200, SID_PERIODIC_DATA);
}

bool uds_define_torque_dids(void)
{
    uart_printf("#Sending: DynamicallyDefineDataIdentifier (0x2C clear)\r\n");
    // SF: 2C 03 - Clear all dynamic DIDs
    uint8_t sf_clear[8] = {0x02, SID_DEFINE_DID, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00};
    canbus_send(UDS_REQUEST_ID, sf_clear, 8);
    if (!wait_for_uds_response(200, SID_DEFINE_DID)) {
        return false;
    }
    HAL_Delay(50);

    uart_printf("#Sending: Define DID 0xF200 from DID 0xF40C (RPM)\r\n");
    // FF length 8: 2C 01 F2 00 F4 0C 01 02
    uint8_t ff1[8] = {0x10, 0x08, SID_DEFINE_DID, 0x01, 0xF2, 0x00, 0xF4, 0x0C};
    uint8_t cf1[8] = {0x21, 0x01, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00};
    canbus_send(UDS_REQUEST_ID, ff1, 8);
    if (wait_for_flow_control(100)) {
        canbus_send(UDS_REQUEST_ID, cf1, 8);
        if (!wait_for_uds_response(200, SID_DEFINE_DID)) {
            return false;
        }
    } else {
        uart_printf("#WARN: No flow control for DID 0xF200 (RPM)\r\n");
        return false;
    }
    HAL_Delay(50);

    uart_printf("#Sending: Define DID 0xF200 (desired torque)\r\n");
    // FF length 10: 2C 02 F2 00 14 D0 00 B2 00 04
    uint8_t ff2[8] = {0x10, 0x0A, SID_DEFINE_DID, 0x02, 0xF2, 0x00, 0x14, 0xD0};
    uint8_t cf2[8] = {0x21, 0x00, 0xB2, 0x00, 0x04, 0x00, 0x00, 0x00};
    canbus_send(UDS_REQUEST_ID, ff2, 8);
    if (wait_for_flow_control(100)) {
        canbus_send(UDS_REQUEST_ID, cf2, 8);
        if (!wait_for_uds_response(200, SID_DEFINE_DID)) {
            return false;
        }
    } else {
        uart_printf("#WARN: No flow control for DID 0xF200\r\n");
        return false;
    }
    HAL_Delay(50);

    uart_printf("#Sending: Define DID 0xF201 (engine torque)\r\n");
    // FF length 10: 2C 02 F2 01 14 D0 00 B3 04 04
    uint8_t ff3[8] = {0x10, 0x0A, SID_DEFINE_DID, 0x02, 0xF2, 0x01, 0x14, 0xD0};
    uint8_t cf3[8] = {0x21, 0x00, 0xB3, 0x04, 0x04, 0x00, 0x00, 0x00};
    canbus_send(UDS_REQUEST_ID, ff3, 8);
    if (wait_for_flow_control(100)) {
        canbus_send(UDS_REQUEST_ID, cf3, 8);
        if (!wait_for_uds_response(200, SID_DEFINE_DID)) {
            return false;
        }
    } else {
        uart_printf("#WARN: No flow control for DID 0xF201\r\n");
        return false;
    }

    uart_printf("#OK: Dynamic DIDs configured\r\n");
    return true;
}

void uds_send_keepalive(void)
{
    uint8_t keepalive[8] = {0x01, SID_TESTER_PRESENT, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    canbus_send(UDS_REQUEST_ID, keepalive, 8);
}
