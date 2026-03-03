/**
 * CAN Bus Hardware Abstraction Layer
 *
 * Low-level CAN interface for STM32F103 (Blue Pill)
 * Configured for 500 kbps on PB8/PB9 (remapped)
 */

#ifndef CANBUS_H
#define CANBUS_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

// Global CAN handle (defined in canbus.c)
extern CAN_HandleTypeDef hcan1;

/**
 * Initialize CAN1 peripheral
 * - 500 kbps bitrate
 * - PB8 (RX) / PB9 (TX) - remapped pins
 * - Accept-all filter
 */
void canbus_init(void);

/**
 * Send a CAN frame (standard ID)
 *
 * @param std_id CAN standard identifier (11-bit)
 * @param data Pointer to data bytes
 * @param len Data length (0-8 bytes)
 * @return true if message queued successfully
 */
bool canbus_send(uint32_t std_id, const uint8_t *data, uint8_t len);

/**
 * Receive a CAN frame with timeout
 *
 * @param std_id Pointer to store received CAN ID
 * @param data Buffer for received data (must be at least 8 bytes)
 * @param timeout_ms Maximum time to wait in milliseconds
 * @return true if frame received, false on timeout
 */
bool canbus_receive(uint32_t *std_id, uint8_t *data, uint32_t timeout_ms);

#endif // CANBUS_H
