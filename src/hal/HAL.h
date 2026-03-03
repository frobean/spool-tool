/**
 * Hardware Abstraction Layer (HAL)
 *
 * Platform-independent interface for all hardware interactions.
 * Application code must ONLY use these functions - never platform-specific APIs.
 */

#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include <stdbool.h>

// GPIO modes
#define HAL_GPIO_INPUT  0
#define HAL_GPIO_OUTPUT 1
#define HAL_GPIO_INPUT_PULLUP 2

// ============================================================================
// ADC Interface
// ============================================================================

/**
 * Initialize ADC channel
 * @param channel ADC channel number (platform-specific)
 */
void HAL_InitADC(uint8_t channel);

/**
 * Read ADC voltage
 * @param channel ADC channel number
 * @return Voltage in range 0.0 - 3.3V (normalized across all platforms)
 */
float HAL_ReadADC(uint8_t channel);

// ============================================================================
// PWM Interface
// ============================================================================

/**
 * Initialize PWM output
 * @param pin GPIO pin number
 * @param freq Frequency in Hz
 */
void HAL_InitPWM(uint8_t pin, uint16_t freq);

/**
 * Set PWM duty cycle
 * @param pin GPIO pin number
 * @param duty Duty cycle 0.0 (0%) to 1.0 (100%)
 */
void HAL_SetPWM(uint8_t pin, float duty);

// ============================================================================
// CAN/OBD2 Interface
// ============================================================================

/**
 * Initialize CAN bus
 * @param baudrate CAN baudrate (typically 500000 for automotive HS-CAN)
 * @return true if successful
 */
bool HAL_CANInit(uint32_t baudrate);

/**
 * Send CAN message
 * @param id CAN arbitration ID
 * @param data Pointer to data buffer (8 bytes max)
 * @param len Data length (0-8)
 * @return true if sent successfully
 */
bool HAL_CANSend(uint32_t id, uint8_t* data, uint8_t len);

/**
 * Receive CAN message (non-blocking)
 * @param id Pointer to store received arbitration ID
 * @param data Pointer to buffer for received data (8 bytes)
 * @param len Pointer to store received data length
 * @return true if message received
 */
bool HAL_CANReceive(uint32_t* id, uint8_t* data, uint8_t* len);

/**
 * Check if CAN message available
 * @return true if message waiting in receive buffer
 */
bool HAL_CANAvailable();

// ============================================================================
// I2C Interface
// ============================================================================

/**
 * Initialize I2C bus
 */
void HAL_I2CInit();

/**
 * Write data to I2C device
 * @param addr 7-bit I2C address
 * @param data Data buffer
 * @param len Data length
 * @return true if successful
 */
bool HAL_I2CWrite(uint8_t addr, uint8_t* data, uint8_t len);

/**
 * Read data from I2C device
 * @param addr 7-bit I2C address
 * @param data Buffer for received data
 * @param len Number of bytes to read
 * @return true if successful
 */
bool HAL_I2CRead(uint8_t addr, uint8_t* data, uint8_t len);

// ============================================================================
// SPI Interface
// ============================================================================

/**
 * Initialize SPI bus
 * @param speed SPI clock speed in Hz
 */
void HAL_SPIInit(uint32_t speed);

/**
 * Transfer data via SPI (full duplex)
 * @param txData Transmit buffer (can be NULL for read-only)
 * @param rxData Receive buffer (can be NULL for write-only)
 * @param len Transfer length
 */
void HAL_SPITransfer(uint8_t* txData, uint8_t* rxData, uint16_t len);

// ============================================================================
// GPIO Interface
// ============================================================================

/**
 * Initialize GPIO pin
 * @param pin Pin number
 * @param mode HAL_GPIO_INPUT, HAL_GPIO_OUTPUT, or HAL_GPIO_INPUT_PULLUP
 */
void HAL_GPIOInit(uint8_t pin, uint8_t mode);

/**
 * Read GPIO pin state
 * @param pin Pin number
 * @return true if high, false if low
 */
bool HAL_GPIORead(uint8_t pin);

/**
 * Write GPIO pin state
 * @param pin Pin number
 * @param state true for high, false for low
 */
void HAL_GPIOWrite(uint8_t pin, bool state);

// ============================================================================
// Timer/Clock Interface
// ============================================================================

/**
 * Get milliseconds since boot
 * @return Milliseconds
 */
uint32_t HAL_GetMillis();

/**
 * Get microseconds since boot
 * @return Microseconds
 */
uint32_t HAL_GetMicros();

/**
 * Delay in milliseconds
 * @param ms Milliseconds to delay
 */
void HAL_DelayMs(uint32_t ms);

// ============================================================================
// Non-Volatile Storage Interface
// ============================================================================

/**
 * Initialize non-volatile memory (FRAM/EEPROM)
 */
void HAL_NVMInit();

/**
 * Write to non-volatile memory
 * @param address Memory address
 * @param data Data buffer
 * @param len Data length
 * @return true if successful
 */
bool HAL_NVMWrite(uint32_t address, uint8_t* data, uint16_t len);

/**
 * Read from non-volatile memory
 * @param address Memory address
 * @param data Buffer for read data
 * @param len Number of bytes to read
 * @return true if successful
 */
bool HAL_NVMRead(uint32_t address, uint8_t* data, uint16_t len);

// ============================================================================
// Watchdog Interface
// ============================================================================

/**
 * Initialize hardware watchdog timer
 * @param timeout_ms Watchdog timeout in milliseconds
 *                   If not pet within this time, MCU resets
 */
void HAL_WatchdogInit(uint32_t timeout_ms);

/**
 * Pet/refresh the watchdog
 * Call this regularly to prevent watchdog reset
 */
void HAL_WatchdogPet(void);

/**
 * Check if last reset was caused by watchdog
 * @return true if watchdog caused reset, false otherwise
 */
bool HAL_WatchdogCausedReset(void);

// ============================================================================
// Serial/Debug Interface
// ============================================================================

/**
 * Initialize serial/USB debug port
 * @param baudrate Baud rate
 */
void HAL_SerialInit(uint32_t baudrate);

/**
 * Print string to serial
 * @param str Null-terminated string
 */
void HAL_SerialPrint(const char* str);

/**
 * Check if serial data available
 * @return true if data waiting
 */
bool HAL_SerialAvailable();

/**
 * Read character from serial
 * @return Character read
 */
char HAL_SerialRead();

#endif // HAL_H
