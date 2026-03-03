/**
 * Blue Pill UART Communication Module
 * Board-specific wrapper around uart_comm for STM32F103C8T6 Blue Pill
 *
 * Hardware configuration:
 * - UART: USART1 @ 921600 baud
 * - TX: PA9, RX: PA10
 * - DMA: DMA1_Channel4 (TX only)
 * - Error indicator: PC13 LED (fast-fast-long pattern)
 *
 * Usage:
 *   blue_pill_uart_init();     // Setup UART and DMA
 *
 *   while (1) {
 *       uart_printf("Hello\r\n");  // Use uart_comm functions directly
 *       blue_pill_uart_process();  // Call periodically from main loop
 *   }
 */

#ifndef BLUE_PILL_UART_H
#define BLUE_PILL_UART_H

#include <stdint.h>

// Blue Pill PC13 LED blink timing constants (used for error patterns)
// These are approximate and vary with compiler optimization level
#define BLUE_PILL_LED_BLINK_SHORT 100000  // ~100ms at -O0
#define BLUE_PILL_LED_BLINK_LONG  400000  // ~400ms at -O0

/**
 * Initialize Blue Pill UART
 * Configures USART1, DMA, GPIO, and error handling
 * Must be called before using uart_printf()
 *
 * @param baud_rate UART baud rate (e.g., 115200 for sensors, 921600 for high-speed CAN logging)
 */
void blue_pill_uart_init(uint32_t baud_rate);

/**
 * Process UART transmission
 * Call periodically from main loop to drain TX ring buffer
 */
void blue_pill_uart_process(void);

#endif // BLUE_PILL_UART_H
