/**
 * UART Communication Module
 * Provides printf-style output over UART with DMA and ring buffering
 * Optional RX support for building REPL-style serial interfaces
 *
 * USAGE EXAMPLE - TX Only (logging/sniffer):
 *
 *   uart_comm_config_t uart_config = {
 *       .uart_instance = USART1,
 *       .baud_rate = 921600,
 *       .tx_port = GPIOA,
 *       .tx_pin = GPIO_PIN_9,
 *       .rx_port = GPIOA,
 *       .rx_pin = GPIO_PIN_10,
 *       .tx_dma_channel = DMA1_Channel4,
 *       .rx_dma_channel = NULL,  // RX disabled
 *       .error_handler = NULL    // Optional: NULL to hang silently on error
 *   };
 *   uart_comm_init(&uart_config);
 *
 *   // In main loop:
 *   uart_printf("CAN ID: 0x%X, Data: 0x%02X\r\n", can_id, data);
 *   uart_comm_process();  // Drain TX buffer
 *
 * USAGE EXAMPLE - REPL (interactive serial UI):
 *   Requires: -D UART_COMM_ENABLE_RX in build_flags
 *
 *   void handle_command(const char* line) {
 *       if (strcmp(line, "help") == 0) {
 *           uart_printf("Available commands:\r\n");
 *           uart_printf("  help   - Show this help\r\n");
 *           uart_printf("  status - Show system status\r\n");
 *       } else if (strcmp(line, "status") == 0) {
 *           uart_printf("Boost: 15 psi, RPM: 3500\r\n");
 *       } else {
 *           uart_printf("Unknown command: %s\r\n", line);
 *       }
 *       uart_printf("> ");  // Print prompt
 *   }
 *
 *   // In main():
 *   uart_comm_config_t uart_config = {
 *       .uart_instance = USART1,
 *       .baud_rate = 115200,
 *       .tx_port = GPIOA,
 *       .tx_pin = GPIO_PIN_9,
 *       .rx_port = GPIOA,
 *       .rx_pin = GPIO_PIN_10,
 *       .tx_dma_channel = DMA1_Channel4,
 *       .rx_dma_channel = DMA1_Channel5,  // Enable RX
 *       .error_handler = NULL  // Optional
 *   };
 *   uart_comm_init(&uart_config);
 *   uart_comm_set_line_handler(handle_command);
 *   uart_printf("> ");  // Initial prompt
 *
 *   // In main loop:
 *   while (1) {
 *       uart_comm_process_rx();  // Process received input with echo/editing
 *       uart_comm_process();     // Process TX
 *       // ... other tasks
 *   }
 */

#ifndef UART_COMM_H
#define UART_COMM_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>

/**
 * Error handler callback type
 * Called on fatal UART/DMA initialization errors
 * Should not return (typically infinite loop with LED pattern)
 */
typedef void (*uart_comm_error_handler_t)(void);

/**
 * UART configuration structure
 */
typedef struct {
    USART_TypeDef* uart_instance;        // USART1, USART2, etc.
    uint32_t baud_rate;                   // e.g., 921600, 115200
    GPIO_TypeDef* tx_port;                // e.g., GPIOA
    uint16_t tx_pin;                      // e.g., GPIO_PIN_9
    GPIO_TypeDef* rx_port;                // e.g., GPIOA (optional)
    uint16_t rx_pin;                      // e.g., GPIO_PIN_10 (optional)
    DMA_Channel_TypeDef* tx_dma_channel;  // e.g., DMA1_Channel4
    DMA_Channel_TypeDef* rx_dma_channel;  // e.g., DMA1_Channel5 (optional, NULL to disable RX)
    uart_comm_error_handler_t error_handler;  // Called on init errors (NULL = hang silently)
} uart_comm_config_t;

/**
 * Initialize UART communication module
 * Must be called before using uart_printf()
 * Handles all clock enables, GPIO, UART, and DMA configuration
 */
void uart_comm_init(const uart_comm_config_t* config);

/**
 * Printf-style output to UART
 * Non-blocking - enqueues to ring buffer and returns immediately
 * Returns: true if enqueued, false if ring buffer full (frame dropped)
 */
bool uart_printf(const char* format, ...);

/**
 * Try to transmit pending data from ring buffer
 * Called automatically by uart_printf(), but can be called from main loop
 * to ensure data gets sent even when not actively printing
 */
void uart_comm_process(void);

/**
 * HAL callback - must be called from HAL_UART_TxCpltCallback()
 * Handles DMA completion and drains next frame from ring buffer
 */
void uart_comm_tx_complete(void);

/**
 * HAL half-transfer callback - must be called from HAL_UART_TxHalfCpltCallback()
 * Does nothing - we only care about full transfer completion
 */
void uart_comm_tx_half_complete(void);

/**
 * DMA TX IRQ handler - call this from your DMA TX channel IRQ handler
 *
 * After uart_comm_init(), you must:
 *   1. Enable DMA IRQ in NVIC (HAL_NVIC_SetPriority + HAL_NVIC_EnableIRQ)
 *   2. Define your DMA channel's IRQ handler to call this function
 *
 * Example for USART1 TX on DMA1_Channel4:
 *   HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
 *   HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
 *
 *   void DMA1_Channel4_IRQHandler(void) {
 *       uart_comm_dma_tx_irq_handler();
 *   }
 */
void uart_comm_dma_tx_irq_handler(void);

/**
 * UART IRQ handler - call this from your UART IRQ handler
 *
 * CRITICAL: HAL requires UART TC (Transmission Complete) interrupt to call
 * HAL_UART_TxCpltCallback(). Without this, DMA TX will hang after first transmission!
 *
 * After uart_comm_init(), you must:
 *   1. Enable UART IRQ in NVIC (HAL_NVIC_SetPriority + HAL_NVIC_EnableIRQ)
 *   2. Define your UART IRQ handler to call this function
 *
 * Example for USART1:
 *   HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
 *   HAL_NVIC_EnableIRQ(USART1_IRQn);
 *
 *   void USART1_IRQHandler(void) {
 *       uart_comm_uart_irq_handler();
 *   }
 */
void uart_comm_uart_irq_handler(void);

/**
 * Get TX overflow statistics
 * Returns number of frames dropped due to full ring buffer
 */
uint32_t uart_comm_get_overflow_count(void);


#ifdef UART_COMM_ENABLE_RX
/**
 * Line received callback type
 * Called when a complete line (terminated by CR or LF) is received
 */
typedef void (*uart_comm_line_callback_t)(const char* line);

/**
 * Register callback for received lines
 * Pass NULL to disable
 */
void uart_comm_set_line_handler(uart_comm_line_callback_t callback);

/**
 * Process received characters (call from main loop if RX enabled)
 * Handles line editing, echo, and calls line_handler on CR/LF
 */
void uart_comm_process_rx(void);
#endif // UART_COMM_ENABLE_RX

#endif // UART_COMM_H
