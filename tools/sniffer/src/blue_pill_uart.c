/**
 * Blue Pill UART Communication Module Implementation
 */

#include "blue_pill_uart.h"
#include "uart_comm.h"
#include "stm32f1xx_hal.h"

// Forward declaration
static void uart_error_handler(void);

/**
 * Initialize Blue Pill UART (USART1)
 *
 * @param baud_rate UART baud rate (e.g., 115200, 921600)
 */
void blue_pill_uart_init(uint32_t baud_rate)
{
    // Pre-configure PA9 (TX) as output HIGH to prevent garbage during clock stabilization
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_SET);  // TX idle = HIGH

    // Configure uart_comm for Blue Pill hardware
    uart_comm_config_t config = {
        .uart_instance = USART1,
        .baud_rate = baud_rate,  // Configurable baud rate
        .tx_port = GPIOA,
        .tx_pin = GPIO_PIN_9,
        .rx_port = GPIOA,
        .rx_pin = GPIO_PIN_10,
        .tx_dma_channel = DMA1_Channel4,
        .rx_dma_channel = NULL,  // RX disabled (TX only)
        .error_handler = uart_error_handler
    };

    uart_comm_init(&config);

    // Enable DMA TX interrupt (USART1_TX on DMA1_Channel4)
    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

    // Enable UART interrupt (CRITICAL: needed for HAL to call TxCpltCallback)
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/**
 * Process UART transmission (drain TX ring buffer)
 */
void blue_pill_uart_process(void)
{
    uart_comm_process();
}

/**
 * UART error handler - fast-fast-long LED pattern on PC13
 * Pattern: 100ms-100ms-400ms (like morse "U" dit-dit-dah)
 * Indicates UART/DMA subsystem initialization failure
 */
static void uart_error_handler(void)
{
    // Enable GPIOC clock if not already enabled
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // Configure PC13 as output
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // Fast-fast-long pattern to indicate UART error
    while (1) {
        // First short blink
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  // LED on (active low)
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_SHORT; i++);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);    // LED off
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_SHORT; i++);

        // Second short blink
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  // LED on
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_SHORT; i++);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);    // LED off
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_SHORT; i++);

        // Long blink
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  // LED on
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_LONG; i++);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);    // LED off
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_LONG; i++);
    }
}

/**
 * DMA1 Channel 4 IRQ Handler (USART1_TX DMA)
 */
void DMA1_Channel4_IRQHandler(void)
{
    uart_comm_dma_tx_irq_handler();
}

/**
 * USART1 IRQ Handler
 * CRITICAL: HAL needs UART TC interrupt to call HAL_UART_TxCpltCallback
 */
void USART1_IRQHandler(void)
{
    uart_comm_uart_irq_handler();
}

/**
 * UART DMA TX Complete Callback
 * Called by HAL when UART DMA finishes transmitting a frame
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uart_comm_tx_complete();
    }
}

/**
 * UART DMA TX Half Complete Callback
 * HAL enables half-transfer interrupts but we don't need them for UART TX
 */
void HAL_UART_TxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uart_comm_tx_half_complete();  // Does nothing - we only care about full completion
    }
}
