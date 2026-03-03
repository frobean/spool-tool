/**
 * UART Communication Module Implementation
 */

#include "uart_comm.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

// Ring buffer for UART transmission (decouples printing from UART TX)
#define RING_BUFFER_SIZE 64
#define MAX_LINE_LENGTH 256

static char ring_buffer[RING_BUFFER_SIZE][MAX_LINE_LENGTH];
static volatile uint16_t ring_head = 0;  // Producer (uart_printf)
static volatile uint16_t ring_tail = 0;  // Consumer (DMA callback)

// DMA transmission state
static volatile bool uart_tx_busy = false;

// Statistics
static volatile uint32_t overflow_count = 0;

// UART and DMA handles (owned by this module)
static UART_HandleTypeDef huart;
static DMA_HandleTypeDef hdma_tx;

// Error handler callback
static uart_comm_error_handler_t error_handler = NULL;

#ifdef UART_COMM_ENABLE_RX
static DMA_HandleTypeDef hdma_rx;

// RX circular buffer for DMA (byte-oriented)
#define RX_DMA_BUFFER_SIZE 256
static uint8_t rx_dma_buffer[RX_DMA_BUFFER_SIZE];
static volatile uint16_t rx_dma_last_pos = 0;

// Line editing buffer
static char line_edit_buffer[MAX_LINE_LENGTH];
static uint16_t line_edit_pos = 0;

// Line received callback
static uart_comm_line_callback_t line_callback = NULL;

// RX enabled flag
static bool rx_enabled = false;
#endif // UART_COMM_ENABLE_RX

/**
 * Call error handler or hang silently if none provided
 */
static void fatal_error(void)
{
    if (error_handler != NULL) {
        error_handler();  // Should not return
    }
    while(1);  // Hang if no handler or if handler returns
}

/**
 * Initialize UART communication module
 * Configures clocks, GPIO, UART peripheral, and DMA
 */
void uart_comm_init(const uart_comm_config_t* config)
{
    // Validate config pointer
    if (config == NULL) {
        fatal_error();  // Can't get error handler if config is NULL
    }

    // Store error handler for use during initialization
    error_handler = config->error_handler;

    // Initialize state
    uart_tx_busy = false;
    ring_head = 0;
    ring_tail = 0;
    overflow_count = 0;
#ifdef UART_COMM_ENABLE_RX
    rx_dma_last_pos = 0;
    line_edit_pos = 0;
    line_callback = NULL;
    rx_enabled = (config->rx_dma_channel != NULL);
#endif

    // Enable AFIO clock (required for alternate functions on STM32F1)
    __HAL_RCC_AFIO_CLK_ENABLE();

    // Enable UART peripheral clock
    if (config->uart_instance == USART1) {
        __HAL_RCC_USART1_CLK_ENABLE();
    } else if (config->uart_instance == USART2) {
        __HAL_RCC_USART2_CLK_ENABLE();
    } else if (config->uart_instance == USART3) {
        __HAL_RCC_USART3_CLK_ENABLE();
    }

    // Enable GPIO clocks based on configured ports
    if (config->tx_port == GPIOA || config->rx_port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    }
    if (config->tx_port == GPIOB || config->rx_port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    }
    if (config->tx_port == GPIOC || config->rx_port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    }

    // Enable DMA clock (determine DMA1 vs DMA2 based on channel)
    if ((uintptr_t)config->tx_dma_channel >= (uintptr_t)DMA1_Channel1 &&
        (uintptr_t)config->tx_dma_channel <= (uintptr_t)DMA1_Channel7) {
        __HAL_RCC_DMA1_CLK_ENABLE();
    }
#ifdef UART_COMM_ENABLE_RX
    if (rx_enabled &&
        (uintptr_t)config->rx_dma_channel >= (uintptr_t)DMA1_Channel1 &&
        (uintptr_t)config->rx_dma_channel <= (uintptr_t)DMA1_Channel7) {
        __HAL_RCC_DMA1_CLK_ENABLE();
    }
#endif

    // Configure GPIO pins for UART
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // TX pin (alternate function push-pull)
    GPIO_InitStruct.Pin = config->tx_pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(config->tx_port, &GPIO_InitStruct);

    // RX pin (input floating) - optional but configure if specified
    if (config->rx_port != NULL && config->rx_pin != 0) {
        GPIO_InitStruct.Pin = config->rx_pin;
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(config->rx_port, &GPIO_InitStruct);
    }

    // Configure UART peripheral
    huart.Instance = config->uart_instance;
    huart.Init.BaudRate = config->baud_rate;
    huart.Init.WordLength = UART_WORDLENGTH_8B;
    huart.Init.StopBits = UART_STOPBITS_1;
    huart.Init.Parity = UART_PARITY_NONE;
    huart.Init.Mode = UART_MODE_TX_RX;
    huart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart) != HAL_OK) {
        fatal_error();  // UART peripheral initialization failed
    }

    // Configure DMA for UART TX
    hdma_tx.Instance = config->tx_dma_channel;
    hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_tx.Init.Mode = DMA_NORMAL;
    hdma_tx.Init.Priority = DMA_PRIORITY_LOW;

    if (HAL_DMA_Init(&hdma_tx) != HAL_OK) {
        fatal_error();  // TX DMA initialization failed
    }

    // Link DMA to UART
    __HAL_LINKDMA(&huart, hdmatx, hdma_tx);

    // NOTE: Application code must enable DMA TX IRQ in NVIC and define
    // the IRQ handler to call uart_comm_dma_tx_irq_handler()
    // See uart_comm.h for example

#ifdef UART_COMM_ENABLE_RX
    // Configure RX DMA if enabled
    if (rx_enabled) {
        hdma_rx.Instance = config->rx_dma_channel;
        hdma_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
        hdma_rx.Init.PeriphInc = DMA_PINC_DISABLE;
        hdma_rx.Init.MemInc = DMA_MINC_ENABLE;
        hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
        hdma_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
        hdma_rx.Init.Mode = DMA_CIRCULAR;  // Circular mode for RX
        hdma_rx.Init.Priority = DMA_PRIORITY_HIGH;  // Higher priority for RX

        if (HAL_DMA_Init(&hdma_rx) != HAL_OK) {
            fatal_error();  // RX DMA initialization failed
        }

        // Link RX DMA to UART
        __HAL_LINKDMA(&huart, hdmarx, hdma_rx);

        // Start RX DMA in circular mode
        HAL_UART_Receive_DMA(&huart, rx_dma_buffer, RX_DMA_BUFFER_SIZE);
    }
#endif // UART_COMM_ENABLE_RX
}

/**
 * Printf-style output to UART
 * Non-blocking - enqueues to ring buffer
 */
bool uart_printf(const char* format, ...)
{
    if (huart.Instance == NULL) {
        return false;  // Not initialized
    }

    // Format string into temporary buffer
    char temp_buffer[MAX_LINE_LENGTH];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(temp_buffer, sizeof(temp_buffer), format, args);
    va_end(args);

    // Check if formatting succeeded and fits in buffer
    if (len <= 0 || len >= sizeof(temp_buffer)) {
        return false;
    }

    // Try to enqueue to ring buffer
    uint16_t next_head = (ring_head + 1) % RING_BUFFER_SIZE;
    if (next_head == ring_tail) {
        // Ring buffer full - drop frame
        overflow_count++;
        return false;
    }

    // Copy to ring buffer
    memcpy(ring_buffer[ring_head], temp_buffer, len + 1);
    ring_head = next_head;

    // Kick off transmission if DMA is idle
    uart_comm_process();

    return true;
}

/**
 * Try to start DMA transmission if data available and DMA idle
 */
void uart_comm_process(void)
{
    // Check if ring buffer has data and DMA is idle
    if (!uart_tx_busy && ring_tail != ring_head && huart.Instance != NULL) {
        uart_tx_busy = true;

        // Start DMA transmission of next frame
        if (HAL_UART_Transmit_DMA(&huart, (uint8_t*)ring_buffer[ring_tail],
                                  strlen(ring_buffer[ring_tail])) != HAL_OK) {
            // DMA start failed (busy/error). Clear flag so we can retry later.
            uart_tx_busy = false;
        }
    }
}

/**
 * HAL callback - called when UART DMA finishes transmitting a frame
 * Call this from HAL_UART_TxCpltCallback() in your main code
 *
 * NOTE: Only call from TxCpltCallback, NOT TxHalfCpltCallback!
 * HAL enables both TC and HT interrupts, but we only want to process full completion.
 */
void uart_comm_tx_complete(void)
{
    // Advance tail (consume frame from ring buffer)
    ring_tail = (ring_tail + 1) % RING_BUFFER_SIZE;
    uart_tx_busy = false;

    // Try to send next frame if available
    uart_comm_process();
}

/**
 * HAL half transfer callback - intentionally do nothing
 * HAL enables Half Transfer interrupts but we don't need them for UART TX
 */
void uart_comm_tx_half_complete(void)
{
    // Do nothing - we only care about full transfer completion
}

/**
 * Get overflow count (frames dropped due to full ring buffer)
 */
uint32_t uart_comm_get_overflow_count(void)
{
    return overflow_count;
}

/**
 * DMA TX IRQ handler - call from your DMA TX channel IRQ handler
 */
void uart_comm_dma_tx_irq_handler(void)
{
    HAL_DMA_IRQHandler(&hdma_tx);
}

/**
 * UART IRQ handler - call from your UART IRQ handler
 * CRITICAL: HAL needs this to process UART TC (Transmission Complete) interrupt
 * Without this, HAL_UART_TxCpltCallback will never be called!
 */
void uart_comm_uart_irq_handler(void)
{
    HAL_UART_IRQHandler(&huart);
}

#ifdef UART_COMM_ENABLE_RX
/**
 * Register callback for received lines
 */
void uart_comm_set_line_handler(uart_comm_line_callback_t callback)
{
    line_callback = callback;
}

/**
 * Process a single received character
 * Handles echo, backspace, and line completion
 */
static void process_rx_char(char ch)
{
    if (ch == '\r' || ch == '\n') {
        // Line complete
        if (line_edit_pos > 0) {
            line_edit_buffer[line_edit_pos] = '\0';
            uart_printf("\r\n");  // Echo newline

            // Call user's line handler
            if (line_callback) {
                line_callback(line_edit_buffer);
            }

            // Reset line buffer for next line
            line_edit_pos = 0;
        }
    } else if (ch == '\b' || ch == 127) {  // Backspace or DEL
        if (line_edit_pos > 0) {
            line_edit_pos--;
            uart_printf("\b \b");  // Erase character on terminal
        }
    } else if (ch >= 32 && ch < 127) {  // Printable ASCII
        if (line_edit_pos < MAX_LINE_LENGTH - 1) {
            line_edit_buffer[line_edit_pos++] = ch;
            uart_printf("%c", ch);  // Echo character
        }
    }
    // Ignore other control characters
}

/**
 * Process received characters from DMA circular buffer
 * Call from main loop if RX enabled
 */
void uart_comm_process_rx(void)
{
    if (!rx_enabled) {
        return;
    }

    // Get current DMA position (how many bytes DMA has written)
    uint16_t dma_pos = RX_DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(&hdma_rx);

    // Process all new bytes since last check
    while (rx_dma_last_pos != dma_pos) {
        char ch = rx_dma_buffer[rx_dma_last_pos];
        process_rx_char(ch);

        // Advance with wraparound
        rx_dma_last_pos = (rx_dma_last_pos + 1) % RX_DMA_BUFFER_SIZE;
    }
}
#endif // UART_COMM_ENABLE_RX
