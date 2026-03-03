/**
 * UART DMA Test Firmware
 *
 * Tests UART with DMA transmission
 *
 * LED Patterns (PC13):
 * - Slow blink (500ms): DMA transmission SUCCESS
 * - Fast blink (100ms): DMA transmission FAILED
 * - Solid ON: Fatal error (clock/init failed)
 */

#include "stm32f1xx_hal.h"
#include <string.h>
#include <stdbool.h>
#include <stdio.h>

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_tx;
volatile uint8_t dma_complete = 0;

// Save original HAL callbacks
void (*original_xfer_cplt_callback)(DMA_HandleTypeDef *) = NULL;
void (*original_xfer_half_cplt_callback)(DMA_HandleTypeDef *) = NULL;
volatile uint32_t irq_count = 0;
volatile uint32_t tc_irq_count = 0;   // Transfer complete IRQs
volatile uint32_t te_irq_count = 0;   // Transfer error IRQs
volatile uint32_t ht_irq_count = 0;   // Half transfer IRQs
volatile uint32_t tx_cplt_callback_count = 0;     // TxCpltCallback invocations
volatile uint32_t tx_half_cplt_callback_count = 0; // TxHalfCpltCallback invocations
volatile uint32_t dma_xfer_cplt_count = 0;        // DMA XferCpltCallback direct calls
volatile uint32_t dma_xfer_half_cplt_count = 0;   // DMA XferHalfCpltCallback direct calls

void SystemClock_Config(void);
void Error_Handler(void);
void LED_Init(void);
void LED_Blink_Pattern(uint32_t delay_ms);

// Wrapper callbacks to track DMA callback invocations
void DMA_XferCpltCallback_Wrapper(DMA_HandleTypeDef *hdma)
{
    dma_xfer_cplt_count++;
    if (original_xfer_cplt_callback != NULL) {
        original_xfer_cplt_callback(hdma);
    }
}

void DMA_XferHalfCpltCallback_Wrapper(DMA_HandleTypeDef *hdma)
{
    dma_xfer_half_cplt_count++;
    if (original_xfer_half_cplt_callback != NULL) {
        original_xfer_half_cplt_callback(hdma);
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    LED_Init();

    // Enable clocks
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    // Configure PA9 (TX) as alternate function push-pull
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Configure PA10 (RX) as input
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Configure DMA for UART TX (MUST be done before UART init!)
    hdma_tx.Instance = DMA1_Channel4;
    hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_tx.Init.Mode = DMA_NORMAL;
    hdma_tx.Init.Priority = DMA_PRIORITY_LOW;

    if (HAL_DMA_Init(&hdma_tx) != HAL_OK) {
        Error_Handler();
    }

    // Configure UART (115200 baud)
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    // Link DMA to UART (MUST be done before UART init!)
    __HAL_LINKDMA(&huart1, hdmatx, hdma_tx);

    // Enable DMA interrupt BEFORE UART init
    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

    // Enable UART interrupt (for TC - Transmission Complete)
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();  // Solid LED
    }

    // Give UART time to stabilize
    HAL_Delay(100);

    // Test message to send to FT232RL (in RAM, not flash!)
    static char msg_buffer[256];

    uint32_t iteration = 0;

    while (1)
    {
        dma_complete = 0;
        uint32_t irq_before = irq_count;

        // Clear DMA flags for channel 4 before starting
        DMA1->IFCR = DMA_IFCR_CGIF4 | DMA_IFCR_CTCIF4 | DMA_IFCR_CTEIF4;

        // Format diagnostic message
        snprintf(msg_buffer, sizeof(msg_buffer),
                 "\r\n=== Iteration %lu ===\r\n", iteration++);

        // Transmit test message (DMA) - use RAM buffer
        HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart1, (uint8_t*)msg_buffer, strlen(msg_buffer));

        // Install wrapper callbacks to track when DMA callbacks are invoked
        if (original_xfer_cplt_callback == NULL) {
            original_xfer_cplt_callback = hdma_tx.XferCpltCallback;
            original_xfer_half_cplt_callback = hdma_tx.XferHalfCpltCallback;
        }
        hdma_tx.XferCpltCallback = DMA_XferCpltCallback_Wrapper;
        hdma_tx.XferHalfCpltCallback = DMA_XferHalfCpltCallback_Wrapper;

        // Snapshot DMA control/status right after start
        uint32_t ccr_start = DMA1_Channel4->CCR;
        uint32_t cndtr_start = DMA1_Channel4->CNDTR;
        uint32_t cpar = DMA1_Channel4->CPAR;           // Peripheral address
        uint32_t cmar = DMA1_Channel4->CMAR;           // Memory address
        uint32_t uart_sr_start = huart1.Instance->SR;  // UART status register
        uint32_t uart_cr1 = huart1.Instance->CR1;      // Check UE bit
        uint32_t uart_cr3 = huart1.Instance->CR3;      // Check DMAT bit

        uint32_t expected_cpar = (uint32_t)&(huart1.Instance->DR);

        // Wait for DMA to complete (with timeout)
        uint32_t timeout = HAL_GetTick() + 100;  // Shortened to 100ms
        while (!dma_complete && HAL_GetTick() < timeout) {
            // Wait for callback to set flag
        }

        // Capture state BEFORE workaround modifies anything
        uint32_t isr_before_workaround = DMA1->ISR;
        uint32_t cndtr_before_workaround = DMA1_Channel4->CNDTR;
        uint32_t irq_before_workaround = irq_count;
        uint32_t nvic_iser = NVIC->ISER[DMA1_Channel4_IRQn >> 5];  // Check NVIC enabled
        uint32_t nvic_bit = 1 << (DMA1_Channel4_IRQn & 0x1F);

        // NO WORKAROUND NEEDED - UART TC interrupt now fires and calls TxCpltCallback!

        uint32_t isr_after = isr_before_workaround;  // Use pre-workaround value
        uint32_t cndtr_end = cndtr_before_workaround;
        uint32_t irq_after = irq_before_workaround;
        bool nvic_enabled = (nvic_iser & nvic_bit) != 0;
        bool dma_enabled = (ccr_start & DMA_CCR_EN) != 0;
        bool uart_txe_set = (uart_sr_start & USART_SR_TXE) != 0;
        bool uart_ue_set = (uart_cr1 & USART_CR1_UE) != 0;       // UART enabled
        bool uart_dmat_set = (uart_cr3 & USART_CR3_DMAT) != 0;   // DMA TX enabled
        bool cpar_correct = (cpar == expected_cpar);
        bool cmar_correct = (cmar == (uint32_t)msg_buffer);
        bool dma_tcie_set = (ccr_start & DMA_CCR_TCIE) != 0;    // Transfer complete IRQ enabled
        bool tc_flag_set = (isr_after & DMA_ISR_TCIF4) != 0;    // TC flag set in ISR

        // Print diagnostics to UART (use blocking transmit to avoid recursion)
        char diag[768];  // Increased for all the diagnostic info
        int len = snprintf(diag, sizeof(diag),
            "Status: %s\r\n"
            "IRQ count: %lu -> %lu (delta: %lu)\r\n"
            "  TC IRQs: %lu, TE IRQs: %lu, HT IRQs: %lu\r\n"
            "  DMA XferCplt: %lu, DMA XferHalfCplt: %lu\r\n"
            "  TxCpltCallback: %lu, TxHalfCpltCallback: %lu\r\n"
            "UART gState: 0x%02X, RxState: 0x%02X\r\n"
            "DMA State: 0x%02X, XferCpltCallback: 0x%08lX, XferHalfCpltCallback: 0x%08lX\r\n"
            "DMA_ISR: 0x%08lX (TCIF4=%d TEIF4=%d)\r\n"
            "DMA_CCR: 0x%08lX (EN=%d TCIE=%d)\r\n"
            "DMA_CNDTR: %lu -> %lu\r\n"
            "DMA_CPAR: 0x%08lX (expect 0x%08lX) %s\r\n"
            "DMA_CMAR: 0x%08lX (expect 0x%08lX) %s\r\n"
            "UART_SR: 0x%08lX (TXE=%d)\r\n"
            "UART_CR1: 0x%08lX (UE=%d)\r\n"
            "UART_CR3: 0x%08lX (DMAT=%d)\r\n"
            "NVIC enabled: %s\r\n"
            "dma_complete: %d\r\n",
            status == HAL_OK ? "OK" : (status == HAL_BUSY ? "BUSY" : "ERROR"),
            irq_before, irq_after, irq_after - irq_before,
            tc_irq_count, te_irq_count, ht_irq_count,
            dma_xfer_cplt_count, dma_xfer_half_cplt_count,
            tx_cplt_callback_count, tx_half_cplt_callback_count,
            huart1.gState, huart1.RxState,
            hdma_tx.State, (uint32_t)hdma_tx.XferCpltCallback, (uint32_t)hdma_tx.XferHalfCpltCallback,
            isr_after, tc_flag_set, (isr_after & DMA_ISR_TEIF4) != 0,
            ccr_start, dma_enabled, dma_tcie_set,
            cndtr_start, cndtr_end,
            cpar, expected_cpar, cpar_correct ? "OK" : "WRONG",
            cmar, (uint32_t)msg_buffer, cmar_correct ? "OK" : "WRONG",
            uart_sr_start, uart_txe_set,
            uart_cr1, uart_ue_set,
            uart_cr3, uart_dmat_set,
            nvic_enabled ? "YES" : "NO",
            dma_complete
        );

        // Wait a bit for the first DMA to fully complete
        HAL_Delay(50);

        // Send diagnostics using DMA too (test realistic usage)
        dma_complete = 0;
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)diag, len);

        // Wait for diagnostics to complete
        timeout = HAL_GetTick() + 500;
        while (!dma_complete && HAL_GetTick() < timeout);

        // DISTINCTIVE PATTERNS to identify exact state
        if (status != HAL_OK) {
            // HAL_UART_Transmit_DMA failed - different patterns for different errors
            if (status == HAL_BUSY) {
                // UART busy - 1 long blink
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                HAL_Delay(1000);
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                HAL_Delay(500);
            } else if (status == HAL_ERROR) {
                // HAL error - 5 fast blinks
                for (int i = 0; i < 5; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(100);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(100);
                }
                HAL_Delay(500);
            } else {
                // Unknown error - 1 short blink
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                HAL_Delay(200);
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                HAL_Delay(1000);
            }
        } else if (irq_after == irq_before) {
            if (!nvic_enabled) {
                // NVIC not enabled for this IRQ - 15 blinks
                for (int i = 0; i < 15; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(100);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(100);
                }
                HAL_Delay(1000);
            } else if (tc_flag_set) {
                // TC flag set but IRQ not delivered - 5 blinks
                for (int i = 0; i < 5; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(150);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(150);
                }
                HAL_Delay(1000);
            } else if (!dma_enabled) {
                // DMA channel never enabled - 6 blinks
                for (int i = 0; i < 6; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(150);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(150);
                }
                HAL_Delay(1000);
            } else if (cndtr_end == 0) {
                // DMA completed but no TC flag/IRQ - 8 blinks
                for (int i = 0; i < 8; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(150);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(150);
                }
                HAL_Delay(1000);
            } else if (cndtr_end != cndtr_start) {
                // DMA started but did not complete within timeout - 7 blinks
                for (int i = 0; i < 7; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(150);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(150);
                }
                HAL_Delay(1000);
            } else if (!uart_txe_set) {
                // UART TXE not set - DMA waiting for UART - 9 blinks
                for (int i = 0; i < 9; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(150);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(150);
                }
                HAL_Delay(1000);
            } else if (!uart_ue_set) {
                // UART not enabled (UE bit not set) - 10 blinks
                for (int i = 0; i < 10; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(150);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(150);
                }
                HAL_Delay(1000);
            } else if (!uart_dmat_set) {
                // UART DMAT bit not set - DMA request disabled - 11 blinks (fast)
                for (int i = 0; i < 11; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(100);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(100);
                }
                HAL_Delay(1000);
            } else if (!cpar_correct) {
                // DMA peripheral address wrong - 12 blinks
                for (int i = 0; i < 12; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(100);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(100);
                }
                HAL_Delay(1000);
            } else if (!cmar_correct) {
                // DMA memory address wrong - 13 blinks
                for (int i = 0; i < 13; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(100);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(100);
                }
                HAL_Delay(1000);
            } else if (!dma_tcie_set) {
                // DMA TCIE (transfer complete interrupt) not enabled - 14 blinks
                for (int i = 0; i < 14; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(100);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(100);
                }
                HAL_Delay(1000);
            } else {
                // Everything looks good but DMA not transferring - 2 blinks
                for (int i = 0; i < 2; i++) {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                    HAL_Delay(200);
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                    HAL_Delay(200);
                }
                HAL_Delay(1000);
            }
        } else if (!dma_complete) {
            // IRQ fired but callback not called - 3 blinks
            for (int i = 0; i < 3; i++) {
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
                HAL_Delay(200);
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                HAL_Delay(200);
            }
            HAL_Delay(1000);
        } else {
            // Everything worked - single quick blink
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_Delay(50);
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
            HAL_Delay(2000);  // 2 second delay between iterations for readable output
        }
    }
}

void LED_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

void LED_Blink_Pattern(uint32_t delay_ms)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  // LED ON
    HAL_Delay(delay_ms);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);    // LED OFF
    HAL_Delay(delay_ms);
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    // Solid LED ON indicates fatal error
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  // LED ON
    while (1);
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

// DMA interrupt handler
void DMA1_Channel4_IRQHandler(void)
{
    // Count IRQs
    irq_count++;

    // Track which IRQ flags are set
    uint32_t isr = DMA1->ISR;
    if (isr & DMA_ISR_TCIF4) tc_irq_count++;
    if (isr & DMA_ISR_TEIF4) te_irq_count++;
    if (isr & DMA_ISR_HTIF4) ht_irq_count++;

    HAL_DMA_IRQHandler(&hdma_tx);
}

// UART interrupt handler (for TC - Transmission Complete)
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

// UART DMA TX complete callback
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        tx_cplt_callback_count++;
        dma_complete = 1;
    }
}

// UART DMA TX half transfer callback (to debug why TC callback not called)
void HAL_UART_TxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        tx_half_cplt_callback_count++;
        // This should NOT set dma_complete - we only care about full completion
    }
}
