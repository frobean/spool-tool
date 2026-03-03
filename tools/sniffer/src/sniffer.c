/**
 * STM32 CAN Sniffer - Ford UDS DID Reverse Engineering
 *
 * Native STM32 HAL implementation with UART output
 *
 * Hardware:
 * - STM32F103C8T6 Blue Pill (HiLetgo or similar)
 * - SN65HVD230 CAN transceiver
 * - FT232RL USB-to-TTL adapter (3.3V logic)
 * - CAN_RX: PB8 (remapped from PA11 to keep USB free)
 * - CAN_TX: PB9 (remapped from PA12 to keep USB free)
 * - UART_TX: PA9 → FT232RL RX
 * - UART_RX: PA10 (optional, not used)
 *
 * Power options:
 *   ✓ FT232RL 5V pin → Blue Pill 5V (recommended for development)
 *   ✓ Blue Pill micro-USB connector (power only; UART still via FT232RL)
 *   ✓ 12V from OBD2 Pin 16 → voltage regulator → Blue Pill 5V (production)
 *
 * Upload:
 *   python3 -m platformio run -e can_sniffer --target upload
 *
 * Monitor:
 *   Connect FT232RL to laptop USB, open serial terminal at 115200 baud
 *   Windows: Use device manager to find COM port
 *   Mac/Linux: /dev/ttyUSB0 or /dev/cu.usbserial-*
 */

#include "stm32f1xx_hal.h"
#include "blue_pill_uart.h"
#include "uart_comm.h"
#include "canbus.h"
#include <stdbool.h>

// Statistics
static volatile uint32_t can_overrun_count = 0;
static volatile uint32_t can_frame_count = 0;
static volatile uint32_t can_filtered_count = 0;

// Forward declarations
void SystemClock_Config(void);
void Error_Handler(void);

/**
 * Main entry point
 */
int main(void)
{
    // Initialize HAL
    HAL_Init();

    // Configure system clock (72 MHz)
    SystemClock_Config();

    // Initialize PC13 LED for heartbeat (do this early to see if we're alive)
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // Initialize Blue Pill UART
    blue_pill_uart_init(921600);  // High-speed UART for CAN sniffer output

    // Brief delay for UART to stabilize
    HAL_Delay(100);

    // Send startup banner
    uart_printf("========================================\r\n");
    uart_printf("STM32 CAN Sniffer - Ford UDS DID Capture\r\n");
    uart_printf("========================================\r\n");
    uart_printf("UART Output: 921600 baud\r\n");
    uart_printf("CAN Bus: 500 kbps (PB8/PB9 remapped)\r\n");
    uart_printf("\r\n");

    // Initialize CAN
    canbus_init();

    // CSV header
    uart_printf("Type,Timestamp,ID,IDE,AddrMode,Addr,Len,Payload...\r\n");

    // Main loop
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8] = {0};
    uint32_t last_status_tick = HAL_GetTick();
    uint32_t last_blink_tick = HAL_GetTick();

    while (1)
    {
        uint32_t now = HAL_GetTick();
        // Check if message available in RX FIFO
        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
            if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK) {
                // Determine CAN ID (standard 11-bit vs extended 29-bit)
                uint32_t can_id = (rxHeader.IDE == CAN_ID_STD) ? rxHeader.StdId : rxHeader.ExtId;
                uint8_t is_extended = (rxHeader.IDE == CAN_ID_EXT) ? 1 : 0;

                can_frame_count++;

                // Filter: Only log diagnostic IDs
                // 0x7E0/0x7E8 = Standard OBD request/response
                // 0x6A0/0x6A1 = Ford-specific diagnostic frames
                bool is_target_id = (can_id == 0x7E0u) || (can_id == 0x7E8u) ||
                                     (can_id == 0x6A0u) || (can_id == 0x6A1u);

                if (is_target_id) {
                    uart_printf("RAW,%lu,0x%lX,%u,%u", now, can_id, is_extended, rxHeader.DLC);
                    for (uint8_t i = 0; i < rxHeader.DLC; i++) {
                        uart_printf(",0x%02X", rxData[i]);
                    }
                    uart_printf("\r\n");
                } else {
                    can_filtered_count++;
                }
            }
        }

        // Check for FIFO overrun (indicates CAN RX message loss)
        if (__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_FOV0)) {
            __HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_FOV0);
            can_overrun_count++;
        }

        // Heartbeat LED - blink every 500ms to show we're alive
        if (now - last_blink_tick >= 500) {
            last_blink_tick = now;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }

        // Heartbeat message every 10 seconds
        if (now - last_status_tick >= 10000) {
            last_status_tick = now;
            uint32_t uptime_sec = now / 1000;
            uint32_t uart_overflows = uart_comm_get_overflow_count();
            uart_printf("# HEARTBEAT: uptime=%lus frames=%lu filtered=%lu CAN_overruns=%lu UART_overflows=%lu\r\n",
                       uptime_sec, can_frame_count, can_filtered_count, can_overrun_count, uart_overflows);
        }

        // Process pending UART transmission
        blue_pill_uart_process();
    }
}

/**
 * System Clock Configuration
 * Requires HSE (external crystal) - hard fails if not present
 * Target: 72 MHz SYSCLK, 36 MHz APB1 (required for 500 kbps CAN timing)
 *
 * CRITICAL: CAN bit timing requires APB1 = 36 MHz
 *           If HSE fails, board will blink LED rapidly and halt
 *           No HSI fallback - accurate timing is non-negotiable for CAN
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    // Configure HSE (8 MHz external crystal) - REQUIRED for CAN timing
    // PLL: SYSCLK = 8MHz * 9 = 72 MHz → APB1 = 36 MHz
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;  // 8 MHz * 9 = 72 MHz

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        // HSE failed - this is FATAL for CAN timing
        // Blink LED rapidly to indicate clock failure, then halt
        __HAL_RCC_GPIOC_CLK_ENABLE();
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = GPIO_PIN_13;
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

        // Rapid blink pattern: HSE clock failure
        while (1) {
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            for (volatile uint32_t i = 0; i < BLUE_PILL_LED_BLINK_SHORT; i++);
        }
    }

    // Initialize CPU, AHB and APB buses clocks
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;   // 72 MHz
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;    // 36 MHz (CAN, I2C, TIM2-7)
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;    // 72 MHz (ADC, USART1, TIM1)

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * Error handler - blink LED rapidly to indicate general error
 */
void Error_Handler(void)
{
    // Enable GPIOC clock if not already enabled
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // Configure PC13 as output
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // Fast blink to indicate error
    while (1) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        for (volatile int i = 0; i < BLUE_PILL_LED_BLINK_SHORT; i++);
    }
}

/**
 * SysTick ISR - Required for HAL_Delay()
 */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    // Assert failed - could add debug output here
}
#endif
