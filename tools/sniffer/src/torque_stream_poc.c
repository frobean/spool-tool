/**
 * Torque Stream POC - Application Layer
 *
 * Initializes UDS torque stream and logs torque/RPM data over UART
 * Demonstrates autonomous Ford ECU torque data acquisition
 */

#include "stm32f1xx_hal.h"
#include "blue_pill_uart.h"
#include "uart_comm.h"
#include "canbus.h"
#include "uds.h"
#include <stdbool.h>
#include <string.h>

// Forward declarations
void SystemClock_Config(void);
void Error_Handler(void);

static void log_banner(void)
{
    uart_printf("#========================================\r\n");
    uart_printf("#Torque Stream POC (UDS 0x2A)\r\n");
    uart_printf("#========================================\r\n");
    uart_printf("#UART Output: 921600 baud\r\n");
    uart_printf("#CAN Bus: 500 kbps (PB8/PB9 remapped)\r\n");
    uart_printf("#========================================\r\n");
}

static void log_data_header(void)
{
    uart_printf("Timestamp,RPM,DesiredBrake,EngineBrake\r\n");
}

/**
 * Main entry point
 */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    // Initialize LED (PC13)
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // Initialize peripherals
    blue_pill_uart_init(921600);  // High-speed UART for CAN logging
    HAL_Delay(100);
    log_banner();

    canbus_init();

    // Initialize UDS torque stream
    uart_printf("#Initializing UDS torque stream...\r\n");
    bool session_ok = uds_send_session_control();
    HAL_Delay(100);

    bool dids_ok = false;
    if (session_ok) {
        dids_ok = uds_define_torque_dids();
        HAL_Delay(100);
    } else {
        uart_printf("#WARN: Session control failed, trying without it...\r\n");
    }

    bool periodic_ok = uds_send_periodic_start();
    HAL_Delay(100);

    if (periodic_ok) {
        uart_printf("#SUCCESS: Torque stream started!\r\n");
        log_data_header();
    } else {
        uart_printf("#ERROR: Failed to start torque stream\r\n");
        uart_printf("#       Waiting for external trigger (HPTuners)...\r\n");
    }

    // Main loop - receive and log torque data
    uint32_t last_keepalive = HAL_GetTick();
    uint32_t last_blink = HAL_GetTick();
    uint32_t last_rx = HAL_GetTick();
    uint32_t last_emit = 0;

    float last_rpm = 0.0f;
    float last_desired = 0.0f;
    float last_engine_scaled = 0.0f;
    const float nm_to_lbft = 0.73756f;

    bool have_desired = false;
    bool have_engine = false;
    bool have_rpm = false;
    bool stream_ever_started = false;

    while (1) {
        uint32_t now = HAL_GetTick();

        // Process incoming CAN frames
        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
            CAN_RxHeaderTypeDef rxHeader = {0};
            uint8_t rxData[8] = {0};
            if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK) {
                uint32_t can_id = (rxHeader.IDE == CAN_ID_STD) ? rxHeader.StdId : rxHeader.ExtId;

                // 0x6A0: RPM + Desired Torque
                if (can_id == 0x6A0 && rxHeader.DLC == 8) {
                    uint16_t rpm_raw = (uint16_t)((rxData[1] << 8) | rxData[2]);
                    last_rpm = rpm_raw * 0.25f;

                    float desired_nm;
                    memcpy(&desired_nm, &rxData[3], sizeof(float));
                    last_desired = desired_nm * nm_to_lbft;

                    have_rpm = true;
                    have_desired = true;
                    last_rx = now;
                    stream_ever_started = true;
                }
                // 0x6A1: Engine Torque
                else if (can_id == 0x6A1 && rxHeader.DLC == 8) {
                    float engine_nm;
                    memcpy(&engine_nm, &rxData[1], sizeof(float));
                    last_engine_scaled = engine_nm * nm_to_lbft;

                    have_engine = true;
                    last_rx = now;
                    stream_ever_started = true;
                }
            }
        }

        // Emit data when we have complete set (throttle to 5ms)
        if (have_rpm && have_desired && have_engine) {
            if (now - last_emit >= 5) {
                last_emit = now;
                uart_printf("%lu,%.2f,%.2f,%.2f\r\n",
                            now, last_rpm, last_desired, last_engine_scaled);
            }
            have_desired = false;
            have_engine = false;
        }

        // Send tester present / keepalive every 2 seconds
        if (now - last_keepalive >= 2000) {
            last_keepalive = now;
            uds_send_keepalive();
        }

        // Retry periodic start if no data for 5 seconds (but only if stream never started)
        // Once the stream has successfully started, don't retry - it could interfere
        if (!stream_ever_started && (now - last_rx >= 5000)) {
            last_rx = now;
            uart_printf("#WARN: No torque data for 5s, retrying periodic start...\r\n");
            if (uds_send_periodic_start()) {
                uart_printf("#OK: Periodic start retry succeeded\r\n");
            }
        }

        // Blink LED
        if (now - last_blink >= 500) {
            last_blink = now;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }

        blue_pill_uart_process();
    }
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

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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
    while (1) {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_Delay(100);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
        HAL_Delay(100);
    }
}

/**
 * SysTick ISR - Required for HAL_Delay()/HAL_GetTick()
 */
void SysTick_Handler(void)
{
    HAL_IncTick();
}
