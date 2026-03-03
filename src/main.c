/**
 * SpoolTool - Intelligent Boost Controller
 * Main entry point
 *
 * STM32F103C8T6 Blue Pill - Native STM32 HAL implementation
 * Phase A: Safety + PID Baseline
 */

#include "stm32f1xx_hal.h"
#include "hal/HAL.h"
#include "config.h"
#include "safety/Safety.h"
#include "control/BoostControl.h"
#include "ui/Terminal.h"

#ifdef USE_USB_FS
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#endif

// Forward declarations
void SystemClock_Config(void);
#ifdef USE_USB_FS
void USB_Init(void);
#endif

// Global configuration (defined in config.h as extern, initialized here)
float g_max_duty_cycle = MAX_DUTY_CYCLE_INITIAL;
float g_slew_rate_increase = MAX_DUTY_SLEW_RATE_INCREASE_PER_SEC;
float g_slew_rate_decrease = MAX_DUTY_SLEW_RATE_DECREASE_PER_SEC;

int main(void)
{
    // Reset of all peripherals, Initializes the Flash interface and the Systick
    HAL_Init();

    // Configure the system clock (includes USB clock)
    SystemClock_Config();

#ifdef USE_USB_FS
    // Initialize USB CDC (native USB serial)
    USB_Init();

    // Give USB time to enumerate
    HAL_Delay(1000);
#endif

    // Initialize HAL (serial communication)
    // For USB builds, this is a no-op; USB CDC already initialized
    HAL_SerialInit(SERIAL_BAUD_RATE);

    // Initialize subsystems
    Safety_Init();          // Safety system + watchdog
    BoostControl_Init();    // PID controllers + sensors
    Terminal_Init();        // Serial terminal UI

    HAL_SerialPrint("[MAIN] Initialization complete\r\n");
    HAL_SerialPrint("[MAIN] System ready - control loop starting\r\n\r\n");

    // Main loop timing
    uint32_t last_inner_loop = HAL_GetMillis();

    while (1)
    {
        uint32_t now = HAL_GetMillis();

        // Inner control loop @ 100 Hz (10ms period)
        if (now - last_inner_loop >= INNER_LOOP_PERIOD_MS) {
            last_inner_loop = now;

            // Update inner PID loop (boost → duty)
            // This also reads sensors and updates safety system
            BoostControl_UpdateInner();
        }

        // Process serial terminal commands (non-blocking)
        Terminal_Update();

        // TODO Phase B: Add outer loop (torque → boost target)
        // TODO Phase B: Add OBD2/UDS communication for torque data
    }
}

/**
  * @brief System Clock Configuration
  * Configures to 72 MHz from 8 MHz HSE crystal (Blue Pill)
  * USB clock: 48 MHz from PLL / 1.5
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    /** Initializes the RCC Oscillators
     * HSE = 8 MHz (Blue Pill crystal)
     * PLL: SYSCLK = 8MHz * 9 = 72 MHz
     * USB: 72 MHz / 1.5 = 48 MHz (required for USB Full Speed)
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;  // 8 MHz * 9 = 72 MHz
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;   // 72 MHz
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;    // 36 MHz (CAN, I2C, TIM2-7)
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;    // 72 MHz (ADC, USART1, TIM1)

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }

#ifdef USE_USB_FS
    /** Configure USB clock: 72 MHz / 1.5 = 48 MHz */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
    PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
        Error_Handler();
    }
#endif
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    /* User can add their own implementation to report the HAL error */
    __disable_irq();
    while (1)
    {
        // Infinite loop on error
    }
}

#ifdef USE_USB_FS
/**
  * @brief  USB Device Initialization
  * @retval None
  */
USBD_HandleTypeDef hUsbDeviceFS;

void USB_Init(void)
{
    // Initialize USB Device Library
    if (USBD_Init(&hUsbDeviceFS, &FS_Desc, DEVICE_FS) != USBD_OK) {
        Error_Handler();
    }

    // Register CDC class
    if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK) {
        Error_Handler();
    }

    // Register CDC interface callbacks
    if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_Interface_fops_FS) != USBD_OK) {
        Error_Handler();
    }

    // Start USB device
    if (USBD_Start(&hUsbDeviceFS) != USBD_OK) {
        Error_Handler();
    }
}
#endif

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* User can add their own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
}
#endif /* USE_FULL_ASSERT */
