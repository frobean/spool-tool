/**
 * Pressure Logger Firmware
 *
 * Reads four analog pressure sensors on PA0-PA3 and logs voltages/PSI over UART.
 * Uses USART1 (PA9/PA10) to avoid conflicts with ADC pins (PA2/PA3).
 */

#include "stm32f1xx_hal.h"
#include "HAL.h"
#include "blue_pill_uart.h"
#include "uart_comm.h"

// Forward declarations
void SystemClock_Config(void);
void Error_Handler(void);

// ADC channel mapping (PA0-PA3)
// PA0: MAP sensor (3-bar absolute, not installed yet)
// PA1: Regulator pressure (pneumatic 0-30 PSI)
// PA2: Top dome pressure (pneumatic 0-30 PSI)
// PA3: Bottom dome pressure (pneumatic 0-30 PSI)
#define ADC_MAP_CHANNEL ADC_CHANNEL_0
#define ADC_REG_CHANNEL ADC_CHANNEL_1
#define ADC_TOP_CHANNEL ADC_CHANNEL_2
#define ADC_BOT_CHANNEL ADC_CHANNEL_3

// Voltage divider configuration (10k series, 20k to ground)
static const float kDividerRatio = 20.0f / (10.0f + 20.0f);  // 10k/20k divider = 0.6667

// Sensor voltage range (standard 0.5-4.5V ratiometric)
static const float kSensorVMin = 0.5f;
static const float kSensorVMax = 4.5f;

// Sensor pressure ranges (depends on which sensor)
// PA1, PA2, PA3: 0-30 PSI sensors (pneumatic system)
// PA0: MAP sensor (NOT INSTALLED YET - will be 3-bar ~44 PSIA when added)
static const float kSensorPsiMax_Pneumatic = 30.0f;   // For dome/reg sensors
static const float kSensorPsiMax_MAP = 44.0f;         // For MAP sensor (3-bar absolute)

static float adc_to_sensor_voltage(float adc_v)
{
    if (kDividerRatio <= 0.0f) {
        return 0.0f;
    }
    return adc_v / kDividerRatio;
}

static float sensor_voltage_to_psi(float sensor_v, float psi_max)
{
    float v = sensor_v - kSensorVMin;
    float span = kSensorVMax - kSensorVMin;
    if (span <= 0.0f) {
        return 0.0f;
    }
    if (v < 0.0f) {
        v = 0.0f;
    } else if (v > span) {
        v = span;
    }
    return (v / span) * psi_max;
}

static void log_banner(void)
{
    uart_printf("#========================================\r\n");
    uart_printf("#Pressure Logger (PA0-PA3)\r\n");
    uart_printf("#========================================\r\n");
    uart_printf("#UART Output: 115200 baud\r\n");
    uart_printf("#Divider: 10k/20k (ratio %.4f)\r\n", kDividerRatio);
    uart_printf("#Sensors: 0.5-4.5V ratiometric\r\n");
    uart_printf("#  PA0 (MAP): 0-44 PSIA (not installed)\r\n");
    uart_printf("#  PA1-3 (Pneumatic): 0-30 PSI\r\n");
    uart_printf("#========================================\r\n");
}

static void log_header(void)
{
    uart_printf("ms,map_v,reg_v,top_v,bot_v,map_psi,reg_psi,top_psi,bot_psi\r\n");
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();  // Must configure clock for correct UART baud rate

    // Initialize LED (PC13)
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  // LED off (active low)

    // Initialize UART
    blue_pill_uart_init(115200);  // Use standard baud rate for sensor logging
    HAL_Delay(100);

    // Initialize ADC channels (PA0-PA3)
    HAL_InitADC(ADC_MAP_CHANNEL);
    HAL_InitADC(ADC_REG_CHANNEL);
    HAL_InitADC(ADC_TOP_CHANNEL);
    HAL_InitADC(ADC_BOT_CHANNEL);

    // Fast blink on startup (proves firmware is running)
    for (int i = 0; i < 10; i++) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(100);
    }
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  // LED off

    log_banner();
    log_header();

    // Oversampling configuration
    #define OVERSAMPLE_COUNT 10  // 10x oversampling: sample at 100 Hz, output at 10 Hz

    uint32_t last_sample = 0;
    uint32_t last_output = 0;
    uint32_t last_blink = 0;

    // Accumulator buffers for oversampling
    float acc_map = 0.0f;
    float acc_reg = 0.0f;
    float acc_top = 0.0f;
    float acc_bot = 0.0f;
    uint32_t sample_count = 0;

    // Main logging loop with oversampling
    while (1) {
        uint32_t now = HAL_GetTick();

        // Sample at high rate (100 Hz = every 10 ms for 10x oversampling)
        if (now - last_sample >= (100 / OVERSAMPLE_COUNT)) {
            last_sample = now;

            // Read ADC channels and accumulate
            acc_map += HAL_ReadADC(ADC_MAP_CHANNEL);
            acc_reg += HAL_ReadADC(ADC_REG_CHANNEL);
            acc_top += HAL_ReadADC(ADC_TOP_CHANNEL);
            acc_bot += HAL_ReadADC(ADC_BOT_CHANNEL);
            sample_count++;

            // Output averaged result at 10 Hz (every 100 ms)
            if (sample_count >= OVERSAMPLE_COUNT) {
                // Average the accumulated samples
                float adc_v_map = acc_map / OVERSAMPLE_COUNT;
                float adc_v_reg = acc_reg / OVERSAMPLE_COUNT;
                float adc_v_top = acc_top / OVERSAMPLE_COUNT;
                float adc_v_bot = acc_bot / OVERSAMPLE_COUNT;

                // Reset accumulators
                acc_map = 0.0f;
                acc_reg = 0.0f;
                acc_top = 0.0f;
                acc_bot = 0.0f;
                sample_count = 0;

                // Convert to sensor voltages (account for voltage divider)
                float sensor_v_map = adc_to_sensor_voltage(adc_v_map);
                float sensor_v_reg = adc_to_sensor_voltage(adc_v_reg);
                float sensor_v_top = adc_to_sensor_voltage(adc_v_top);
                float sensor_v_bot = adc_to_sensor_voltage(adc_v_bot);

                // Convert to PSI (different ranges for MAP vs pneumatic sensors)
                float psi_map = sensor_voltage_to_psi(sensor_v_map, kSensorPsiMax_MAP);
                float psi_reg = sensor_voltage_to_psi(sensor_v_reg, kSensorPsiMax_Pneumatic);
                float psi_top = sensor_voltage_to_psi(sensor_v_top, kSensorPsiMax_Pneumatic);
                float psi_bot = sensor_voltage_to_psi(sensor_v_bot, kSensorPsiMax_Pneumatic);

                // Log CSV data
                uart_printf("%lu,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f\r\n",
                           now,
                           sensor_v_map, sensor_v_reg, sensor_v_top, sensor_v_bot,
                           psi_map, psi_reg, psi_top, psi_bot);
            }
        }

        // Heartbeat LED at 1 Hz
        if (now - last_blink >= 1000) {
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
    // Slow blink pattern indicates a fatal error
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    while (1) {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_Delay(200);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
        HAL_Delay(200);
    }
}

/**
 * SysTick ISR - Required for HAL_Delay()/HAL_GetTick()
 */
void SysTick_Handler(void)
{
    HAL_IncTick();
}
