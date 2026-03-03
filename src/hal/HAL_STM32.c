/**
 * HAL Implementation for STM32F103C8T6 Blue Pill
 *
 * Native STM32 HAL implementation - no Arduino dependencies
 * Uses USB CDC for serial communication (no USB-UART adapter needed)
 */

#ifdef PLATFORM_STM32

#include "HAL.h"
#include "stm32f1xx_hal.h"
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

#ifdef USE_USB_FS
#include "usbd_cdc_if.h"
#endif

// ============================================================================
// Private handles for STM32 peripherals
// ============================================================================

static I2C_HandleTypeDef hi2c1;     // I2C for FRAM and sensors
static SPI_HandleTypeDef hspi1;     // SPI for display
static ADC_HandleTypeDef hadc1;     // ADC for pressure sensors

// Forward declarations (defined in main.c)
extern void Error_Handler(void);

// Watchdog handle
static IWDG_HandleTypeDef hiwdg;

// ============================================================================
// Timer/Clock Interface
// ============================================================================

uint32_t HAL_GetMillis() {
    return HAL_GetTick();
}

uint32_t HAL_GetMicros() {
    // Approximate microseconds using SysTick
    // SysTick runs at SystemCoreClock (72 MHz)
    uint32_t ms = HAL_GetTick();
    uint32_t st = SysTick->VAL;
    uint32_t pending = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) ? 1 : 0;

    // Calculate microseconds
    // SysTick counts down from LOAD to 0
    uint32_t load = SysTick->LOAD;
    uint32_t us = ms * 1000 + ((load - st) * 1000) / load;

    if (pending) {
        us += 1000;
    }

    return us;
}

void HAL_DelayMs(uint32_t ms) {
    HAL_Delay(ms);
}

// ============================================================================
// GPIO Interface
// ============================================================================

void HAL_GPIOInit(uint8_t pin, uint8_t mode) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // Determine GPIO port and pin number
    // Pin encoding: Port A = 0-15, Port B = 16-31, Port C = 32-47, etc.
    GPIO_TypeDef* port;
    uint16_t pin_num;

    if (pin < 16) {
        port = GPIOA;
        pin_num = 1 << pin;
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (pin < 32) {
        port = GPIOB;
        pin_num = 1 << (pin - 16);
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (pin < 48) {
        port = GPIOC;
        pin_num = 1 << (pin - 32);
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else {
        return;  // Invalid pin
    }

    GPIO_InitStruct.Pin = pin_num;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    switch (mode) {
        case HAL_GPIO_INPUT:
            GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
            break;
        case HAL_GPIO_OUTPUT:
            GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
            GPIO_InitStruct.Pull = GPIO_NOPULL;
            break;
        case HAL_GPIO_INPUT_PULLUP:
            GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
            GPIO_InitStruct.Pull = GPIO_PULLUP;
            break;
        default:
            return;
    }

    HAL_GPIO_Init(port, &GPIO_InitStruct);
}

bool HAL_GPIORead(uint8_t pin) {
    GPIO_TypeDef* port;
    uint16_t pin_num;

    if (pin < 16) {
        port = GPIOA;
        pin_num = 1 << pin;
    } else if (pin < 32) {
        port = GPIOB;
        pin_num = 1 << (pin - 16);
    } else if (pin < 48) {
        port = GPIOC;
        pin_num = 1 << (pin - 32);
    } else {
        return false;
    }

    return (HAL_GPIO_ReadPin(port, pin_num) == GPIO_PIN_SET);
}

void HAL_GPIOWrite(uint8_t pin, bool state) {
    GPIO_TypeDef* port;
    uint16_t pin_num;

    if (pin < 16) {
        port = GPIOA;
        pin_num = 1 << pin;
    } else if (pin < 32) {
        port = GPIOB;
        pin_num = 1 << (pin - 16);
    } else if (pin < 48) {
        port = GPIOC;
        pin_num = 1 << (pin - 32);
    } else {
        return;
    }

    HAL_GPIO_WritePin(port, pin_num, state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// ============================================================================
// Watchdog Interface
// ============================================================================

/**
 * STM32F1 Independent Watchdog (IWDG) Configuration
 *
 * IWDG runs from LSI oscillator (~40 kHz, can vary 30-60 kHz)
 * Timeout = (Prescaler / LSI_freq) * Reload
 *
 * For 50ms timeout:
 * - Prescaler = 4
 * - Reload = (0.05 * 40000) / 4 = 500
 *
 * Actual timeout range with LSI variation:
 * - Min (60 kHz): 33ms
 * - Typical (40 kHz): 50ms
 * - Max (30 kHz): 67ms
 * This is acceptable - we pet every 10ms, so plenty of margin
 */

void HAL_WatchdogInit(uint32_t timeout_ms) {
    // Calculate prescaler and reload value for desired timeout
    // LSI nominal frequency: 40 kHz
    const uint32_t LSI_FREQ = 40000;

    uint32_t prescaler_value;
    uint32_t reload_value;

    // Try prescaler values to find best fit
    // Prescaler options: 4, 8, 16, 32, 64, 128, 256
    const uint32_t prescaler_options[] = {4, 8, 16, 32, 64, 128, 256};
    const uint32_t prescaler_codes[] = {
        IWDG_PRESCALER_4,
        IWDG_PRESCALER_8,
        IWDG_PRESCALER_16,
        IWDG_PRESCALER_32,
        IWDG_PRESCALER_64,
        IWDG_PRESCALER_128,
        IWDG_PRESCALER_256
    };

    bool found = false;
    for (int i = 0; i < 7; i++) {
        reload_value = (LSI_FREQ * timeout_ms) / (1000 * prescaler_options[i]);
        if (reload_value <= 0xFFF) {  // 12-bit counter max
            prescaler_value = prescaler_codes[i];
            found = true;
            break;
        }
    }

    if (!found) {
        // Timeout too long, use maximum
        prescaler_value = IWDG_PRESCALER_256;
        reload_value = 0xFFF;
    }

    // Initialize IWDG
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = prescaler_value;
    hiwdg.Init.Reload = reload_value;

    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        Error_Handler();
    }

    // Watchdog is now running and must be pet regularly
}

void HAL_WatchdogPet(void) {
    HAL_IWDG_Refresh(&hiwdg);
}

bool HAL_WatchdogCausedReset(void) {
    // Check RCC reset status register
    // IWDGRSTF bit indicates independent watchdog reset
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        // Clear the flag
        __HAL_RCC_CLEAR_RESET_FLAGS();
        return true;
    }
    return false;
}

// ============================================================================
// Serial/Debug Interface (UART2 on PA2/PA3)
// ============================================================================

void HAL_SerialInit(uint32_t baudrate) {
#ifdef USE_USB_FS
    // USB CDC is initialized separately in main.c via USB_Init()
    // This function is a no-op for USB CDC builds
    // Baudrate parameter ignored (USB CDC handles its own speed)
    (void)baudrate;
#else
    // Enable clocks
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    // Configure GPIO pins for UART2
    // PA2: UART2_TX (alternate function push-pull)
    // PA3: UART2_RX (input floating)
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // TX pin
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // RX pin
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Configure UART
    static UART_HandleTypeDef huart2;
    huart2.Instance = USART2;
    huart2.Init.BaudRate = baudrate;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
#endif
}

void HAL_SerialPrint(const char* str) {
#ifdef USE_USB_FS
    // Use USB CDC for output with basic retry on BUSY
    uint8_t result;
    uint8_t retries = 10;  // Try up to 10 times

    do {
        result = CDC_Transmit_FS((uint8_t*)str, strlen(str));
        if (result == USBD_OK) {
            return;  // Success
        }
        // If busy, wait a bit and retry
        if (result == USBD_BUSY && retries > 0) {
            HAL_Delay(1);  // 1ms delay
            retries--;
        } else {
            break;  // Give up after retries exhausted or other error
        }
    } while (retries > 0);

    // If we get here, transmission failed after retries
    // For a boost controller, dropping telemetry is acceptable
#else
    // Use UART for output
    static UART_HandleTypeDef huart2;
    HAL_UART_Transmit(&huart2, (uint8_t*)str, strlen(str), HAL_MAX_DELAY);
#endif
}

bool HAL_SerialAvailable() {
#ifdef USE_USB_FS
    // Check USB CDC RX circular buffer
    return CDC_RxAvailable() > 0;
#else
    static UART_HandleTypeDef huart2;
    return __HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE);
#endif
}

char HAL_SerialRead() {
#ifdef USE_USB_FS
    // Read from USB CDC RX circular buffer
    return (char)CDC_RxRead();
#else
    static UART_HandleTypeDef huart2;
    uint8_t data;
    if (HAL_UART_Receive(&huart2, &data, 1, 0) == HAL_OK) {
        return (char)data;
    }
    return 0;
#endif
}

// ============================================================================
// ADC Interface
// ============================================================================

void HAL_InitADC(uint8_t channel) {
    // ADC is initialized once globally, channels are selected per-read
    static bool adc_initialized = false;

    if (!adc_initialized) {
        __HAL_RCC_ADC1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        // Configure GPIO pins for ADC (PA0-PA3 as analog inputs)
        // PA0: MAP sensor (manifold pressure - CRITICAL SAFETY SENSOR)
        // PA1: Regulator output / solenoid input pressure (~10 PSI)
        // PA2: Dome top pressure
        // PA3: Dome bottom pressure
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
        GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        // Configure ADC
        hadc1.Instance = ADC1;
        hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
        hadc1.Init.ContinuousConvMode = DISABLE;
        hadc1.Init.DiscontinuousConvMode = DISABLE;
        hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
        hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
        hadc1.Init.NbrOfConversion = 1;

        if (HAL_ADC_Init(&hadc1) != HAL_OK) {
            Error_Handler();
        }

        // CRITICAL: STM32F1 ADC requires calibration after init for accurate readings
        // Without this, readings can be off by 10-20%
        HAL_ADCEx_Calibration_Start(&hadc1);

        adc_initialized = true;
    }
}

float HAL_ReadADC(uint8_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};

    // Map channel number to ADC channel
    // This is a simplified mapping - you'll need to configure based on actual pins
    sConfig.Channel = channel;  // ADC_CHANNEL_0 through ADC_CHANNEL_15
    sConfig.Rank = ADC_REGULAR_RANK_1;
    // CRITICAL: Use long sample time for high-impedance voltage divider (10k source impedance)
    // 239.5 cycles @ 12 MHz ADC clock = ~20 µs sampling time (adequate for RC settling)
    sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
        return 0.0f;
    }

    // Start conversion
    HAL_ADC_Start(&hadc1);

    // Wait for conversion to complete
    if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK) {
        uint32_t raw = HAL_ADC_GetValue(&hadc1);
        // Convert 12-bit value (0-4095) to voltage (0-3.3V)
        return (raw / 4095.0f) * 3.3f;
    }

    return 0.0f;
}

// ============================================================================
// PWM Interface
// ============================================================================

static TIM_HandleTypeDef htim3;  // Timer for PWM (TIM3 for solenoid)

void HAL_InitPWM(uint8_t pin, uint16_t freq) {
    // For now, implement PWM on TIM3 CH1 (PA6) for solenoid control
    // TODO: Expand to support multiple pins/timers

    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    // Configure GPIO for PWM (PA6 = TIM3_CH1)
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Calculate timer prescaler and period for desired frequency
    // APB1 timer clock = 36 MHz * 2 = 72 MHz (due to APB1 prescaler != 1)
    uint32_t timer_clock = 72000000;  // 72 MHz
    uint32_t prescaler = 0;
    uint32_t period;

    // Find suitable prescaler
    period = timer_clock / freq;
    while (period > 65535) {
        prescaler++;
        period = timer_clock / ((prescaler + 1) * freq);
    }

    // Configure timer
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = prescaler;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = period - 1;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }

    // Configure PWM channel
    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    // Start PWM
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

void HAL_SetPWM(uint8_t pin, float duty) {
    // Clamp duty cycle to 0.0-1.0
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;

    // Calculate pulse width
    uint32_t period = htim3.Init.Period;
    uint32_t pulse = (uint32_t)(duty * period);

    // Set compare value
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
}

// ============================================================================
// CAN/OBD2 Interface (TODO: Implement when needed)
// ============================================================================

bool HAL_CANInit(uint32_t baudrate) {
    // TODO: Implement bxCAN initialization
    // Will be implemented as part of OBD2Manager
    return false;
}

bool HAL_CANSend(uint32_t id, uint8_t* data, uint8_t len) {
    // TODO: Implement CAN transmit
    return false;
}

bool HAL_CANReceive(uint32_t* id, uint8_t* data, uint8_t* len) {
    // TODO: Implement CAN receive
    return false;
}

bool HAL_CANAvailable() {
    // TODO: Check CAN FIFO status
    return false;
}

// ============================================================================
// I2C Interface
// ============================================================================

void HAL_I2CInit() {
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Configure I2C pins: PB6=SCL, PB7=SDA (NOT PB8/PB9 - those are for CAN!)
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Configure I2C
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;  // 400 kHz Fast Mode
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

bool HAL_I2CWrite(uint8_t addr, uint8_t* data, uint8_t len) {
    return (HAL_I2C_Master_Transmit(&hi2c1, addr << 1, data, len, HAL_MAX_DELAY) == HAL_OK);
}

bool HAL_I2CRead(uint8_t addr, uint8_t* data, uint8_t len) {
    return (HAL_I2C_Master_Receive(&hi2c1, addr << 1, data, len, HAL_MAX_DELAY) == HAL_OK);
}

// ============================================================================
// SPI Interface
// ============================================================================

void HAL_SPIInit(uint32_t speed) {
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    // Configure SPI pins: PA5=SCK, PA6=MISO, PA7=MOSI
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // SCK and MOSI (alternate function push-pull)
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // MISO (input floating)
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Configure SPI
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;  // Adjust based on speed
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;

    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_SPITransfer(uint8_t* txData, uint8_t* rxData, uint16_t len) {
    if (txData && rxData) {
        HAL_SPI_TransmitReceive(&hspi1, txData, rxData, len, HAL_MAX_DELAY);
    } else if (txData) {
        HAL_SPI_Transmit(&hspi1, txData, len, HAL_MAX_DELAY);
    } else if (rxData) {
        HAL_SPI_Receive(&hspi1, rxData, len, HAL_MAX_DELAY);
    }
}

// ============================================================================
// Non-Volatile Storage Interface (FRAM via I2C)
// ============================================================================

#define FRAM_I2C_ADDR 0x50  // Default MB85RC256V address

void HAL_NVMInit() {
    HAL_I2CInit();
}

bool HAL_NVMWrite(uint32_t address, uint8_t* data, uint16_t len) {
    // MB85RC256V uses 16-bit addressing
    uint8_t addr_buf[2];
    addr_buf[0] = (uint8_t)(address >> 8);
    addr_buf[1] = (uint8_t)(address & 0xFF);

    // Send address + data in one transaction
    uint8_t* temp_buf = (uint8_t*)malloc(len + 2);
    if (!temp_buf) return false;

    temp_buf[0] = addr_buf[0];
    temp_buf[1] = addr_buf[1];
    memcpy(&temp_buf[2], data, len);

    bool result = HAL_I2CWrite(FRAM_I2C_ADDR, temp_buf, len + 2);
    free(temp_buf);

    return result;
}

bool HAL_NVMRead(uint32_t address, uint8_t* data, uint16_t len) {
    // Set read address
    uint8_t addr_buf[2];
    addr_buf[0] = (uint8_t)(address >> 8);
    addr_buf[1] = (uint8_t)(address & 0xFF);

    if (!HAL_I2CWrite(FRAM_I2C_ADDR, addr_buf, 2)) {
        return false;
    }

    // Read data
    return HAL_I2CRead(FRAM_I2C_ADDR, data, len);
}

#endif // PLATFORM_STM32
