/**
  ******************************************************************************
  * @file    stm32f4xx_hal_conf.h
  * @brief   HAL configuration file for SpoolTool
  ******************************************************************************
  * @attention
  *
  * This file enables only the HAL modules needed for the boost controller.
  * Keep this minimal to reduce flash usage and build time.
  *
  ******************************************************************************
  */

#ifndef __STM32F4xx_HAL_CONF_H
#define __STM32F4xx_HAL_CONF_H

#ifdef __cplusplus
 extern "C" {
#endif

/* ########################## Module Selection ############################## */

#define HAL_MODULE_ENABLED

/* Enabled modules for boost controller */
#define HAL_ADC_MODULE_ENABLED       /* Pressure sensors */
#define HAL_CAN_MODULE_ENABLED       /* OBD2/UDS communication */
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED      /* Digital I/O */
#define HAL_I2C_MODULE_ENABLED       /* FRAM, sensors, display */
#define HAL_PWR_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_SPI_MODULE_ENABLED       /* Display */
#define HAL_TIM_MODULE_ENABLED       /* PWM for solenoid control */
#define HAL_UART_MODULE_ENABLED      /* Debug serial */

/* ########################## Oscillator Values ############################# */

#if !defined  (HSE_VALUE)
  #define HSE_VALUE    ((uint32_t)25000000) /* Value of the External oscillator in Hz (Black Pill has 25 MHz crystal) */
#endif

#if !defined  (HSE_STARTUP_TIMEOUT)
  #define HSE_STARTUP_TIMEOUT    ((uint32_t)100)   /* Time out for HSE start up, in ms */
#endif

#if !defined  (HSI_VALUE)
  #define HSI_VALUE    ((uint32_t)16000000) /* Value of the Internal oscillator in Hz*/
#endif

#if !defined  (LSI_VALUE)
 #define LSI_VALUE  ((uint32_t)32000)       /* LSI Typical Value in Hz*/
#endif

#if !defined  (LSE_VALUE)
 #define LSE_VALUE  ((uint32_t)32768)    /* Value of the External Low Speed oscillator in Hz */
#endif

#if !defined  (LSE_STARTUP_TIMEOUT)
  #define LSE_STARTUP_TIMEOUT    ((uint32_t)5000)   /* Time out for LSE start up, in ms */
#endif

#if !defined  (EXTERNAL_CLOCK_VALUE)
  #define EXTERNAL_CLOCK_VALUE    ((uint32_t)12288000) /* Value of the External audio frequency in Hz*/
#endif

/* ########################### System Configuration ######################### */

#define  VDD_VALUE                    ((uint32_t)3300) /* Value of VDD in mv */
#define  TICK_INT_PRIORITY            ((uint32_t)0)    /* tick interrupt priority */
#define  USE_RTOS                     0
#define  PREFETCH_ENABLE              1
#define  INSTRUCTION_CACHE_ENABLE     1
#define  DATA_CACHE_ENABLE            1

/* ########################## Assert Selection ############################## */

/* Uncomment the line below to enable full assert (slower, larger code) */
/* #define USE_FULL_ASSERT    1U */

/* ################## SPI peripheral configuration ########################## */

/* CRC FEATURE: Use to activate CRC feature inside HAL SPI Driver
 * Activated: CRC code is present inside driver
 * Deactivated: CRC code cleaned from driver
 */
#define USE_SPI_CRC                     0U

/* ################## Register callback feature configuration ############### */

/**
  * @brief Set to ENABLE register callback feature.
  *        Register callbacks allow defining custom user callbacks.
  */
#define USE_HAL_ADC_REGISTER_CALLBACKS         0U /* ADC register callback disabled */
#define USE_HAL_CAN_REGISTER_CALLBACKS         0U /* CAN register callback disabled */
#define USE_HAL_I2C_REGISTER_CALLBACKS         0U /* I2C register callback disabled */
#define USE_HAL_SPI_REGISTER_CALLBACKS         0U /* SPI register callback disabled */
#define USE_HAL_TIM_REGISTER_CALLBACKS         0U /* TIM register callback disabled */
#define USE_HAL_UART_REGISTER_CALLBACKS        0U /* UART register callback disabled */

/* ########################## Module Includes ############################### */

#ifdef HAL_RCC_MODULE_ENABLED
  #include "stm32f4xx_hal_rcc.h"
#endif

#ifdef HAL_GPIO_MODULE_ENABLED
  #include "stm32f4xx_hal_gpio.h"
#endif

#ifdef HAL_DMA_MODULE_ENABLED
  #include "stm32f4xx_hal_dma.h"
#endif

#ifdef HAL_CORTEX_MODULE_ENABLED
  #include "stm32f4xx_hal_cortex.h"
#endif

#ifdef HAL_ADC_MODULE_ENABLED
  #include "stm32f4xx_hal_adc.h"
#endif

#ifdef HAL_CAN_MODULE_ENABLED
  #include "stm32f4xx_hal_can.h"
#endif

#ifdef HAL_FLASH_MODULE_ENABLED
  #include "stm32f4xx_hal_flash.h"
#endif

#ifdef HAL_I2C_MODULE_ENABLED
 #include "stm32f4xx_hal_i2c.h"
#endif

#ifdef HAL_PWR_MODULE_ENABLED
 #include "stm32f4xx_hal_pwr.h"
#endif

#ifdef HAL_SPI_MODULE_ENABLED
 #include "stm32f4xx_hal_spi.h"
#endif

#ifdef HAL_TIM_MODULE_ENABLED
 #include "stm32f4xx_hal_tim.h"
#endif

#ifdef HAL_UART_MODULE_ENABLED
 #include "stm32f4xx_hal_uart.h"
#endif

/* ########################## Assert Definition ############################# */

#ifdef  USE_FULL_ASSERT
/**
  * @brief  The assert_param macro is used for function's parameters check.
  * @param  expr: If expr is false, it calls assert_failed function which reports
  *         the name of the source file and the source line number of the call
  *         that failed. If expr is true, it returns no value.
  * @retval None
  */
  #define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t* file, uint32_t line);
#else
  #define assert_param(expr) ((void)0U)
#endif

#ifdef __cplusplus
}
#endif

#endif /* __STM32F4xx_HAL_CONF_H */
