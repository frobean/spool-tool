/**
 * BMP280 Barometric Pressure Sensor Driver
 *
 * I2C digital barometer for ambient pressure measurement
 * - Range: 300-1100 hPa (4.4-16 PSI)
 * - I2C address: 0x76 or 0x77 (configurable via SDO pin)
 * - Shares I2C bus with FRAM
 *
 * Purpose: Provides true ambient pressure for computing gauge boost
 * - Gauge boost = MAP (absolute) - Baro (absolute)
 * - Works at any altitude
 * - Adapts to weather changes
 */

#ifndef BMP280_H
#define BMP280_H

#include <stdint.h>
#include <stdbool.h>

// I2C addresses (SDO pin selects)
#define BMP280_I2C_ADDR_LOW   0x76  // SDO connected to GND
#define BMP280_I2C_ADDR_HIGH  0x77  // SDO connected to VDDIO

// Use low address by default (easier PCB routing)
#define BMP280_I2C_ADDR       BMP280_I2C_ADDR_LOW

/**
 * Initialize BMP280 sensor
 * - Configures for weather monitoring mode
 * - Oversampling: 1x pressure, skip temperature (we don't need it)
 * - Filter: off (fast response for safety)
 * - Power mode: normal (continuous measurement)
 *
 * @return true if initialization successful
 */
bool BMP280_Init(void);

/**
 * Read barometric pressure from BMP280
 * - Returns absolute atmospheric pressure in PSI
 * - Typical sea level: ~14.7 PSI
 * - Denver altitude: ~12.1 PSI
 *
 * @param pressure_psi Output: pressure in PSI (absolute)
 * @return true if read successful
 */
bool BMP280_ReadPressure(float* pressure_psi);

/**
 * Check if BMP280 is responding
 * - Reads chip ID register
 * - Useful for fault detection
 *
 * @return true if sensor responds with correct chip ID
 */
bool BMP280_IsPresent(void);

#endif // BMP280_H
