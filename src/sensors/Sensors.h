/**
 * SpoolTool - Pressure Sensor Module
 *
 * Reads 4 pressure sensors via ADC and converts to PSI:
 * - PA0: MAP sensor (manifold absolute pressure, OEM quality)
 * - PA1: Regulator output pressure (~10 PSI nominal)
 * - PA2: Wastegate dome top pressure
 * - PA3: Wastegate dome bottom pressure
 *
 * Hardware: STM32F103 12-bit ADC, 0-3.3V range
 * Sensors: Automotive 0.5-4.5V output (voltage divider required for MAP)
 */

#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>
#include <stdbool.h>
#include "safety/Safety.h"  // For SensorReadings_t

// ============================================================================
// ADC CHANNEL ASSIGNMENTS
// ============================================================================

#define ADC_CH_MAP          0   // PA0 - Manifold Absolute Pressure
#define ADC_CH_REGULATOR    1   // PA1 - Pneumatic regulator output
#define ADC_CH_DOME_TOP     2   // PA2 - Wastegate dome top
#define ADC_CH_DOME_BOT     3   // PA3 - Wastegate dome bottom

// ============================================================================
// SENSOR CALIBRATION
// ============================================================================

/**
 * Pressure Sensor Calibration Parameters
 * - Linear transfer function: PSI = (Voltage - V_min) * PSI_per_V
 * - Typical automotive sensors: 0.5V = 0 PSI, 4.5V = max range
 */
typedef struct {
    float v_min;        // Minimum voltage (0 PSI point)
    float v_max;        // Maximum voltage (full scale)
    float psi_max;      // Pressure at v_max
    float psi_per_v;    // PSI per volt (calculated from above)

    // Voltage divider compensation (if used)
    bool has_divider;   // True if voltage divider present
    float divider_ratio; // Vout/Vin ratio (e.g., 22k/(10k+22k) = 0.6875)
} SensorCalibration_t;

/**
 * Default Calibrations
 * These match common automotive pressure sensors
 * Adjust based on actual sensor datasheets
 */

// MAP Sensor: AEM 3.5 bar (0-50.75 PSI) - NOT YET INSTALLED
// Output: 0.5-4.5V ratiometric
// With voltage divider: 10kΩ + 20kΩ → scales 4.5V to 3.0V
#define MAP_CALIBRATION { \
    .v_min = 0.5f, \
    .v_max = 4.5f, \
    .psi_max = 50.75f, \
    .psi_per_v = (50.75f / (4.5f - 0.5f)), \
    .has_divider = true, \
    .divider_ratio = (20.0f / (10.0f + 20.0f)) \
}

// Pneumatic Sensors: 0-30 PSI (regulator, dome top, dome bottom)
// Output: 0.5-4.5V ratiometric
// With voltage divider: 10kΩ + 20kΩ → scales 4.5V to 3.0V
#define WALFRONT_CALIBRATION { \
    .v_min = 0.5f, \
    .v_max = 4.5f, \
    .psi_max = 30.0f, \
    .psi_per_v = (30.0f / (4.5f - 0.5f)), \
    .has_divider = true, \
    .divider_ratio = (20.0f / (10.0f + 20.0f)) \
}

// ============================================================================
// SENSOR MODULE API
// ============================================================================

/**
 * Initialize sensor module
 * - Initializes ADC channels
 * - Sets up averaging buffers
 * - Loads calibration parameters
 */
void Sensors_Init(void);

/**
 * Read all pressure sensors
 * - Reads ADC channels with averaging
 * - Converts voltages to PSI
 * - Returns results in SensorReadings_t structure
 *
 * @param readings Pointer to store sensor readings
 * @return true if successful, false on ADC error
 */
bool Sensors_Read(SensorReadings_t* readings);

/**
 * Read single ADC channel with averaging
 * - Performs ADC_AVERAGE_SAMPLES reads
 * - Returns average voltage
 *
 * @param channel ADC channel number (0-3)
 * @return Voltage in range 0.0-3.3V
 */
float Sensors_ReadADCVoltage(uint8_t channel);

/**
 * Convert voltage to PSI using calibration
 *
 * @param voltage Measured voltage (0-3.3V)
 * @param cal Pointer to calibration parameters
 * @return Pressure in PSI
 */
float Sensors_VoltageToPSI(float voltage, const SensorCalibration_t* cal);

/**
 * Update calibration for a specific sensor
 * - Useful for runtime calibration/tuning
 *
 * @param channel ADC channel (0-3)
 * @param cal New calibration parameters
 */
void Sensors_SetCalibration(uint8_t channel, const SensorCalibration_t* cal);

/**
 * Get current calibration for a sensor
 *
 * @param channel ADC channel (0-3)
 * @return Pointer to calibration parameters
 */
const SensorCalibration_t* Sensors_GetCalibration(uint8_t channel);

/**
 * Self-test: Check if sensors are responding
 * - Reads all sensors
 * - Checks if voltages are in plausible range (not 0V or 3.3V stuck)
 * - Returns true if all sensors respond
 */
bool Sensors_SelfTest(void);

#endif // SENSORS_H
