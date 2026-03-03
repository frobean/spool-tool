/**
 * SpoolTool - Pressure Sensor Implementation
 *
 * Reads 4 pressure sensors via ADC with averaging and calibration
 */

#include "Sensors.h"
#include "sensors/BMP280.h"
#include "hal/HAL.h"
#include "config.h"
#include <string.h>

// ============================================================================
// Private State
// ============================================================================

static SensorCalibration_t g_calibrations[4];
static bool g_initialized = false;

// ============================================================================
// Initialization
// ============================================================================

void Sensors_Init(void) {
    // Initialize ADC channels
    HAL_InitADC(ADC_CH_MAP);
    HAL_InitADC(ADC_CH_REGULATOR);
    HAL_InitADC(ADC_CH_DOME_TOP);
    HAL_InitADC(ADC_CH_DOME_BOT);

    // Initialize BMP280 barometric sensor
    if (!BMP280_Init()) {
        HAL_SerialPrint("[SENSORS] WARNING: BMP280 barometric sensor init failed\r\n");
    } else {
        HAL_SerialPrint("[SENSORS] BMP280 barometric sensor initialized\r\n");
    }

    // Load default calibrations
    SensorCalibration_t map_cal = MAP_CALIBRATION;
    SensorCalibration_t walfront_cal = WALFRONT_CALIBRATION;

    g_calibrations[ADC_CH_MAP] = map_cal;
    g_calibrations[ADC_CH_REGULATOR] = walfront_cal;
    g_calibrations[ADC_CH_DOME_TOP] = walfront_cal;
    g_calibrations[ADC_CH_DOME_BOT] = walfront_cal;

    g_initialized = true;

    HAL_SerialPrint("[SENSORS] Initialized with default calibrations\r\n");
}

// ============================================================================
// ADC Reading
// ============================================================================

float Sensors_ReadADCVoltage(uint8_t channel) {
    if (channel > 3) {
        return 0.0f;  // Invalid channel
    }

    // Read ADC multiple times and average
    float sum = 0.0f;
    for (uint8_t i = 0; i < ADC_AVERAGE_SAMPLES; i++) {
        sum += HAL_ReadADC(channel);
    }

    float average_voltage = sum / (float)ADC_AVERAGE_SAMPLES;
    return average_voltage;
}

// ============================================================================
// Pressure Conversion
// ============================================================================

float Sensors_VoltageToPSI(float voltage, const SensorCalibration_t* cal) {
    if (cal == NULL) {
        return 0.0f;
    }

    // Compensate for voltage divider if present
    float actual_voltage = voltage;
    if (cal->has_divider) {
        // Vout = Vin * divider_ratio
        // Therefore: Vin = Vout / divider_ratio
        actual_voltage = voltage / cal->divider_ratio;
    }

    // Clamp to sensor range (prevent negative pressures from noise)
    if (actual_voltage < cal->v_min) {
        actual_voltage = cal->v_min;
    }

    // Linear conversion: PSI = (V - V_min) * PSI_per_V
    float psi = (actual_voltage - cal->v_min) * cal->psi_per_v;

    // Clamp to valid range
    if (psi < 0.0f) psi = 0.0f;
    if (psi > cal->psi_max) psi = cal->psi_max;

    return psi;
}

// ============================================================================
// Sensor Reading
// ============================================================================

bool Sensors_Read(SensorReadings_t* readings) {
    if (!g_initialized) {
        return false;
    }

    if (readings == NULL) {
        return false;
    }

    // Read all ADC channels
    float v_map = Sensors_ReadADCVoltage(ADC_CH_MAP);
    float v_reg = Sensors_ReadADCVoltage(ADC_CH_REGULATOR);
    float v_dome_top = Sensors_ReadADCVoltage(ADC_CH_DOME_TOP);
    float v_dome_bot = Sensors_ReadADCVoltage(ADC_CH_DOME_BOT);

    // Convert to PSI using calibrations
    readings->map_psi = Sensors_VoltageToPSI(v_map, &g_calibrations[ADC_CH_MAP]);
    readings->regulator_psi = Sensors_VoltageToPSI(v_reg, &g_calibrations[ADC_CH_REGULATOR]);
    readings->dome_top_psi = Sensors_VoltageToPSI(v_dome_top, &g_calibrations[ADC_CH_DOME_TOP]);
    readings->dome_bot_psi = Sensors_VoltageToPSI(v_dome_bot, &g_calibrations[ADC_CH_DOME_BOT]);

    // Read barometric pressure (ambient absolute pressure)
    if (!BMP280_ReadPressure(&readings->ambient_psi)) {
        // BMP280 read failed - use fallback value (sea level standard)
        readings->ambient_psi = 14.7f;
    }

    // Compute gauge boost pressure
    // - MAP sensor reads absolute pressure (0-50.75 PSI)
    // - Ambient is absolute atmospheric pressure (~14.7 PSI at sea level)
    // - Gauge boost = MAP absolute - ambient absolute
    readings->boost_gauge_psi = readings->map_psi - readings->ambient_psi;

    // Timestamp
    readings->timestamp = HAL_GetMillis();

    return true;
}

// ============================================================================
// Calibration Management
// ============================================================================

void Sensors_SetCalibration(uint8_t channel, const SensorCalibration_t* cal) {
    if (channel > 3 || cal == NULL) {
        return;
    }

    // Copy calibration
    memcpy(&g_calibrations[channel], cal, sizeof(SensorCalibration_t));

    HAL_SerialPrint("[SENSORS] Calibration updated for channel ");
    // TODO: Add proper number printing when serial printf available
}

const SensorCalibration_t* Sensors_GetCalibration(uint8_t channel) {
    if (channel > 3) {
        return NULL;
    }

    return &g_calibrations[channel];
}

// ============================================================================
// Self-Test
// ============================================================================

bool Sensors_SelfTest(void) {
    if (!g_initialized) {
        HAL_SerialPrint("[SENSORS] Self-test failed: Not initialized\r\n");
        return false;
    }

    // Read all channels
    float voltages[4];
    voltages[0] = Sensors_ReadADCVoltage(ADC_CH_MAP);
    voltages[1] = Sensors_ReadADCVoltage(ADC_CH_REGULATOR);
    voltages[2] = Sensors_ReadADCVoltage(ADC_CH_DOME_TOP);
    voltages[3] = Sensors_ReadADCVoltage(ADC_CH_DOME_BOT);

    // Check for stuck-at-rail conditions
    const float MIN_VOLTAGE = 0.1f;  // Should be >0V if sensors powered
    const float MAX_VOLTAGE = 3.2f;  // Should be <3.3V if not stuck high

    bool all_ok = true;

    for (uint8_t i = 0; i < 4; i++) {
        if (voltages[i] < MIN_VOLTAGE) {
            HAL_SerialPrint("[SENSORS] WARNING: Channel stuck at 0V\r\n");
            all_ok = false;
        }

        if (voltages[i] > MAX_VOLTAGE) {
            HAL_SerialPrint("[SENSORS] WARNING: Channel stuck at 3.3V\r\n");
            all_ok = false;
        }
    }

    if (all_ok) {
        HAL_SerialPrint("[SENSORS] Self-test PASSED\r\n");
    } else {
        HAL_SerialPrint("[SENSORS] Self-test FAILED - check wiring\r\n");
    }

    return all_ok;
}
