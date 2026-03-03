/**
 * BMP280 Barometric Pressure Sensor Driver Implementation
 */

#include "BMP280.h"
#include "hal/HAL.h"
#include <stddef.h>

// BMP280 Register addresses
#define BMP280_REG_CHIP_ID          0xD0
#define BMP280_REG_RESET            0xE0
#define BMP280_REG_STATUS           0xF3
#define BMP280_REG_CTRL_MEAS        0xF4
#define BMP280_REG_CONFIG           0xF5
#define BMP280_REG_PRESS_MSB        0xF7
#define BMP280_REG_PRESS_LSB        0xF8
#define BMP280_REG_PRESS_XLSB       0xF9

// Calibration data registers
#define BMP280_REG_CALIB_START      0x88

// Expected chip ID
#define BMP280_CHIP_ID              0x58

// Control register values
#define BMP280_MODE_SLEEP           0x00
#define BMP280_MODE_FORCED          0x01
#define BMP280_MODE_NORMAL          0x03

#define BMP280_OSRS_P_SKIP          0x00
#define BMP280_OSRS_P_X1            0x01
#define BMP280_OSRS_P_X2            0x02
#define BMP280_OSRS_P_X4            0x03
#define BMP280_OSRS_P_X8            0x04
#define BMP280_OSRS_P_X16           0x05

#define BMP280_OSRS_T_SKIP          0x00
#define BMP280_OSRS_T_X1            0x01

// Calibration coefficients (loaded from sensor EEPROM)
static struct {
    uint16_t dig_T1;
    int16_t dig_T2;
    int16_t dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2;
    int16_t dig_P3;
    int16_t dig_P4;
    int16_t dig_P5;
    int16_t dig_P6;
    int16_t dig_P7;
    int16_t dig_P8;
    int16_t dig_P9;
} calib;

static int32_t t_fine;  // Temperature calibration value (needed for pressure compensation)

// Helper: Read register via I2C
// Standard I2C protocol: write register address, then read data
static bool BMP280_ReadReg(uint8_t reg, uint8_t* data, uint8_t len) {
    // Write register address
    if (!HAL_I2CWrite(BMP280_I2C_ADDR, &reg, 1)) {
        return false;
    }
    // Read data from that register
    return HAL_I2CRead(BMP280_I2C_ADDR, data, len);
}

// Helper: Write register via I2C
// Standard I2C protocol: send register address + data in same transaction
static bool BMP280_WriteReg(uint8_t reg, uint8_t value) {
    uint8_t buffer[2] = {reg, value};
    return HAL_I2CWrite(BMP280_I2C_ADDR, buffer, 2);
}

// Load calibration data from sensor EEPROM
static bool BMP280_LoadCalibration(void) {
    uint8_t calib_data[24];

    if (!BMP280_ReadReg(BMP280_REG_CALIB_START, calib_data, 24)) {
        return false;
    }

    // Parse calibration coefficients (little-endian)
    calib.dig_T1 = (calib_data[1] << 8) | calib_data[0];
    calib.dig_T2 = (calib_data[3] << 8) | calib_data[2];
    calib.dig_T3 = (calib_data[5] << 8) | calib_data[4];
    calib.dig_P1 = (calib_data[7] << 8) | calib_data[6];
    calib.dig_P2 = (calib_data[9] << 8) | calib_data[8];
    calib.dig_P3 = (calib_data[11] << 8) | calib_data[10];
    calib.dig_P4 = (calib_data[13] << 8) | calib_data[12];
    calib.dig_P5 = (calib_data[15] << 8) | calib_data[14];
    calib.dig_P6 = (calib_data[17] << 8) | calib_data[16];
    calib.dig_P7 = (calib_data[19] << 8) | calib_data[18];
    calib.dig_P8 = (calib_data[21] << 8) | calib_data[20];
    calib.dig_P9 = (calib_data[23] << 8) | calib_data[22];

    return true;
}

// Compensate temperature (required for pressure compensation)
// Returns temperature in 0.01 degC (not needed for our use, but required for t_fine)
static int32_t BMP280_CompensateTemperature(int32_t adc_T) {
    int32_t var1, var2;

    var1 = ((((adc_T >> 3) - ((int32_t)calib.dig_T1 << 1))) * ((int32_t)calib.dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)calib.dig_T1)) *
              ((adc_T >> 4) - ((int32_t)calib.dig_T1))) >> 12) *
            ((int32_t)calib.dig_T3)) >> 14;

    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;
}

// Compensate pressure using calibration data and t_fine
// Returns pressure in Pa
static uint32_t BMP280_CompensatePressure(int32_t adc_P) {
    int64_t var1, var2, p;

    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)calib.dig_P6;
    var2 = var2 + ((var1 * (int64_t)calib.dig_P5) << 17);
    var2 = var2 + (((int64_t)calib.dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)calib.dig_P3) >> 8) +
           ((var1 * (int64_t)calib.dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)calib.dig_P1) >> 33;

    if (var1 == 0) {
        return 0;  // Avoid divide by zero
    }

    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)calib.dig_P8) * p) >> 19;

    p = ((p + var1 + var2) >> 8) + (((int64_t)calib.dig_P7) << 4);
    return (uint32_t)p;
}

bool BMP280_Init(void) {
    // Check chip ID
    uint8_t chip_id;
    if (!BMP280_ReadReg(BMP280_REG_CHIP_ID, &chip_id, 1)) {
        return false;
    }

    if (chip_id != BMP280_CHIP_ID) {
        return false;  // Wrong chip or no response
    }

    // Load calibration data
    if (!BMP280_LoadCalibration()) {
        return false;
    }

    // Configure sensor
    // ctrl_meas: osrs_t[7:5]=001 (temp x1), osrs_p[4:2]=001 (pressure x1), mode[1:0]=11 (normal)
    // We only need rough temperature for pressure compensation, so x1 oversampling is fine
    uint8_t ctrl_meas = (BMP280_OSRS_T_X1 << 5) | (BMP280_OSRS_P_X1 << 2) | BMP280_MODE_NORMAL;
    if (!BMP280_WriteReg(BMP280_REG_CTRL_MEAS, ctrl_meas)) {
        return false;
    }

    // config: t_sb[7:5]=000 (0.5ms standby), filter[4:2]=000 (off), spi3w_en[0]=0
    // Fast standby for quick updates, no filter for safety responsiveness
    uint8_t config = 0x00;
    if (!BMP280_WriteReg(BMP280_REG_CONFIG, config)) {
        return false;
    }

    // Wait for first measurement
    HAL_DelayMs(10);

    return true;
}

bool BMP280_ReadPressure(float* pressure_psi) {
    if (pressure_psi == NULL) {
        return false;
    }

    // Read raw pressure and temperature (6 bytes)
    uint8_t data[6];
    if (!BMP280_ReadReg(BMP280_REG_PRESS_MSB, data, 6)) {
        return false;
    }

    // Parse 20-bit ADC values
    int32_t adc_P = ((uint32_t)data[0] << 12) | ((uint32_t)data[1] << 4) | ((uint32_t)data[2] >> 4);
    int32_t adc_T = ((uint32_t)data[3] << 12) | ((uint32_t)data[4] << 4) | ((uint32_t)data[5] >> 4);

    // Compensate temperature (updates t_fine for pressure compensation)
    BMP280_CompensateTemperature(adc_T);

    // Compensate pressure (returns Pa as Q24.8 fixed point)
    uint32_t pressure_pa = BMP280_CompensatePressure(adc_P);

    // Convert from Q24.8 Pa to PSI
    // 1 PSI = 6894.76 Pa
    // pressure_pa is in units of Pa/256 (Q24.8)
    float pressure_pa_float = (float)pressure_pa / 256.0f;
    *pressure_psi = pressure_pa_float / 6894.76f;

    return true;
}

bool BMP280_IsPresent(void) {
    uint8_t chip_id;
    if (!BMP280_ReadReg(BMP280_REG_CHIP_ID, &chip_id, 1)) {
        return false;
    }
    return (chip_id == BMP280_CHIP_ID);
}
