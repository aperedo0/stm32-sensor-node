/*
 * bme280.c
 *
 *  Created on: Oct 25, 2026
 *      Author: antonioperedo
 */

#include "bme280.h"
#include "sensor_math.h"

#define BME280_I2C_ADDRESS             0x77
#define BME280_ID_REGISTER             0xD0
#define BME280_CALIBRATION_T_REGISTER  0x88
#define BME280_CTRL_MEAS_REGISTER      0xF4
#define BME280_TEMP_DATA_REGISTER      0xFA
#define BME280_NORMAL_MODE_SETTINGS    0x27
#define BME280_I2C_TIMEOUT_MS          100
#define BME280_DATA_REGISTER           0xF7
#define BME280_DATA_LENGTH             8
#define BME280_CALIBRATION_H_REGISTER  0xE1
#define BME280_CTRL_HUM_REGISTER       0xF2
#define BME280_HUMIDITY_SETTINGS       0x01

static I2C_HandleTypeDef *bme280_i2c;

static bme280_calibration_t calibration;

static HAL_StatusTypeDef last_i2c_result = HAL_OK;
static uint32_t last_i2c_error_flags = HAL_I2C_ERROR_NONE;

static bool read_registers(uint8_t first_register, uint8_t *destination, uint16_t count)
{
	last_i2c_result = HAL_I2C_Mem_Read(bme280_i2c, BME280_I2C_ADDRESS << 1, first_register,
                          I2C_MEMADD_SIZE_8BIT, destination, count,
                          BME280_I2C_TIMEOUT_MS);

	last_i2c_error_flags = HAL_I2C_GetError(bme280_i2c);

	return last_i2c_result == HAL_OK;
}

static bool write_register(uint8_t register_address, uint8_t value)
{

	last_i2c_result = HAL_I2C_Mem_Write(bme280_i2c, BME280_I2C_ADDRESS << 1, register_address,
                           I2C_MEMADD_SIZE_8BIT, &value, 1,
                           BME280_I2C_TIMEOUT_MS);

	last_i2c_error_flags = HAL_I2C_GetError(bme280_i2c);

	return last_i2c_result == HAL_OK;
}

static uint16_t little_endian_u16(const uint8_t *bytes)
{
	uint16_t result = (bytes[1] << 8) | bytes[0];

	return result;
}

static int16_t little_endian_s16(const uint8_t *bytes)
{
	int16_t result = little_endian_u16(bytes);
	return result;
}

bool bme280_init(I2C_HandleTypeDef *i2c_handle)
{
  bme280_i2c = i2c_handle;

  uint8_t calibration_a[26];
  uint8_t calibration_b[7];

  if (!read_registers(BME280_CALIBRATION_T_REGISTER, calibration_a, 26)) { return false; }
  if (!read_registers(BME280_CALIBRATION_H_REGISTER, calibration_b, 7)) { return false; }

  calibration.dig_T1 = (uint16_t)((calibration_a[1] << 8) | calibration_a[0]);
  calibration.dig_T2 = (int16_t)((calibration_a[3] << 8) | calibration_a[2]);
  calibration.dig_T3 = (int16_t)((calibration_a[5] << 8) | calibration_a[4]);

  calibration.dig_P1 = little_endian_u16(&calibration_a[6]);
  calibration.dig_P2 = little_endian_s16(&calibration_a[8]);
  calibration.dig_P3 = little_endian_s16(&calibration_a[10]);
  calibration.dig_P4 = little_endian_s16(&calibration_a[12]);
  calibration.dig_P5 = little_endian_s16(&calibration_a[14]);
  calibration.dig_P6 = little_endian_s16(&calibration_a[16]);
  calibration.dig_P7 = little_endian_s16(&calibration_a[18]);
  calibration.dig_P8 = little_endian_s16(&calibration_a[20]);
  calibration.dig_P9 = little_endian_s16(&calibration_a[22]);

  calibration.dig_H1 = calibration_a[25];
  calibration.dig_H2 = little_endian_s16(&calibration_b[0]);
  calibration.dig_H3 = calibration_b[2];
  calibration.dig_H4 = (int16_t)(((int8_t)calibration_b[3] * 16) | (calibration_b[4] & 0x0F));
  calibration.dig_H5 = (int16_t)(((int8_t)calibration_b[5] * 16) | (calibration_b[4] >> 4));
  calibration.dig_H6 = (int8_t)calibration_b[6];

  if (!write_register(BME280_CTRL_HUM_REGISTER, BME280_HUMIDITY_SETTINGS)) {
      return false;
    }
  if (!write_register(BME280_CTRL_MEAS_REGISTER, BME280_NORMAL_MODE_SETTINGS)) {
    return false;
  }

  HAL_Delay(10);
  return true;
}

bool bme280_read_id(uint8_t *chip_id)
{
  return read_registers(BME280_ID_REGISTER, chip_id, 1);
}

bool bme280_read(bme_measurements *reading)
{
	uint8_t raw[8];

	if(!read_registers(BME280_DATA_REGISTER, raw, BME280_DATA_LENGTH)){ return false; }

    int32_t adc_P =
        ((int32_t)raw[0] << 12) |
        ((int32_t)raw[1] << 4)  |
        (raw[2] >> 4);

    int32_t adc_T =
        ((int32_t)raw[3] << 12) |
        ((int32_t)raw[4] << 4)  |
        (raw[5] >> 4);

    int32_t adc_H =
        ((int32_t)raw[6] << 8)  |
        raw[7];

    int32_t t_fine = 0;

    reading->temperature_hundredths = bme280_compensate_temperature(&calibration, adc_T, &t_fine);
    reading->pressure_pascals = bme280_compensate_pressure(&calibration, adc_P, t_fine);
    reading->humidity_hundredths = bme280_compensate_humidity(&calibration, adc_H, t_fine);

    return true;
}

const char *bme280_describe_last_error(void)
{
	if(last_i2c_result == HAL_OK){ return "no error"; }
	else if(last_i2c_result == HAL_BUSY){ return "I2C bus busy (a line may be stuck low)"; }
	else if(last_i2c_result == HAL_TIMEOUT){ return "I2C timeout (sensor or bus not responding)"; }
	else if(last_i2c_error_flags & HAL_I2C_ERROR_AF){ return "no ACK (wrong address or sensor not connected)"; }
	else if(last_i2c_error_flags & HAL_I2C_ERROR_BERR){ return "bus error (noise or bad wiring)"; }
	else { return 	"unknown I2C error"; }
}
