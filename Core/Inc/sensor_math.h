#ifndef SENSOR_MATH_H
#define SENSOR_MATH_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
	
		uint16_t dig_T1, dig_P1;
		int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
		int16_t dig_H2, dig_H4, dig_H5, dig_T2, dig_T3;
		uint8_t dig_H1, dig_H3;
		int8_t dig_H6;
		
} bme280_calibration_t;

int32_t celsius_to_fahrenheit_hundredths(int32_t celsius_hundredths);
int32_t bme280_compensate_temperature(const bme280_calibration_t *calibration, 
		int32_t adc_T, int32_t *t_fine);
uint32_t bme280_compensate_pressure(const bme280_calibration_t *calibration, 
		int32_t adc_P, int32_t t_fine);
uint32_t bme280_compensate_humidity(const bme280_calibration_t *calibration, 
		int32_t adc_H, int32_t t_fine);
void format_reading(char *message, size_t message_size, const char *label, 
		int32_t value_hundredths, 
		const char *unit);

#endif