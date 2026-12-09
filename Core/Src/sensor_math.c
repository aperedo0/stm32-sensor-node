#include "sensor_math.h"
#include <stdio.h>

int32_t celsius_to_fahrenheit_hundredths(int32_t celsius_hundredths)
{
    return ((celsius_hundredths * 9) / 5) + 3200;
}

int32_t bme280_compensate_temperature(
    const bme280_calibration_t *calibration,
    int32_t adc_T,
    int32_t *t_fine)
{
    int32_t var1 = ((((adc_T >> 3) -
                    ((int32_t)calibration->dig_T1 << 1))) *
                    ((int32_t)calibration->dig_T2)) >> 11;

    int32_t var2 = (((((adc_T >> 4) -
                    ((int32_t)calibration->dig_T1)) *
                    ((adc_T >> 4) -
                    ((int32_t)calibration->dig_T1))) >> 12) *
                    ((int32_t)calibration->dig_T3)) >> 14;

    *t_fine = var1 + var2;

    return (*t_fine * 5 + 128) >> 8;
}

uint32_t bme280_compensate_pressure(
    const bme280_calibration_t *calibration,
    int32_t adc_P,
    int32_t t_fine)
{
    int64_t var1, var2, p;

    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)calibration->dig_P6;
    var2 = var2 + ((var1 * (int64_t)calibration->dig_P5) << 17);
    var2 = var2 + (((int64_t)calibration->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)calibration->dig_P3) >> 8) +
           ((var1 * (int64_t)calibration->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) *
           ((int64_t)calibration->dig_P1) >> 33;

    if (var1 == 0)
    {
        return 0;
    }

    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)calibration->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)calibration->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) +
        (((int64_t)calibration->dig_P7) << 4);

    return (uint32_t)(p >> 8);
}

uint32_t bme280_compensate_humidity(
    const bme280_calibration_t *calibration,
    int32_t adc_H,
    int32_t t_fine)
{
    int32_t v = t_fine - ((int32_t)76800);

    v = (((((adc_H << 14) - (((int32_t)calibration->dig_H4) << 20) -
            (((int32_t)calibration->dig_H5) * v)) + ((int32_t)16384)) >> 15) *
         (((((((v * ((int32_t)calibration->dig_H6)) >> 10) *
              (((v * ((int32_t)calibration->dig_H3)) >> 11) +
                ((int32_t)32768))) >> 10) +
            ((int32_t)2097152)) * ((int32_t)calibration->dig_H2) + 8192) >> 14));

    v = (v - (((((v >> 15) * (v >> 15)) >> 7) *
               ((int32_t)calibration->dig_H1)) >> 4));

    v = (v < 0 ? 0 : v);
    v = (v > 419430400 ? 419430400 : v);

    uint32_t humidity_1024ths = (uint32_t)(v >> 12);

    return (humidity_1024ths * 100) >> 10;
}

void format_reading(char *message, size_t message_size,
                    const char *label, int32_t value_hundredths,
                    const char *unit)
{
    const char *sign = "";

    if (value_hundredths < 0)
    {
        sign = "-";
        value_hundredths = -value_hundredths;
    }

    snprintf(message, message_size, "%s %s%ld.%02ld %s\r\n",
             label, sign,
             (long)(value_hundredths / 100),
             (long)(value_hundredths % 100),
             unit);
}