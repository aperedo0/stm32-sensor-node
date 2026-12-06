#include <stdio.h>
#include <string.h>
#include "sensor_math.h"

static int checks_run = 0;
static int checks_failed = 0;

static void check_equal_int(long expected, long actual,
                            const char *description, int line)
{
    checks_run++;

    if (expected != actual)
    {
        checks_failed++;
        printf("FAIL (line %d): %s was %ld, expected %ld\n",
               line, description, actual, expected);
    }
}

static void check_equal_string(const char *expected,
                               const char *actual, int line)
{
    checks_run++;

    if (strcmp(expected, actual) != 0)
    {
        checks_failed++;
        printf("FAIL (line %d): got \"%s\", expected \"%s\"\n",
               line, actual, expected);
    }
}

static void check_true(int condition,
                       const char *description, int line)
{
    checks_run++;

    if (!condition)
    {
        checks_failed++;
        printf("FAIL (line %d): %s\n", line, description);
    }
}

static bme280_calibration_t bosch_example_calibration(void)
{
    bme280_calibration_t calibration = {0};

    calibration.dig_T1 = 27504;
    calibration.dig_T2 = 26435;
    calibration.dig_T3 = -1000;

    calibration.dig_P1 = 36477;
    calibration.dig_P2 = -10685;
    calibration.dig_P3 = 3024;
    calibration.dig_P4 = 2855;
    calibration.dig_P5 = 140;
    calibration.dig_P6 = -7;
    calibration.dig_P7 = 15500;
    calibration.dig_P8 = -14600;
    calibration.dig_P9 = 6000;

    calibration.dig_H1 = 75;
    calibration.dig_H2 = 362;
    calibration.dig_H3 = 0;
    calibration.dig_H4 = 313;
    calibration.dig_H5 = 50;
    calibration.dig_H6 = 30;

    return calibration;
}

static void test_temperature_matches_bosch_example(void)
{
    bme280_calibration_t calibration = bosch_example_calibration();
    int32_t t_fine = 0;

    int32_t temperature_hundredths =
        bme280_compensate_temperature(&calibration, 519888, &t_fine);

    check_equal_int(2508, temperature_hundredths,
                    "temperature", __LINE__);

    check_equal_int(128422, t_fine,
                    "t_fine", __LINE__);
}

static void test_pressure_matches_bosch_example(void)
{
    bme280_calibration_t calibration = bosch_example_calibration();

    uint32_t pressure_pascals =
        bme280_compensate_pressure(&calibration, 415148, 128422);

    check_equal_int(100653, (long)pressure_pascals,
                    "pressure", __LINE__);
}

static void test_humidity_always_between_0_and_100_percent(void)
{
    bme280_calibration_t calibration = bosch_example_calibration();

    uint32_t lowest_raw =
        bme280_compensate_humidity(&calibration, 0, 128422);

    uint32_t highest_raw =
        bme280_compensate_humidity(&calibration, 65535, 128422);

    check_true(lowest_raw <= 10000,
               "humidity at raw 0 must be 0 to 100 %",
               __LINE__);

    check_true(highest_raw <= 10000,
               "humidity at raw 65535 must be 0 to 100 %",
               __LINE__);
}

static void test_celsius_to_fahrenheit(void)
{
    check_equal_int(3200, celsius_to_fahrenheit_hundredths(0),
                    "0 C", __LINE__);

    check_equal_int(21200, celsius_to_fahrenheit_hundredths(10000),
                    "100 C", __LINE__);

    check_equal_int(-4000, celsius_to_fahrenheit_hundredths(-4000),
                    "-40 C", __LINE__);

    check_equal_int(7421, celsius_to_fahrenheit_hundredths(2345),
                    "23.45 C", __LINE__);

    check_equal_int(3110, celsius_to_fahrenheit_hundredths(-50),
                    "-0.50 C", __LINE__);
}

static void test_format_reading(void)
{
    char message[48];

    format_reading(message, sizeof(message),
                   "Temperature", 2345, "C");

    check_equal_string("Temperature 23.45 C\r\n",
                       message, __LINE__);

    format_reading(message, sizeof(message),
                   "Temperature", 8, "C");

    check_equal_string("Temperature 0.08 C\r\n",
                       message, __LINE__);

    format_reading(message, sizeof(message),
                   "Temperature", -50, "C");

    check_equal_string("Temperature -0.50 C\r\n",
                       message, __LINE__);

    format_reading(message, sizeof(message),
                   "Temperature", -2500, "C");

    check_equal_string("Temperature -25.00 C\r\n",
                       message, __LINE__);

    format_reading(message, sizeof(message),
                   "Pressure", 101325, "hPa");

    check_equal_string("Pressure 1013.25 hPa\r\n",
                       message, __LINE__);
}

int main(void)
{
    test_temperature_matches_bosch_example();
    test_pressure_matches_bosch_example();
    test_humidity_always_between_0_and_100_percent();
    test_celsius_to_fahrenheit();
    test_format_reading();

    if (checks_failed > 0)
    {
        printf("FAILED: %d of %d checks\n",
               checks_failed, checks_run);
        return 1;
    }

    printf("PASS: %d checks\n", checks_run);
    return 0;
}
