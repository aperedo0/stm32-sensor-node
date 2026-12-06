#!/bin/sh
set -e

cd "$(dirname "$0")"

cc -Wall -Wextra -Werror -I../../Core/Inc \
   -o test_sensor_math \
   test_sensor_math.c ../../Core/Src/sensor_math.c

./test_sensor_math
