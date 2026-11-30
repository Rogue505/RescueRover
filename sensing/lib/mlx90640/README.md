# Melexis MLX90640 library (bundled)

From https://github.com/melexis/mlx90640-library (commit f6be7ca, Feb 2023), Apache 2.0.
See LICENSE-Melexis-Apache-2.0.txt. These files are unchanged:

- MLX90640_API.c
- MLX90640_API.h
- MLX90640_I2C_Driver.h

The 5 hardware I2C functions declared in MLX90640_I2C_Driver.h are written for
the Pico 2 in ../../src/rescuerover.c. Do not add Melexis' own RPi/mbed drivers.
