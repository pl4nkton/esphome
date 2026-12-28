#pragma once

/*
 * Minimal platform compatibility header for the ST VL53L0X API.
 *
 * The original vendor header carried a restrictive notice and declared the
 * old Windows/serial platform interface, which is not used by this ESPHome
 * port. Only the constants required by the BSD-licensed ST API and the
 * ESPHome platform layer are kept here.
 */

#include <stdint.h>
#include <stddef.h>

#define I2C 0x01
#define SPI 0x00

#define COMMS_BUFFER_SIZE 64
#define BYTES_PER_WORD 2
#define BYTES_PER_DWORD 4
#define VL53L0X_MAX_STRING_LENGTH_PLT 256
