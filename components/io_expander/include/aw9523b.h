#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Rango de direcciones I2C de 7 bits seleccionables por AD1/AD0 (hasta 4 modulos simultaneos)
#define AW9523B_ADDR_MIN     0x58
#define AW9523B_ADDR_MAX     0x5B
#define AW9523B_MAX_DEVICES  4

// Valor centinela para autodetectar la direccion cuando solo se conecta 1 modulo AW9523B
#define AW9523_ADDR_AUTO     0x00

// Pines del Puerto 0 (bits 0..7)
#define AW9523_P0_0          0
#define AW9523_P0_1          1
#define AW9523_P0_2          2
#define AW9523_P0_3          3
#define AW9523_P0_4          4
#define AW9523_P0_5          5
#define AW9523_P0_6          6
#define AW9523_P0_7          7

// Pines del Puerto 1 (bits 8..15)
#define AW9523_P1_0          8
#define AW9523_P1_1          9
#define AW9523_P1_2          10
#define AW9523_P1_3          11
#define AW9523_P1_4          12
#define AW9523_P1_5          13
#define AW9523_P1_6          14
#define AW9523_P1_7          15

// Alias de serigrafia del modulo Waveshare AW9523B IO Expansion Board (PA0..PA7 = P0, PB0..PB7 = P1)
#define AW9523_PA0           AW9523_P0_0
#define AW9523_PA1           AW9523_P0_1
#define AW9523_PA2           AW9523_P0_2
#define AW9523_PA3           AW9523_P0_3
#define AW9523_PA4           AW9523_P0_4
#define AW9523_PA5           AW9523_P0_5
#define AW9523_PA6           AW9523_P0_6
#define AW9523_PA7           AW9523_P0_7

#define AW9523_PB0           AW9523_P1_0
#define AW9523_PB1           AW9523_P1_1
#define AW9523_PB2           AW9523_P1_2
#define AW9523_PB3           AW9523_P1_3
#define AW9523_PB4           AW9523_P1_4
#define AW9523_PB5           AW9523_P1_5
#define AW9523_PB6           AW9523_P1_6
#define AW9523_PB7           AW9523_P1_7

// Escanea las 4 direcciones 0x58..0x5B verificando REG_ID == 0x23 y retorna la primera detectada en *out_first_addr
esp_err_t aw9523b_scan_bus(uint8_t *out_first_addr);

// Inicializa un AW9523B sin glitches (Hi-Z -> Push-Pull -> precarga Output -> aplica Config: 1=in, 0=out)
esp_err_t aw9523b_init_device(uint8_t i2c_addr, uint16_t dir_input_mask, uint16_t initial_out_mask);

// Retorna true si el modulo en i2c_addr (0x58..0x5B) respondio con ID 0x23
bool aw9523b_is_present(uint8_t i2c_addr);

// Escribe nivel logico (0 o 1) en un pin de salida (0..15) del modulo en i2c_addr
esp_err_t aw9523b_write_pin(uint8_t i2c_addr, uint8_t pin, int level);

// Lee en bloque los 16 pines (Input_Port0 en bits 0..7, Input_Port1 en bits 8..15)
esp_err_t aw9523b_read_ports(uint8_t i2c_addr, uint16_t *out_levels_mask);

// Retorna nombre legible del pin (ej. "PA0/P0_0" o "PB3/P1_3")
const char *aw9523b_pin_name(uint8_t pin);

#ifdef __cplusplus
}
#endif
