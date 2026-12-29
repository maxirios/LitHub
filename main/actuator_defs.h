#pragma once

#include <stdint.h>
#include "aw9523b.h"

#ifdef __cplusplus
extern "C" {
#endif

// Tipo de bus donde reside el pin fisico
typedef enum {
    AURA_BUS_GPIO = 0,     // GPIO directo del ESP32-S3 (i2c_addr se ignora)
    AURA_BUS_AW9523B = 1,  // Expansor I2C AW9523B (i2c_addr en 0x58..0x5B o AW9523_ADDR_AUTO)
} aura_pin_bus_t;

// Direccion logica del pin respecto al actuador
typedef enum {
    AURA_PIN_OUTPUT = 0,   // Envia senal de accionamiento al actuador / etapa biestable
    AURA_PIN_INPUT  = 1,   // Lee estado real del actuador / interruptor fisico
} aura_pin_dir_t;

// Modo electrico de disparo o lectura (por defecto: AURA_TRIG_RISING_EDGE = 0)
typedef enum {
    AURA_TRIG_RISING_EDGE = 0,  // Salida: pulso LOW->HIGH->LOW   | Entrada: conmuta en flanco 0->1
    AURA_TRIG_FALLING_EDGE,     // Salida: pulso HIGH->LOW->HIGH  | Entrada: conmuta en flanco 1->0
    AURA_TRIG_ACTIVE_HIGH,      // Salida: nivel ON=1, OFF=0      | Entrada: nivel continuo 1=ON, 0=OFF
    AURA_TRIG_ACTIVE_LOW,       // Salida: nivel ON=0, OFF=1      | Entrada: nivel continuo 0=ON, 1=OFF
} aura_trig_mode_t;

// Descriptor de mapeo pin <-> actuador (se permiten multiples entradas y/o salidas por actuador)
typedef struct {
    uint8_t actuator_idx;     // Indice del actuador (0 .. AURA_ACTUADORES_COUNT - 1)
    aura_pin_bus_t bus;       // AURA_BUS_AW9523B o AURA_BUS_GPIO
    uint8_t i2c_addr;         // 0x58..0x5B, AW9523_ADDR_AUTO (si hay 1 solo modulo), o 0 para GPIO
    int16_t pin;              // AW9523_PA0..AW9523_PB7 (o AW9523_P0_0..P1_7) o GPIO del ESP32-S3
    aura_pin_dir_t dir;       // AURA_PIN_OUTPUT o AURA_PIN_INPUT
    aura_trig_mode_t trigger; // Modo de disparo/lectura (0 = AURA_TRIG_RISING_EDGE por defecto)
} aura_actuator_pin_cfg_t;

#ifdef __cplusplus
}
#endif
