#pragma once

#include "actuator_defs.h"

// =============================================================================
// 1. Credenciales de la red ESP-MESH
// =============================================================================
// Copiar este archivo como main/config_local.h (ignorado por Git).
// El ID y la clave deben coincidir en Gateway, Centralizadores y Nodos Hoja.
#define MESH_ID_BYTES 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
#define MESH_AP_PASS  "CAMBIAR"   // minimo 8 caracteres (WPA2)

// =============================================================================
// 2. Actuadores locales y expansores I2C AW9523B
// =============================================================================
// El sistema soporta cualquier actuador controlado por pulso/flanco o por nivel
// (ej. reles con etapa biestable 74HC393N, reles directos, contactores, etc.).
// Se pueden encadenar hasta 4 modulos AW9523B en el bus I2C (0x58, 0x59, 0x5A, 0x5B)
// y combinar multiples pines de salida o lectura para un mismo actuador.

// Cantidad de canales de actuadores locales habilitados (1 a 8; la UI actual muestra hasta 5)
#define AURA_ACTUADORES_COUNT     4

// Duracion del pulso en milisegundos para salidas RISING_EDGE / FALLING_EDGE
#define AURA_ACTUADOR_PULSE_MS    50

// Periodo de muestreo I2C/GPIO para entradas de lectura (con antirrebote de 2 muestras)
#define AURA_ACTUADOR_POLL_MS     30

// Etiquetas opcionales por actuador (dejar "" para mostrar solo el numero en pantalla)
#define AURA_ACTUADOR_LABELS      { "", "", "", "" }

// Tabla de pines asociados a cada actuador (0 .. AURA_ACTUADORES_COUNT - 1).
// - i2c_addr: usar AW9523_ADDR_AUTO cuando hay 1 solo expansor, o 0x58..0x5B si hay varios.
// - pin en AW9523B: AW9523_PA0..AW9523_PA7 (Puerto 0) y AW9523_PB0..AW9523_PB7 (Puerto 1).
// - trigger:
//     * AURA_TRIG_RISING_EDGE  (por defecto): pulso LOW->HIGH->LOW en salida | flanco 0->1 en entrada
//     * AURA_TRIG_FALLING_EDGE              : pulso HIGH->LOW->HIGH en salida | flanco 1->0 en entrada
//     * AURA_TRIG_ACTIVE_HIGH               : nivel alto activo (1 = ON, 0 = OFF)
//     * AURA_TRIG_ACTIVE_LOW                : nivel bajo activo (0 = ON, 1 = OFF)
#define AURA_ACTUADOR_PINS \
    /* Actuador 1 (idx 0): salida por pulso en PB0 (P1_0), lectura continua en PA0 (P0_0) */ \
    { 0, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PB0, AURA_PIN_OUTPUT, AURA_TRIG_RISING_EDGE }, \
    { 0, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PA0, AURA_PIN_INPUT,  AURA_TRIG_ACTIVE_HIGH }, \
    /* Actuador 2 (idx 1): salida por pulso en PB1 (P1_1), lectura continua en PA1 (P0_1) */ \
    { 1, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PB1, AURA_PIN_OUTPUT, AURA_TRIG_RISING_EDGE }, \
    { 1, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PA1, AURA_PIN_INPUT,  AURA_TRIG_ACTIVE_HIGH }, \
    /* Actuador 3 (idx 2): salida por pulso en PB2 (P1_2), lectura continua en PA2 (P0_2) */ \
    { 2, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PB2, AURA_PIN_OUTPUT, AURA_TRIG_RISING_EDGE }, \
    { 2, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PA2, AURA_PIN_INPUT,  AURA_TRIG_ACTIVE_HIGH }, \
    /* Actuador 4 (idx 3): salida por pulso en PB3 (P1_3), lectura continua en PA3 (P0_3) */ \
    { 3, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PB3, AURA_PIN_OUTPUT, AURA_TRIG_RISING_EDGE }, \
    { 3, AURA_BUS_AW9523B, AW9523_ADDR_AUTO, AW9523_PA3, AURA_PIN_INPUT,  AURA_TRIG_ACTIVE_HIGH },
