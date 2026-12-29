#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AURA_MAX_LOCAL_RELAYS     8
#define AURA_MAX_LOCAL_ACTUATORS  AURA_MAX_LOCAL_RELAYS

// Callback invocado cuando cambia el estado real de un actuador local (ej. por entrada fisica)
typedef void (*relay_ctrl_change_cb_t)(int idx, bool new_state);

// Inicializa expansores AW9523B / GPIOs de actuadores locales definidos en main/config_local.h
esp_err_t relay_ctrl_init(void);

// Cantidad de actuadores locales configurados (1 a AURA_MAX_LOCAL_ACTUATORS)
int relay_ctrl_get_count(void);

// Obtiene el estado actual (true = ON, false = OFF) del actuador idx (0..count-1)
bool relay_ctrl_get_state(int idx);

// Solicita llevar el actuador idx al estado deseado (dispara nivel o pulso segun config)
void relay_ctrl_set_state(int idx, bool on);

// Conmuta el actuador idx y retorna su estado inmediato (si tiene entrada real, se confirma por lectura)
bool relay_ctrl_toggle(int idx);

// Retorna true si el actuador idx posee al menos un pin de lectura activo en hardware
bool relay_ctrl_has_feedback(int idx);

// Registra un callback para notificar cambios de estado detectados en entradas de lectura
void relay_ctrl_register_cb(relay_ctrl_change_cb_t cb);

// Retorna la etiqueta configurada para el actuador idx ("" si no tiene)
const char *relay_ctrl_get_label(int idx);

// Retorna el primer pin de salida configurado para el actuador idx (-1 si no tiene)
int relay_ctrl_get_gpio(int idx);

#ifdef __cplusplus
}
#endif
