#include "relay_ctrl.h"
#include "actuator_defs.h"

#if __has_include("config_local.h")
#include "config_local.h"
#endif

#include <string.h>
#include "aw9523b.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "actuator_ctrl";

#ifndef AURA_ACTUADORES_COUNT
#define AURA_ACTUADORES_COUNT 4
#endif

#ifndef AURA_ACTUADOR_PULSE_MS
#define AURA_ACTUADOR_PULSE_MS 50
#endif

#ifndef AURA_ACTUADOR_POLL_MS
#define AURA_ACTUADOR_POLL_MS 30
#endif

#define AURA_ACTUATOR_SENTINEL_IDX 0xFF
#define AURA_FEEDBACK_MARGIN_MS    120

typedef struct {
    aura_actuator_pin_cfg_t cfg;
    uint8_t resolved_addr;
    bool hw_ready;
    // Estado runtime para salidas por pulso
    bool pulse_active;
    int64_t pulse_end_us;
    // Estado runtime para entradas con debounce de 2 muestras
    int last_raw;
    int stable_lvl;
} pin_runtime_t;

typedef struct {
    const char *label;
    bool state;
    bool has_cfg_feedback;
    bool has_hw_feedback;
    bool awaiting_feedback;
    int64_t feedback_deadline_us;
} actuator_slot_t;

static const aura_actuator_pin_cfg_t s_raw_pin_cfgs[] = {
#ifdef AURA_ACTUADOR_PINS
    AURA_ACTUADOR_PINS
#endif
    { .actuator_idx = AURA_ACTUATOR_SENTINEL_IDX }
};

#define RAW_PIN_ARRAY_LEN (sizeof(s_raw_pin_cfgs) / sizeof(s_raw_pin_cfgs[0]))

static pin_runtime_t s_pins[RAW_PIN_ARRAY_LEN];
static size_t s_pin_count = 0;

static actuator_slot_t s_actuators[AURA_MAX_LOCAL_ACTUATORS];
static int s_actuator_count = 0;

static SemaphoreHandle_t s_ctrl_mutex = NULL;
static TaskHandle_t s_io_task_handle = NULL;
static relay_ctrl_change_cb_t s_change_cb = NULL;

static bool es_pin_reservado_pantalla(int gpio)
{
    static const int reservados[] = {
        0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 14, 17, 18, 19, 20, 21,
        33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48
    };
    for (size_t i = 0; i < sizeof(reservados) / sizeof(reservados[0]); i++) {
        if (gpio == reservados[i]) {
            return true;
        }
    }
    return false;
}

static const char *trig_mode_str(aura_trig_mode_t m)
{
    switch (m) {
        case AURA_TRIG_RISING_EDGE:  return "RISING_EDGE";
        case AURA_TRIG_FALLING_EDGE: return "FALLING_EDGE";
        case AURA_TRIG_ACTIVE_HIGH:  return "ACTIVE_HIGH";
        case AURA_TRIG_ACTIVE_LOW:   return "ACTIVE_LOW";
        default:                     return "UNKNOWN";
    }
}

// Nivel electrico en reposo (estado OFF o fuera de pulso) para un pin de salida
static int output_idle_level(aura_trig_mode_t trig, bool initial_on)
{
    switch (trig) {
        case AURA_TRIG_RISING_EDGE:
            return 0; // Reposo LOW, pulso HIGH
        case AURA_TRIG_FALLING_EDGE:
            return 1; // Reposo HIGH, pulso LOW
        case AURA_TRIG_ACTIVE_HIGH:
            return initial_on ? 1 : 0;
        case AURA_TRIG_ACTIVE_LOW:
            return initial_on ? 0 : 1;
        default:
            return 0;
    }
}

static esp_err_t write_hw_pin(const pin_runtime_t *p, int level)
{
    if (!p->hw_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (p->cfg.bus == AURA_BUS_AW9523B) {
        return aw9523b_write_pin(p->resolved_addr, (uint8_t)p->cfg.pin, level);
    }
    return gpio_set_level((gpio_num_t)p->cfg.pin, level ? 1 : 0);
}

static int read_hw_pin_from_cache(const pin_runtime_t *p,
                                  const uint16_t aw_masks[AW9523B_MAX_DEVICES],
                                  const bool aw_read_ok[AW9523B_MAX_DEVICES])
{
    if (!p->hw_ready) {
        return -1;
    }
    if (p->cfg.bus == AURA_BUS_AW9523B) {
        int slot = (int)(p->resolved_addr - AW9523B_ADDR_MIN);
        if (slot < 0 || slot >= AW9523B_MAX_DEVICES || !aw_read_ok[slot]) {
            return -1;
        }
        return ((aw_masks[slot] >> p->cfg.pin) & 0x01U) ? 1 : 0;
    }
    return gpio_get_level((gpio_num_t)p->cfg.pin) ? 1 : 0;
}

static void poll_aw9523b_devices(uint16_t aw_masks[AW9523B_MAX_DEVICES],
                                 bool aw_read_ok[AW9523B_MAX_DEVICES])
{
    bool needed[AW9523B_MAX_DEVICES] = { false };
    for (size_t i = 0; i < s_pin_count; i++) {
        if (s_pins[i].hw_ready &&
            s_pins[i].cfg.bus == AURA_BUS_AW9523B &&
            s_pins[i].cfg.dir == AURA_PIN_INPUT) {
            int slot = (int)(s_pins[i].resolved_addr - AW9523B_ADDR_MIN);
            if (slot >= 0 && slot < AW9523B_MAX_DEVICES) {
                needed[slot] = true;
            }
        }
    }

    for (int s = 0; s < AW9523B_MAX_DEVICES; s++) {
        aw_masks[s] = 0;
        aw_read_ok[s] = false;
        if (needed[s]) {
            uint8_t addr = (uint8_t)(AW9523B_ADDR_MIN + s);
            if (aw9523b_read_ports(addr, &aw_masks[s]) == ESP_OK) {
                aw_read_ok[s] = true;
            }
        }
    }
}

static void sync_level_outputs_locked(int idx, bool on)
{
    for (size_t i = 0; i < s_pin_count; i++) {
        pin_runtime_t *p = &s_pins[i];
        if (!p->hw_ready || p->cfg.actuator_idx != idx || p->cfg.dir != AURA_PIN_OUTPUT) {
            continue;
        }
        if (p->cfg.trigger == AURA_TRIG_ACTIVE_HIGH) {
            write_hw_pin(p, on ? 1 : 0);
        } else if (p->cfg.trigger == AURA_TRIG_ACTIVE_LOW) {
            write_hw_pin(p, on ? 0 : 1);
        }
    }
}

static void actuator_io_task(void *arg)
{
    (void)arg;
    int64_t next_poll_us = esp_timer_get_time();

    while (true) {
        int64_t now = esp_timer_get_time();
        int64_t earliest_us = next_poll_us;

        xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
        for (size_t i = 0; i < s_pin_count; i++) {
            if (s_pins[i].pulse_active && s_pins[i].pulse_end_us < earliest_us) {
                earliest_us = s_pins[i].pulse_end_us;
            }
        }
        xSemaphoreGive(s_ctrl_mutex);

        int64_t wait_us = earliest_us - now;
        uint32_t wait_ms = 1;
        if (wait_us <= 0) {
            wait_ms = 0;
        } else {
            wait_ms = (uint32_t)((wait_us + 999) / 1000);
            if (wait_ms > AURA_ACTUADOR_POLL_MS) {
                wait_ms = AURA_ACTUADOR_POLL_MS;
            }
        }

        if (wait_ms > 0) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
        }

        now = esp_timer_get_time();
        bool pulse_just_ended = false;

        // 1. Restaurar nivel de reposo en pulsos vencidos
        xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
        for (size_t i = 0; i < s_pin_count; i++) {
            pin_runtime_t *p = &s_pins[i];
            if (p->pulse_active && now >= p->pulse_end_us) {
                int idle_lvl = output_idle_level(p->cfg.trigger, false);
                write_hw_pin(p, idle_lvl);
                p->pulse_active = false;
                pulse_just_ended = true;
            }
        }
        xSemaphoreGive(s_ctrl_mutex);

        // 2. Muestreo y antirrebote de entradas
        if (now >= next_poll_us || pulse_just_ended) {
            next_poll_us = now + (int64_t)AURA_ACTUADOR_POLL_MS * 1000LL;

            uint16_t aw_masks[AW9523B_MAX_DEVICES];
            bool aw_read_ok[AW9523B_MAX_DEVICES];
            poll_aw9523b_devices(aw_masks, aw_read_ok);

            int changed_idxs[AURA_MAX_LOCAL_ACTUATORS];
            bool changed_states[AURA_MAX_LOCAL_ACTUATORS];
            int changed_cnt = 0;
            relay_ctrl_change_cb_t cb_snapshot = NULL;

            xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
            cb_snapshot = s_change_cb;

            bool edge_toggle[AURA_MAX_LOCAL_ACTUATORS] = { false };
            bool has_level_input[AURA_MAX_LOCAL_ACTUATORS] = { false };
            bool level_state_acc[AURA_MAX_LOCAL_ACTUATORS] = { false };

            for (size_t i = 0; i < s_pin_count; i++) {
                pin_runtime_t *p = &s_pins[i];
                if (!p->hw_ready || p->cfg.dir != AURA_PIN_INPUT) {
                    continue;
                }
                int raw = read_hw_pin_from_cache(p, aw_masks, aw_read_ok);
                if (raw < 0) {
                    continue;
                }

                // Antirrebote de 2 lecturas consecutivas iguales
                if (raw == p->last_raw && raw != p->stable_lvl) {
                    int prev = p->stable_lvl;
                    p->stable_lvl = raw;
                    if (p->cfg.trigger == AURA_TRIG_RISING_EDGE && prev == 0 && raw == 1) {
                        edge_toggle[p->cfg.actuator_idx] = true;
                    } else if (p->cfg.trigger == AURA_TRIG_FALLING_EDGE && prev == 1 && raw == 0) {
                        edge_toggle[p->cfg.actuator_idx] = true;
                    }
                }
                p->last_raw = raw;

                if (p->cfg.trigger == AURA_TRIG_ACTIVE_HIGH) {
                    has_level_input[p->cfg.actuator_idx] = true;
                    if (p->stable_lvl == 1) {
                        level_state_acc[p->cfg.actuator_idx] = true;
                    }
                } else if (p->cfg.trigger == AURA_TRIG_ACTIVE_LOW) {
                    has_level_input[p->cfg.actuator_idx] = true;
                    if (p->stable_lvl == 0) {
                        level_state_acc[p->cfg.actuator_idx] = true;
                    }
                }
            }

            for (int a = 0; a < s_actuator_count; a++) {
                bool next_st = s_actuators[a].state;
                if (has_level_input[a]) {
                    next_st = level_state_acc[a];
                } else if (edge_toggle[a]) {
                    next_st = !s_actuators[a].state;
                    sync_level_outputs_locked(a, next_st);
                }

                if (next_st != s_actuators[a].state) {
                    s_actuators[a].state = next_st;
                    s_actuators[a].awaiting_feedback = false;
                    changed_idxs[changed_cnt] = a;
                    changed_states[changed_cnt] = next_st;
                    changed_cnt++;
                    ESP_LOGI(TAG, "Actuador %d (%s) lectura real -> %s",
                             a + 1,
                             s_actuators[a].label[0] ? s_actuators[a].label : "sin etiqueta",
                             next_st ? "ON" : "OFF");
                } else if (s_actuators[a].awaiting_feedback &&
                           now >= s_actuators[a].feedback_deadline_us) {
                    s_actuators[a].awaiting_feedback = false;
                    ESP_LOGW(TAG,
                             "Actuador %d: pulso enviado pero la entrada de lectura mantuvo %s",
                             a + 1, s_actuators[a].state ? "ON" : "OFF");
                }
            }

            xSemaphoreGive(s_ctrl_mutex);

            if (cb_snapshot) {
                for (int c = 0; c < changed_cnt; c++) {
                    cb_snapshot(changed_idxs[c], changed_states[c]);
                }
            }
        }
    }
}

esp_err_t relay_ctrl_init(void)
{
    if (s_ctrl_mutex == NULL) {
        s_ctrl_mutex = xSemaphoreCreateMutex();
        if (s_ctrl_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    s_actuator_count = AURA_ACTUADORES_COUNT;
    if (s_actuator_count < 1) s_actuator_count = 1;
    if (s_actuator_count > AURA_MAX_LOCAL_ACTUATORS) s_actuator_count = AURA_MAX_LOCAL_ACTUATORS;

    static const char *const cfg_labels[] =
#ifdef AURA_ACTUADOR_LABELS
        AURA_ACTUADOR_LABELS;
#else
        { "" };
#endif
    size_t cfg_labels_len = sizeof(cfg_labels) / sizeof(cfg_labels[0]);

    for (int i = 0; i < AURA_MAX_LOCAL_ACTUATORS; i++) {
        s_actuators[i].label = (i < (int)cfg_labels_len && cfg_labels[i]) ? cfg_labels[i] : "";
        s_actuators[i].state = false;
        s_actuators[i].has_cfg_feedback = false;
        s_actuators[i].has_hw_feedback = false;
        s_actuators[i].awaiting_feedback = false;
        s_actuators[i].feedback_deadline_us = 0;
    }

    s_pin_count = 0;
    bool uses_aw9523b = false;
    for (size_t i = 0; i < RAW_PIN_ARRAY_LEN; i++) {
        if (s_raw_pin_cfgs[i].actuator_idx == AURA_ACTUATOR_SENTINEL_IDX) {
            break;
        }
        if (s_raw_pin_cfgs[i].actuator_idx >= s_actuator_count) {
            ESP_LOGW(TAG, "Ignorando pin para actuador %u fuera de rango (count=%d)",
                     (unsigned)s_raw_pin_cfgs[i].actuator_idx, s_actuator_count);
            continue;
        }
        memset(&s_pins[s_pin_count], 0, sizeof(pin_runtime_t));
        s_pins[s_pin_count].cfg = s_raw_pin_cfgs[i];
        if (s_raw_pin_cfgs[i].bus == AURA_BUS_AW9523B) {
            uses_aw9523b = true;
        }
        if (s_raw_pin_cfgs[i].dir == AURA_PIN_INPUT) {
            s_actuators[s_raw_pin_cfgs[i].actuator_idx].has_cfg_feedback = true;
        }
        s_pin_count++;
    }

    uint8_t auto_addr = 0;
    if (uses_aw9523b) {
        aw9523b_scan_bus(&auto_addr);
    }

    // Resolver direcciones AW9523B y agrupar mascaras por dispositivo (0x58..0x5B)
    bool aw_used[AW9523B_MAX_DEVICES] = { false };
    uint16_t aw_dir_in[AW9523B_MAX_DEVICES] = { 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF };
    uint16_t aw_init_out[AW9523B_MAX_DEVICES] = { 0, 0, 0, 0 };

    for (size_t i = 0; i < s_pin_count; i++) {
        pin_runtime_t *p = &s_pins[i];
        if (p->cfg.bus != AURA_BUS_AW9523B) {
            continue;
        }
        if (p->cfg.pin < 0 || p->cfg.pin > 15) {
            ESP_LOGE(TAG, "Pin AW9523B %d invalido (debe ser 0..15)", (int)p->cfg.pin);
            continue;
        }
        uint8_t addr = (p->cfg.i2c_addr == AW9523_ADDR_AUTO) ? auto_addr : p->cfg.i2c_addr;
        if (addr < AW9523B_ADDR_MIN || addr > AW9523B_ADDR_MAX) {
            ESP_LOGW(TAG, "Actuador %u: sin AW9523B disponible para pin %s",
                     (unsigned)p->cfg.actuator_idx + 1, aw9523b_pin_name((uint8_t)p->cfg.pin));
            continue;
        }
        p->resolved_addr = addr;
        int slot = (int)(addr - AW9523B_ADDR_MIN);
        aw_used[slot] = true;

        uint16_t bit = (uint16_t)(1U << p->cfg.pin);
        if (p->cfg.dir == AURA_PIN_OUTPUT) {
            aw_dir_in[slot] &= (uint16_t)~bit;
            if (output_idle_level(p->cfg.trigger, false)) {
                aw_init_out[slot] |= bit;
            }
        } else {
            aw_dir_in[slot] |= bit;
        }
    }

    for (int s = 0; s < AW9523B_MAX_DEVICES; s++) {
        if (!aw_used[s]) {
            continue;
        }
        uint8_t addr = (uint8_t)(AW9523B_ADDR_MIN + s);
        if (aw9523b_init_device(addr, aw_dir_in[s], aw_init_out[s]) == ESP_OK) {
            for (size_t i = 0; i < s_pin_count; i++) {
                if (s_pins[i].cfg.bus == AURA_BUS_AW9523B && s_pins[i].resolved_addr == addr) {
                    s_pins[i].hw_ready = true;
                }
            }
        }
    }

    // Configurar pines GPIO directos del ESP32-S3
    for (size_t i = 0; i < s_pin_count; i++) {
        pin_runtime_t *p = &s_pins[i];
        if (p->cfg.bus != AURA_BUS_GPIO) {
            continue;
        }
        int pin = p->cfg.pin;
        if (pin < 0 || es_pin_reservado_pantalla(pin)) {
            ESP_LOGW(TAG, "GPIO %d reservado o invalido para actuador %u",
                     pin, (unsigned)p->cfg.actuator_idx + 1);
            continue;
        }
        if (p->cfg.dir == AURA_PIN_OUTPUT && GPIO_IS_VALID_OUTPUT_GPIO(pin)) {
            int idle = output_idle_level(p->cfg.trigger, false);
            gpio_set_level((gpio_num_t)pin, idle);
            gpio_config_t io_conf = {
                .pin_bit_mask = (1ULL << pin),
                .mode = GPIO_MODE_OUTPUT,
                .pull_up_en = GPIO_PULLUP_DISABLE,
                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                .intr_type = GPIO_INTR_DISABLE,
            };
            if (gpio_config(&io_conf) == ESP_OK) {
                gpio_set_level((gpio_num_t)pin, idle);
                p->hw_ready = true;
            }
        } else if (p->cfg.dir == AURA_PIN_INPUT && GPIO_IS_VALID_GPIO(pin)) {
            gpio_config_t io_conf = {
                .pin_bit_mask = (1ULL << pin),
                .mode = GPIO_MODE_INPUT,
                .pull_up_en = GPIO_PULLUP_DISABLE,
                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                .intr_type = GPIO_INTR_DISABLE,
            };
            if (gpio_config(&io_conf) == ESP_OK) {
                p->hw_ready = true;
            }
        }
    }

    // Lectura sincrona inicial para que la pantalla arranque con el estado real del hardware
    uint16_t aw_masks[AW9523B_MAX_DEVICES];
    bool aw_read_ok[AW9523B_MAX_DEVICES];
    poll_aw9523b_devices(aw_masks, aw_read_ok);

    bool any_hw_pin = false;
    for (size_t i = 0; i < s_pin_count; i++) {
        pin_runtime_t *p = &s_pins[i];
        if (!p->hw_ready) {
            continue;
        }
        any_hw_pin = true;

        if (p->cfg.dir == AURA_PIN_INPUT) {
            s_actuators[p->cfg.actuator_idx].has_hw_feedback = true;
            int lvl = read_hw_pin_from_cache(p, aw_masks, aw_read_ok);
            if (lvl < 0) lvl = 0;
            p->last_raw = lvl;
            p->stable_lvl = lvl;

            if (p->cfg.trigger == AURA_TRIG_ACTIVE_HIGH && lvl == 1) {
                s_actuators[p->cfg.actuator_idx].state = true;
            } else if (p->cfg.trigger == AURA_TRIG_ACTIVE_LOW && lvl == 0) {
                s_actuators[p->cfg.actuator_idx].state = true;
            }
        }

        if (p->cfg.bus == AURA_BUS_AW9523B) {
            ESP_LOGI(TAG, "Actuador %u: AW9523B[0x%02X] %s (%s, %s)",
                     (unsigned)p->cfg.actuator_idx + 1,
                     p->resolved_addr,
                     aw9523b_pin_name((uint8_t)p->cfg.pin),
                     p->cfg.dir == AURA_PIN_INPUT ? "INPUT" : "OUTPUT",
                     trig_mode_str(p->cfg.trigger));
        } else {
            ESP_LOGI(TAG, "Actuador %u: GPIO %d (%s, %s)",
                     (unsigned)p->cfg.actuator_idx + 1,
                     (int)p->cfg.pin,
                     p->cfg.dir == AURA_PIN_INPUT ? "INPUT" : "OUTPUT",
                     trig_mode_str(p->cfg.trigger));
        }
    }

    for (int a = 0; a < s_actuator_count; a++) {
        sync_level_outputs_locked(a, s_actuators[a].state);
        ESP_LOGI(TAG, "Actuador %d ('%s') listo -> estado inicial %s (feedback_hw=%s)",
                 a + 1,
                 s_actuators[a].label,
                 s_actuators[a].state ? "ON" : "OFF",
                 s_actuators[a].has_hw_feedback ? "si" : "no");
    }

    if (any_hw_pin && s_io_task_handle == NULL) {
        xTaskCreate(actuator_io_task, "actuator_io", 3072, NULL, 4, &s_io_task_handle);
    }

    return ESP_OK;
}

int relay_ctrl_get_count(void)
{
    return s_actuator_count > 0 ? s_actuator_count : AURA_ACTUADORES_COUNT;
}

bool relay_ctrl_get_state(int idx)
{
    if (idx < 0 || idx >= AURA_MAX_LOCAL_ACTUATORS) {
        return false;
    }
    bool st = false;
    if (s_ctrl_mutex) {
        xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
        st = s_actuators[idx].state;
        xSemaphoreGive(s_ctrl_mutex);
    } else {
        st = s_actuators[idx].state;
    }
    return st;
}

bool relay_ctrl_has_feedback(int idx)
{
    if (idx < 0 || idx >= AURA_MAX_LOCAL_ACTUATORS) {
        return false;
    }
    return s_actuators[idx].has_hw_feedback;
}

void relay_ctrl_register_cb(relay_ctrl_change_cb_t cb)
{
    if (s_ctrl_mutex) {
        xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
        s_change_cb = cb;
        xSemaphoreGive(s_ctrl_mutex);
    } else {
        s_change_cb = cb;
    }
}

static bool dispatch_actuator_action(int idx, bool desired_on, bool force_pulse)
{
    if (idx < 0 || idx >= s_actuator_count || !s_ctrl_mutex) {
        return false;
    }

    int64_t now = esp_timer_get_time();
    bool started_pulse = false;
    bool result_state = false;

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    bool cur_state = s_actuators[idx].state;

    if (!force_pulse && cur_state == desired_on) {
        sync_level_outputs_locked(idx, desired_on);
        xSemaphoreGive(s_ctrl_mutex);
        return cur_state;
    }

    for (size_t i = 0; i < s_pin_count; i++) {
        pin_runtime_t *p = &s_pins[i];
        if (!p->hw_ready || p->cfg.actuator_idx != idx || p->cfg.dir != AURA_PIN_OUTPUT) {
            continue;
        }
        if (p->cfg.trigger == AURA_TRIG_ACTIVE_HIGH) {
            write_hw_pin(p, desired_on ? 1 : 0);
        } else if (p->cfg.trigger == AURA_TRIG_ACTIVE_LOW) {
            write_hw_pin(p, desired_on ? 0 : 1);
        } else {
            int active_lvl = (p->cfg.trigger == AURA_TRIG_RISING_EDGE) ? 1 : 0;
            write_hw_pin(p, active_lvl);
            p->pulse_active = true;
            p->pulse_end_us = now + (int64_t)AURA_ACTUADOR_PULSE_MS * 1000LL;
            started_pulse = true;
        }
    }

    if (s_actuators[idx].has_hw_feedback) {
        if (started_pulse) {
            s_actuators[idx].awaiting_feedback = true;
            s_actuators[idx].feedback_deadline_us =
                now + (int64_t)(AURA_ACTUADOR_PULSE_MS + AURA_FEEDBACK_MARGIN_MS) * 1000LL;
        }
        result_state = s_actuators[idx].state;
        ESP_LOGI(TAG, "Actuador %d: disparo enviado (esperando confirmacion en pin de lectura)",
                 idx + 1);
    } else {
        s_actuators[idx].state = desired_on;
        result_state = desired_on;
        ESP_LOGI(TAG, "Actuador %d (%s) -> %s",
                 idx + 1,
                 s_actuators[idx].label[0] ? s_actuators[idx].label : "sin etiqueta",
                 desired_on ? "ON" : "OFF");
    }

    xSemaphoreGive(s_ctrl_mutex);

    if (started_pulse && s_io_task_handle) {
        xTaskNotifyGive(s_io_task_handle);
    }
    return result_state;
}

void relay_ctrl_set_state(int idx, bool on)
{
    (void)dispatch_actuator_action(idx, on, false);
}

bool relay_ctrl_toggle(int idx)
{
    if (idx < 0 || idx >= s_actuator_count) {
        return false;
    }
    bool next = !relay_ctrl_get_state(idx);
    return dispatch_actuator_action(idx, next, true);
}

const char *relay_ctrl_get_label(int idx)
{
    if (idx < 0 || idx >= AURA_MAX_LOCAL_ACTUATORS) {
        return "";
    }
    return s_actuators[idx].label ? s_actuators[idx].label : "";
}

int relay_ctrl_get_gpio(int idx)
{
    if (idx < 0 || idx >= AURA_MAX_LOCAL_ACTUATORS) {
        return -1;
    }
    for (size_t i = 0; i < s_pin_count; i++) {
        if (s_pins[i].cfg.actuator_idx == idx && s_pins[i].cfg.dir == AURA_PIN_OUTPUT) {
            return s_pins[i].cfg.pin;
        }
    }
    return -1;
}
