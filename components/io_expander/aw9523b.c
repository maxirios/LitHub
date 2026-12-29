#include "aw9523b.h"
#include "bsp_display.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "aw9523b";

// Registros internos AW9523B (datasheet v1.5 Tabla 4)
#define AW9523B_REG_INPUT_PORT0   0x00
#define AW9523B_REG_INPUT_PORT1   0x01
#define AW9523B_REG_OUTPUT_PORT0  0x02
#define AW9523B_REG_OUTPUT_PORT1  0x03
#define AW9523B_REG_CONFIG_PORT0  0x04
#define AW9523B_REG_CONFIG_PORT1  0x05
#define AW9523B_REG_INT_PORT0     0x06
#define AW9523B_REG_INT_PORT1     0x07
#define AW9523B_REG_ID            0x10
#define AW9523B_REG_GCR           0x11
#define AW9523B_REG_LED_MODE0     0x12
#define AW9523B_REG_LED_MODE1     0x13

#define AW9523B_CHIP_ID           0x23
#define AW9523B_GCR_P0_PUSHPULL   (1U << 4) // D[4]=1: P0 Push-Pull; D[7:5] y D[3:2] deben ser 0

#define AW9523B_I2C_TIMEOUT_MS    50

typedef struct {
    bool present;
    uint16_t out_cache;
    uint16_t dir_input_mask;
} aw9523b_dev_t;

static aw9523b_dev_t s_devs[AW9523B_MAX_DEVICES];

static inline bool addr_valid(uint8_t addr)
{
    return (addr >= AW9523B_ADDR_MIN && addr <= AW9523B_ADDR_MAX);
}

static inline int addr_to_slot(uint8_t addr)
{
    return (int)(addr - AW9523B_ADDR_MIN);
}

static esp_err_t write_reg_unlocked(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_write_to_device(BSP_I2C_NUM, addr, buf, sizeof(buf),
                                      pdMS_TO_TICKS(AW9523B_I2C_TIMEOUT_MS));
}

static esp_err_t read_reg_unlocked(uint8_t addr, uint8_t reg, uint8_t *out_val)
{
    return i2c_master_write_read_device(BSP_I2C_NUM, addr, &reg, 1, out_val, 1,
                                        pdMS_TO_TICKS(AW9523B_I2C_TIMEOUT_MS));
}

esp_err_t aw9523b_scan_bus(uint8_t *out_first_addr)
{
    if (out_first_addr) {
        *out_first_addr = 0;
    }

    esp_err_t err = bsp_i2c_init();
    if (err != ESP_OK) {
        return err;
    }

    int found = 0;
    for (uint8_t addr = AW9523B_ADDR_MIN; addr <= AW9523B_ADDR_MAX; addr++) {
        uint8_t chip_id = 0;
        if (bsp_i2c_lock(AW9523B_I2C_TIMEOUT_MS) != ESP_OK) {
            continue;
        }
        esp_err_t r = read_reg_unlocked(addr, AW9523B_REG_ID, &chip_id);
        bsp_i2c_unlock();

        if (r == ESP_OK && chip_id == AW9523B_CHIP_ID) {
            ESP_LOGI(TAG, "Expansor AW9523B detectado en 0x%02X (ID=0x%02X)", addr, chip_id);
            if (found == 0 && out_first_addr) {
                *out_first_addr = addr;
            }
            found++;
        }
    }

    if (found == 0) {
        ESP_LOGW(TAG, "Ningun modulo AW9523B respondio en el rango 0x58..0x5B");
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t aw9523b_init_device(uint8_t i2c_addr, uint16_t dir_input_mask, uint16_t initial_out_mask)
{
    if (!addr_valid(i2c_addr)) {
        ESP_LOGE(TAG, "Direccion I2C 0x%02X fuera de rango (0x58..0x5B)", i2c_addr);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = bsp_i2c_init();
    if (err != ESP_OK) {
        return err;
    }

    int slot = addr_to_slot(i2c_addr);
    s_devs[slot].present = false;

    if (bsp_i2c_lock(AW9523B_I2C_TIMEOUT_MS) != ESP_OK) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t chip_id = 0;
    err = read_reg_unlocked(i2c_addr, AW9523B_REG_ID, &chip_id);
    if (err != ESP_OK || chip_id != AW9523B_CHIP_ID) {
        bsp_i2c_unlock();
        ESP_LOGW(TAG, "AW9523B en 0x%02X no disponible (err=%s, id=0x%02X)",
                 i2c_addr, esp_err_to_name(err), chip_id);
        return (err != ESP_OK) ? err : ESP_ERR_INVALID_RESPONSE;
    }

    // 1. Pasar todos los pines a entrada (alta impedancia) para evitar pulsos espurios
    err = write_reg_unlocked(i2c_addr, AW9523B_REG_CONFIG_PORT0, 0xFF);
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_CONFIG_PORT1, 0xFF);

    // 2. Modo GPIO en los 16 pines (desactiva dimmer de corriente LED) e interrupciones apagadas
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_LED_MODE0, 0xFF);
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_LED_MODE1, 0xFF);
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_INT_PORT0, 0xFF);
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_INT_PORT1, 0xFF);

    // 3. Configurar P0 en Push-Pull igual que P1 (GCR.GPOMD = 1)
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_GCR, AW9523B_GCR_P0_PUSHPULL);

    // 4. Precargar niveles de reposo antes de habilitar salidas
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_OUTPUT_PORT0, (uint8_t)(initial_out_mask & 0xFF));
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_OUTPUT_PORT1, (uint8_t)((initial_out_mask >> 8) & 0xFF));

    // 5. Aplicar mascara final de direcciones (1 = entrada, 0 = salida)
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_CONFIG_PORT0, (uint8_t)(dir_input_mask & 0xFF));
    if (err == ESP_OK) err = write_reg_unlocked(i2c_addr, AW9523B_REG_CONFIG_PORT1, (uint8_t)((dir_input_mask >> 8) & 0xFF));

    if (err == ESP_OK) {
        s_devs[slot].present = true;
        s_devs[slot].out_cache = initial_out_mask;
        s_devs[slot].dir_input_mask = dir_input_mask;
    }

    bsp_i2c_unlock();

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "AW9523B 0x%02X inicializado (dir_in=0x%04X, out_init=0x%04X)",
                 i2c_addr, dir_input_mask, initial_out_mask);
    } else {
        ESP_LOGE(TAG, "Fallo configurando AW9523B 0x%02X: %s", i2c_addr, esp_err_to_name(err));
    }
    return err;
}

bool aw9523b_is_present(uint8_t i2c_addr)
{
    if (!addr_valid(i2c_addr)) {
        return false;
    }
    return s_devs[addr_to_slot(i2c_addr)].present;
}

esp_err_t aw9523b_write_pin(uint8_t i2c_addr, uint8_t pin, int level)
{
    if (!addr_valid(i2c_addr) || pin > 15) {
        return ESP_ERR_INVALID_ARG;
    }
    int slot = addr_to_slot(i2c_addr);
    if (!s_devs[slot].present) {
        return ESP_ERR_INVALID_STATE;
    }

    if (bsp_i2c_lock(AW9523B_I2C_TIMEOUT_MS) != ESP_OK) {
        return ESP_ERR_TIMEOUT;
    }

    uint16_t mask = (uint16_t)(1U << pin);
    uint16_t next_out = level ? (s_devs[slot].out_cache | mask)
                              : (s_devs[slot].out_cache & (uint16_t)~mask);
    uint8_t reg = (pin < 8) ? AW9523B_REG_OUTPUT_PORT0 : AW9523B_REG_OUTPUT_PORT1;
    uint8_t byte_val = (pin < 8) ? (uint8_t)(next_out & 0xFF)
                                 : (uint8_t)((next_out >> 8) & 0xFF);

    esp_err_t err = write_reg_unlocked(i2c_addr, reg, byte_val);
    if (err == ESP_OK) {
        s_devs[slot].out_cache = next_out;
    } else {
        ESP_LOGW(TAG, "Error escribiendo AW9523B 0x%02X pin %s: %s",
                 i2c_addr, aw9523b_pin_name(pin), esp_err_to_name(err));
    }

    bsp_i2c_unlock();
    return err;
}

esp_err_t aw9523b_read_ports(uint8_t i2c_addr, uint16_t *out_levels_mask)
{
    if (!addr_valid(i2c_addr) || !out_levels_mask) {
        return ESP_ERR_INVALID_ARG;
    }
    int slot = addr_to_slot(i2c_addr);
    if (!s_devs[slot].present) {
        return ESP_ERR_INVALID_STATE;
    }

    if (bsp_i2c_lock(AW9523B_I2C_TIMEOUT_MS) != ESP_OK) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t p0 = 0;
    uint8_t p1 = 0;
    esp_err_t err = read_reg_unlocked(i2c_addr, AW9523B_REG_INPUT_PORT0, &p0);
    if (err == ESP_OK) {
        err = read_reg_unlocked(i2c_addr, AW9523B_REG_INPUT_PORT1, &p1);
    }

    bsp_i2c_unlock();

    if (err == ESP_OK) {
        *out_levels_mask = ((uint16_t)p1 << 8) | (uint16_t)p0;
    }
    return err;
}

const char *aw9523b_pin_name(uint8_t pin)
{
    static const char *names[16] = {
        "PA0/P0_0", "PA1/P0_1", "PA2/P0_2", "PA3/P0_3",
        "PA4/P0_4", "PA5/P0_5", "PA6/P0_6", "PA7/P0_7",
        "PB0/P1_0", "PB1/P1_1", "PB2/P1_2", "PB3/P1_3",
        "PB4/P1_4", "PB5/P1_5", "PB6/P1_6", "PB7/P1_7",
    };
    return (pin < 16) ? names[pin] : "INVALID";
}
