/**
 * Capa de bus I2C (port layer).
 * Es la unica parte que toca el driver I2C de ESP-IDF: si cambias al
 * driver nuevo (i2c_master.h) o a otra plataforma, solo editas lcd_i2c_bus.c
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "hal/gpio_types.h"   /* gpio_num_t (driver/gpio.h ya no es accesible desde "driver" en IDF 6.x) */
#include "driver/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_port_t port;
    gpio_num_t sda;
    gpio_num_t scl;
    uint32_t   freq_hz;   /* 100000 recomendado para los PCF8574 */
    bool       pullup;    /* true = pull-ups internos (mejor usar externos de 4.7k) */
} lcd_i2c_bus_config_t;

esp_err_t lcd_i2c_bus_init(const lcd_i2c_bus_config_t *cfg);
esp_err_t lcd_i2c_bus_deinit(i2c_port_t port);
esp_err_t lcd_i2c_bus_write(i2c_port_t port, uint8_t addr, const uint8_t *data, size_t len);

/** Escanea el bus y llena addrs[] con las direcciones que responden. Devuelve cuantas. */
size_t lcd_i2c_bus_scan(i2c_port_t port, uint8_t *addrs, size_t max_addrs);

#ifdef __cplusplus
}
#endif
