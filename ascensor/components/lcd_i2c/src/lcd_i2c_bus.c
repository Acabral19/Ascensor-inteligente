#include "lcd_i2c_bus.h"
#include "freertos/FreeRTOS.h"

#define BUS_TIMEOUT_MS 100

esp_err_t lcd_i2c_bus_init(const lcd_i2c_bus_config_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = cfg->sda,
        .scl_io_num = cfg->scl,
        .sda_pullup_en = cfg->pullup,
        .scl_pullup_en = cfg->pullup,
        .master.clk_speed = cfg->freq_hz ? cfg->freq_hz : 100000,
    };

    esp_err_t err = i2c_param_config(cfg->port, &conf);
    if (err != ESP_OK) return err;
    return i2c_driver_install(cfg->port, I2C_MODE_MASTER, 0, 0, 0);
}

esp_err_t lcd_i2c_bus_deinit(i2c_port_t port)
{
    return i2c_driver_delete(port);
}

esp_err_t lcd_i2c_bus_write(i2c_port_t port, uint8_t addr, const uint8_t *data, size_t len)
{
    return i2c_master_write_to_device(port, addr, data, len,
                                      pdMS_TO_TICKS(BUS_TIMEOUT_MS));
}

size_t lcd_i2c_bus_scan(i2c_port_t port, uint8_t *addrs, size_t max_addrs)
{
    size_t found = 0;
    uint8_t dummy = 0;
    for (uint8_t a = 0x08; a < 0x78 && found < max_addrs; a++) {
        if (i2c_master_write_to_device(port, a, &dummy, 1,
                                       pdMS_TO_TICKS(20)) == ESP_OK) {
            addrs[found++] = a;
        }
    }
    return found;
}
