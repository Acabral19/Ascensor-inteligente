/**
 * Driver HD44780 en modo 4 bits sobre expansor PCF8574 (backpack I2C comun).
 *
 * Mapeo de pines del PCF8574 (el mas comun):
 *   P0=RS  P1=RW  P2=EN  P3=Backlight  P4..P7=D4..D7
 *
 * Direcciones tipicas: 0x27 (PCF8574) o 0x3F (PCF8574A).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_port_t port;
    uint8_t    addr;
    uint8_t    cols;
    uint8_t    rows;
} lcd_i2c_config_t;

typedef struct {
    i2c_port_t port;
    uint8_t    addr;
    uint8_t    cols;
    uint8_t    rows;
    uint8_t    backlight;     /* bit de backlight ya posicionado (0x08 o 0x00) */
    uint8_t    display_ctrl;  /* estado display/cursor/blink */
    uint8_t    entry_mode;
    uint8_t    col;           /* posicion actual (para '\n' y wrap) */
    uint8_t    row;
} lcd_i2c_t;

/* Ciclo de vida */
esp_err_t lcd_i2c_init(lcd_i2c_t *lcd, const lcd_i2c_config_t *cfg);
esp_err_t lcd_i2c_deinit(lcd_i2c_t *lcd);   /* apaga display y backlight */

/* Control basico */
esp_err_t lcd_i2c_clear(lcd_i2c_t *lcd);
esp_err_t lcd_i2c_home(lcd_i2c_t *lcd);
esp_err_t lcd_i2c_set_cursor(lcd_i2c_t *lcd, uint8_t col, uint8_t row);

/* Opciones de display */
esp_err_t lcd_i2c_display(lcd_i2c_t *lcd, bool on);
esp_err_t lcd_i2c_cursor(lcd_i2c_t *lcd, bool on);
esp_err_t lcd_i2c_blink(lcd_i2c_t *lcd, bool on);
esp_err_t lcd_i2c_backlight(lcd_i2c_t *lcd, bool on);
esp_err_t lcd_i2c_scroll_left(lcd_i2c_t *lcd);
esp_err_t lcd_i2c_scroll_right(lcd_i2c_t *lcd);
esp_err_t lcd_i2c_autoscroll(lcd_i2c_t *lcd, bool on);

/* Escritura */
esp_err_t lcd_i2c_write_char(lcd_i2c_t *lcd, char c);
esp_err_t lcd_i2c_print(lcd_i2c_t *lcd, const char *str);   /* soporta '\n' y '\r' */
esp_err_t lcd_i2c_printf(lcd_i2c_t *lcd, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
esp_err_t lcd_i2c_print_at(lcd_i2c_t *lcd, uint8_t col, uint8_t row, const char *str);
esp_err_t lcd_i2c_printf_at(lcd_i2c_t *lcd, uint8_t col, uint8_t row, const char *fmt, ...) __attribute__((format(printf, 4, 5)));

/* Caracteres personalizados: location 0..7, bitmap de 8 filas (5 bits utiles) */
esp_err_t lcd_i2c_create_char(lcd_i2c_t *lcd, uint8_t location, const uint8_t bitmap[8]);

/* Bajo nivel */
esp_err_t lcd_i2c_command(lcd_i2c_t *lcd, uint8_t cmd);

#ifdef __cplusplus
}
#endif
