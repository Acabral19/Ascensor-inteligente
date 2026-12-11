#include "lcd_i2c.h"
#include "lcd_i2c_bus.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"

/* Bits del PCF8574 */
#define PIN_RS 0x01
#define PIN_RW 0x02
#define PIN_EN 0x04
#define PIN_BL 0x08

/* Comandos HD44780 */
#define CMD_CLEAR          0x01
#define CMD_HOME           0x02
#define CMD_ENTRY_MODE     0x04
#define CMD_DISPLAY_CTRL   0x08
#define CMD_SHIFT          0x10
#define CMD_FUNCTION_SET   0x20
#define CMD_SET_CGRAM      0x40
#define CMD_SET_DDRAM      0x80

/* Flags */
#define ENTRY_LEFT         0x02
#define ENTRY_SHIFT        0x01
#define DISP_ON            0x04
#define CURSOR_ON          0x02
#define BLINK_ON           0x01
#define SHIFT_DISPLAY      0x08
#define SHIFT_RIGHT        0x04
#define FUNC_4BIT_2LINE    0x08   /* 4 bits, 2 lineas (tambien para 4 filas), 5x8 */

#define LCD_CHECK(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

static void delay_us(uint32_t us)
{
    /* vTaskDelay tiene resolucion de 1 tick (10 ms con 100 Hz) y puede esperar MENOS de lo pedido,
     * asi que para esperas cortas (< 10 ms) se usa espera activa. */
    if (us >= 10000) {
        vTaskDelay(pdMS_TO_TICKS(us / 1000) + 1);
    } else {
        esp_rom_delay_us(us);
    }
}

/* Envia un solo nibble (solo para la secuencia de init) */
static esp_err_t write_nibble(lcd_i2c_t *lcd, uint8_t nibble)
{
    uint8_t d = (nibble & 0xF0) | lcd->backlight;
    uint8_t buf[2] = { (uint8_t)(d | PIN_EN), d };
    return lcd_i2c_bus_write(lcd->port, lcd->addr, buf, 2);
}

/* Envia un byte completo (2 nibbles) en UNA sola transaccion I2C */
static esp_err_t write_byte(lcd_i2c_t *lcd, uint8_t value, uint8_t rs)
{
    uint8_t hi = (value & 0xF0)        | rs | lcd->backlight;
    uint8_t lo = ((value << 4) & 0xF0) | rs | lcd->backlight;
    uint8_t buf[4] = { (uint8_t)(hi | PIN_EN), hi, (uint8_t)(lo | PIN_EN), lo };
    esp_err_t err = lcd_i2c_bus_write(lcd->port, lcd->addr, buf, 4);
    delay_us(50);
    return err;
}

esp_err_t lcd_i2c_command(lcd_i2c_t *lcd, uint8_t cmd)
{
    esp_err_t err = write_byte(lcd, cmd, 0);
    if (cmd == CMD_CLEAR || cmd == CMD_HOME) delay_us(2000);
    return err;
}

esp_err_t lcd_i2c_init(lcd_i2c_t *lcd, const lcd_i2c_config_t *cfg)
{
    if (!lcd || !cfg || cfg->cols == 0 || cfg->rows == 0 || cfg->rows > 4)
        return ESP_ERR_INVALID_ARG;

    memset(lcd, 0, sizeof(*lcd));
    lcd->port = cfg->port;
    lcd->addr = cfg->addr;
    lcd->cols = cfg->cols;
    lcd->rows = cfg->rows;
    lcd->backlight = PIN_BL;
    lcd->display_ctrl = DISP_ON;
    lcd->entry_mode = ENTRY_LEFT;

    /* Secuencia de reset del datasheet (forzar modo 4 bits) */
    delay_us(50000);
    LCD_CHECK(write_nibble(lcd, 0x30)); delay_us(4500);
    LCD_CHECK(write_nibble(lcd, 0x30)); delay_us(4500);
    LCD_CHECK(write_nibble(lcd, 0x30)); delay_us(150);
    LCD_CHECK(write_nibble(lcd, 0x20)); delay_us(150);

    LCD_CHECK(lcd_i2c_command(lcd, CMD_FUNCTION_SET | FUNC_4BIT_2LINE));
    LCD_CHECK(lcd_i2c_command(lcd, CMD_DISPLAY_CTRL | lcd->display_ctrl));
    LCD_CHECK(lcd_i2c_clear(lcd));
    LCD_CHECK(lcd_i2c_command(lcd, CMD_ENTRY_MODE | lcd->entry_mode));
    return ESP_OK;
}

esp_err_t lcd_i2c_deinit(lcd_i2c_t *lcd)
{
    if (!lcd) return ESP_ERR_INVALID_ARG;
    lcd->display_ctrl = 0;
    LCD_CHECK(lcd_i2c_command(lcd, CMD_DISPLAY_CTRL));
    return lcd_i2c_backlight(lcd, false);
}

esp_err_t lcd_i2c_clear(lcd_i2c_t *lcd)
{
    lcd->col = lcd->row = 0;
    return lcd_i2c_command(lcd, CMD_CLEAR);
}

esp_err_t lcd_i2c_home(lcd_i2c_t *lcd)
{
    lcd->col = lcd->row = 0;
    return lcd_i2c_command(lcd, CMD_HOME);
}

esp_err_t lcd_i2c_set_cursor(lcd_i2c_t *lcd, uint8_t col, uint8_t row)
{
    if (row >= lcd->rows) row = lcd->rows - 1;
    if (col >= lcd->cols) col = lcd->cols - 1;
    const uint8_t offsets[4] = { 0x00, 0x40,
                                 (uint8_t)(0x00 + lcd->cols),
                                 (uint8_t)(0x40 + lcd->cols) };
    lcd->col = col;
    lcd->row = row;
    return lcd_i2c_command(lcd, CMD_SET_DDRAM | (offsets[row] + col));
}

static esp_err_t update_display_ctrl(lcd_i2c_t *lcd, uint8_t flag, bool on)
{
    if (on) lcd->display_ctrl |= flag; else lcd->display_ctrl &= ~flag;
    return lcd_i2c_command(lcd, CMD_DISPLAY_CTRL | lcd->display_ctrl);
}

esp_err_t lcd_i2c_display(lcd_i2c_t *lcd, bool on) { return update_display_ctrl(lcd, DISP_ON, on); }
esp_err_t lcd_i2c_cursor(lcd_i2c_t *lcd, bool on)  { return update_display_ctrl(lcd, CURSOR_ON, on); }
esp_err_t lcd_i2c_blink(lcd_i2c_t *lcd, bool on)   { return update_display_ctrl(lcd, BLINK_ON, on); }

esp_err_t lcd_i2c_backlight(lcd_i2c_t *lcd, bool on)
{
    lcd->backlight = on ? PIN_BL : 0;
    uint8_t b = lcd->backlight;
    return lcd_i2c_bus_write(lcd->port, lcd->addr, &b, 1);
}

esp_err_t lcd_i2c_scroll_left(lcd_i2c_t *lcd)
{
    return lcd_i2c_command(lcd, CMD_SHIFT | SHIFT_DISPLAY);
}

esp_err_t lcd_i2c_scroll_right(lcd_i2c_t *lcd)
{
    return lcd_i2c_command(lcd, CMD_SHIFT | SHIFT_DISPLAY | SHIFT_RIGHT);
}

esp_err_t lcd_i2c_autoscroll(lcd_i2c_t *lcd, bool on)
{
    if (on) lcd->entry_mode |= ENTRY_SHIFT; else lcd->entry_mode &= ~ENTRY_SHIFT;
    return lcd_i2c_command(lcd, CMD_ENTRY_MODE | lcd->entry_mode);
}

esp_err_t lcd_i2c_write_char(lcd_i2c_t *lcd, char c)
{
    if (c == '\n') {
        return lcd_i2c_set_cursor(lcd, 0, (lcd->row + 1) % lcd->rows);
    }
    if (c == '\r') {
        return lcd_i2c_set_cursor(lcd, 0, lcd->row);
    }
    if (lcd->col >= lcd->cols) {            /* wrap automatico a la siguiente fila */
        LCD_CHECK(lcd_i2c_set_cursor(lcd, 0, (lcd->row + 1) % lcd->rows));
    }
    LCD_CHECK(write_byte(lcd, (uint8_t)c, PIN_RS));
    lcd->col++;
    return ESP_OK;
}

esp_err_t lcd_i2c_print(lcd_i2c_t *lcd, const char *str)
{
    if (!lcd || !str) return ESP_ERR_INVALID_ARG;
    while (*str) LCD_CHECK(lcd_i2c_write_char(lcd, *str++));
    return ESP_OK;
}

static esp_err_t vprint(lcd_i2c_t *lcd, const char *fmt, va_list ap)
{
    char buf[81];                            /* cubre hasta una pantalla 4x20 */
    vsnprintf(buf, sizeof(buf), fmt, ap);
    return lcd_i2c_print(lcd, buf);
}

esp_err_t lcd_i2c_printf(lcd_i2c_t *lcd, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    esp_err_t err = vprint(lcd, fmt, ap);
    va_end(ap);
    return err;
}

esp_err_t lcd_i2c_print_at(lcd_i2c_t *lcd, uint8_t col, uint8_t row, const char *str)
{
    LCD_CHECK(lcd_i2c_set_cursor(lcd, col, row));
    return lcd_i2c_print(lcd, str);
}

esp_err_t lcd_i2c_printf_at(lcd_i2c_t *lcd, uint8_t col, uint8_t row, const char *fmt, ...)
{
    LCD_CHECK(lcd_i2c_set_cursor(lcd, col, row));
    va_list ap;
    va_start(ap, fmt);
    esp_err_t err = vprint(lcd, fmt, ap);
    va_end(ap);
    return err;
}

esp_err_t lcd_i2c_create_char(lcd_i2c_t *lcd, uint8_t location, const uint8_t bitmap[8])
{
    location &= 0x07;
    LCD_CHECK(lcd_i2c_command(lcd, CMD_SET_CGRAM | (location << 3)));
    for (int i = 0; i < 8; i++) LCD_CHECK(write_byte(lcd, bitmap[i], PIN_RS));
    return lcd_i2c_set_cursor(lcd, lcd->col, lcd->row);   /* vuelve a DDRAM */
}
