/*
 * ASCENSOR de 3 pisos - ESP32 + ESP-IDF
 *   - Motor paso a paso (libreria "stepper", RMT): STEP = GPIO16, DIR = GPIO17, sin pin EN
 *   - 3 limit switch, uno por piso (piso 1 abajo, piso 3 arriba)
 *   - LCD 16x2 I2C (SDA = GPIO21, SCL = GPIO22)
 *   - 3 botones opcionales para pedir piso (se pueden omitir con MODO_DEMO = 1)
 *
 * Como funciona:
 *   1) CALIBRACION: baja hasta tocar el switch del piso 1 (posicion 0) y sube en
 *      pasitos aprendiendo en que posicion (en pasos) estan los pisos 2 y 3.
 *   2) VIAJE: va rapido casi hasta el piso pedido y se acerca en pasitos hasta que
 *      el limit switch de ese piso se activa. Asi el switch manda sobre el conteo
 *      de pasos y no se acumulan errores.
 *   3) SEGURIDAD: si el switch no aparece (cable roto, switch trabado, perdida de
 *      pasos) el motor se detiene y la LCD muestra el error.
 */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lcd_i2c.h"
#include "lcd_i2c_bus.h"
#include "stepper.h"

/* ============================ CONFIGURACION ============================ */
#define PIN_STEP        GPIO_NUM_16
#define PIN_DIR         GPIO_NUM_17
#define DIR_INVERT      false       /* true si al pedir "subir" el motor baja */

static const gpio_num_t PIN_SW[3]  = { GPIO_NUM_25, GPIO_NUM_26, GPIO_NUM_27 };  /* piso 1,2,3 */
static const gpio_num_t PIN_BTN[3] = { GPIO_NUM_32, GPIO_NUM_33, GPIO_NUM_23 };  /* botones piso 1,2,3 */
#define SW_ACTIVO       0           /* nivel cuando el switch esta presionado (a GND, con pull-up interno) */

#define I2C_PORT        I2C_NUM_0
#define PIN_SDA         GPIO_NUM_21
#define PIN_SCL         GPIO_NUM_22
#define LCD_ADDR        0x27
#define LCD_COLS        16
#define LCD_ROWS        2

#define MODO_DEMO       1           /* 1 = sube y baja solo (no necesita botones); 0 = solo con botones */
#define DEMO_ESPERA_MS  3000        /* pausa en cada piso en modo demo */

/* Perfiles de velocidad (pasos/s, pasos/s^2) */
#define VIAJE_START     50
#define VIAJE_MAX       200
#define VIAJE_ACCEL     300
#define LENTO_START     50
#define LENTO_MAX       100
#define LENTO_ACCEL     200

#define CHUNK           10          /* pasos por pasito al buscar un switch */
#define MARGEN          100         /* el viaje rapido termina MARGEN pasos antes del piso (debe ser > ancho del switch) */
#define SOBREPASO_MAX   150         /* si se pasa tanto del piso sin tocar el switch -> error */
#ifndef RECORRIDO_MAX
#define RECORRIDO_MAX   3150        /* AJUSTA: recorrido real piso1->piso3 en pasos + ~5%. Limite de seguridad al calibrar */
#endif

/* ================================ ESTADO ================================ */
static const char *TAG = "ascensor";

static stepper_handle_t motor;
static lcd_i2c_t lcd;

static int32_t floor_pos[3];        /* posicion (en pasos) de cada piso */
static int cur_floor = -1;          /* 0..2 */
static int pending = -1;            /* piso pedido mientras se mueve */
static bool btn_prev[3];

/* ================================ LCD =================================== */
static char shown[LCD_ROWS][LCD_COLS + 1];

static void lcd_linea(int row, const char *txt)
{
    char buf[LCD_COLS + 1];
    snprintf(buf, sizeof buf, "%-*.*s", LCD_COLS, LCD_COLS, txt);
    if (strcmp(buf, shown[row]) != 0) {            /* solo reescribe si cambio */
        lcd_i2c_print_at(&lcd, 0, (uint8_t)row, buf);
        strcpy(shown[row], buf);
    }
}

static void lcd_mostrar(const char *l0, const char *l1)
{
    lcd_linea(0, l0);
    lcd_linea(1, l1);
}

/* ============================== ENTRADAS ================================ */
static bool sw_raw(int i) { return gpio_get_level(PIN_SW[i]) == SW_ACTIVO; }

/* Antirrebote: 3 lecturas seguidas iguales */
static bool sw_activo(int i)
{
    for (int n = 0; n < 3; n++) {
        if (!sw_raw(i)) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

/* Detecta el flanco de pulsacion de los botones; guarda el ultimo pedido */
static void leer_botones(void)
{
    for (int i = 0; i < 3; i++) {
        bool p = gpio_get_level(PIN_BTN[i]) == 0;
        if (p && !btn_prev[i]) {
            pending = i;
            ESP_LOGI(TAG, "Boton piso %d", i + 1);
        }
        btn_prev[i] = p;
    }
}

/* ============================== MOVIMIENTO ============================== */
static void perfil(float start, float max, float accel)
{
    ESP_ERROR_CHECK(stepper_set_profile(motor, start, max, accel));   /* solo con el motor parado */
}

/* Espera a que termine lo encolado, atendiendo botones mientras tanto */
static void esperar_motor(void)
{
    while (stepper_is_moving(motor)) {
        leer_botones();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void falla(const char *linea0, const char *linea1)
{
    ESP_LOGE(TAG, "FALLA: %s %s", linea0, linea1);
    lcd_mostrar(linea0, linea1);
    while (1) {                                    /* motor quieto; reinicia el ESP32 para reintentar */
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* Avanza de a CHUNK pasos hasta que el switch 'sw' se activa. dir = +1 sube, -1 baja.
 * Se rinde (false) si recorre RECORRIDO_MAX pasos, o si toca el switch 'guardia'
 * (el de un piso mas arriba: significa que se paso del switch buscado). */
static bool buscar_switch(int sw, int dir, int guardia)
{
    int32_t hechos = 0;
    while (!sw_activo(sw)) {
        bool sin_recorrido = (dir > 0) ? (stepper_get_position(motor) >= RECORRIDO_MAX)  /* subiendo: posicion absoluta */
                                       : (hechos >= RECORRIDO_MAX);                       /* bajando: aun no hay origen */
        if (sin_recorrido || (guardia >= 0 && sw_activo(guardia))) {
            return false;
        }
        stepper_move(motor, dir * CHUNK);
        esperar_motor();
        hechos += CHUNK;
    }
    return true;
}

static void calibrar(void)
{
    char t[32];

    perfil(LENTO_START, LENTO_MAX, LENTO_ACCEL);

    lcd_mostrar("Calibrando...", "Buscando piso 1");
    if (!buscar_switch(0, -1, -1)) {
        falla("ERROR calibrando", "Sin switch P1");
    }
    ESP_ERROR_CHECK(stepper_set_position(motor, 0));
    floor_pos[0] = 0;
    ESP_LOGI(TAG, "Piso 1 en 0");

    for (int f = 1; f < 3; f++) {
        snprintf(t, sizeof t, "Buscando piso %d", f + 1);
        lcd_mostrar("Calibrando...", t);
        if (!buscar_switch(f, +1, f < 2 ? 2 : -1)) {
            snprintf(t, sizeof t, "Sin switch P%d", f + 1);
            falla("ERROR calibrando", t);
        }
        floor_pos[f] = stepper_get_position(motor);
        ESP_LOGI(TAG, "Piso %d en %" PRId32, f + 1, floor_pos[f]);
    }
    cur_floor = 2;
}

static void ir_a_piso(int dest)
{
    char l0[32], l1[32];
    int32_t tp = floor_pos[dest];
    int32_t pos = stepper_get_position(motor);
    int dir = (tp > pos) ? +1 : -1;

    snprintf(l0, sizeof l0, "Piso %d -> %d", cur_floor + 1, dest + 1);
    lcd_mostrar(l0, dir > 0 ? "Subiendo..." : "Bajando...");
    ESP_LOGI(TAG, "Piso %d -> %d (%s)", cur_floor + 1, dest + 1, dir > 0 ? "sube" : "baja");
    pending = -1;

    /* 1) tramo rapido hasta MARGEN pasos antes del piso */
    int32_t fin_rapido = tp - dir * MARGEN;
    if ((fin_rapido - pos) * dir > 0) {
        perfil(VIAJE_START, VIAJE_MAX, VIAJE_ACCEL);
        stepper_move_to(motor, fin_rapido);
        esperar_motor();
    }

    /* 2) acercamiento lento hasta que el switch del piso destino se active */
    perfil(LENTO_START, LENTO_MAX, LENTO_ACCEL);
    while (!sw_activo(dest)) {
        int32_t pasado = (stepper_get_position(motor) - tp) * dir;
        if (pasado > SOBREPASO_MAX) {
            snprintf(l1, sizeof l1, "No llego a P%d", dest + 1);
            falla("ERROR ascensor", l1);
        }
        stepper_move(motor, dir * CHUNK);
        esperar_motor();
    }

    cur_floor = dest;
    floor_pos[dest] = stepper_get_position(motor);  /* re-sincroniza con el switch real */
    snprintf(l0, sizeof l0, "Llegaste: Piso %d", dest + 1);
    lcd_mostrar(l0, "");
    ESP_LOGI(TAG, "En piso %d (pos=%" PRId32 ")", dest + 1, floor_pos[dest]);
    vTaskDelay(pdMS_TO_TICKS(1000));
}

static void mostrar_reposo(void)
{
    char l0[32];
    snprintf(l0, sizeof l0, "Piso actual: %d", cur_floor + 1);
    lcd_mostrar(l0, MODO_DEMO ? "Modo demo" : "Pulsa 1, 2 o 3");
}

/* ================================== MAIN ================================ */
void app_main(void)
{
    /* Switches y botones: entradas con pull-up interno */
    uint64_t mask = 0;
    for (int i = 0; i < 3; i++) {
        mask |= 1ULL << PIN_SW[i];
        mask |= 1ULL << PIN_BTN[i];
    }
    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    /* LCD */
    lcd_i2c_bus_config_t bus = { .port = I2C_PORT, .sda = PIN_SDA, .scl = PIN_SCL,
                                 .freq_hz = 100000, .pullup = true };
    ESP_ERROR_CHECK(lcd_i2c_bus_init(&bus));
    lcd_i2c_config_t lcfg = { .port = I2C_PORT, .addr = LCD_ADDR, .cols = LCD_COLS, .rows = LCD_ROWS };
    ESP_ERROR_CHECK(lcd_i2c_init(&lcd, &lcfg));
    lcd_i2c_clear(&lcd);
    lcd_mostrar("ASCENSOR", "Iniciando...");
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* Motor */
    stepper_config_t cfg = STEPPER_CONFIG_DEFAULT(PIN_STEP, PIN_DIR, GPIO_NUM_NC);
    cfg.start_speed = VIAJE_START;
    cfg.max_speed   = VIAJE_MAX;
    cfg.accel       = VIAJE_ACCEL;
    cfg.dir_invert  = DIR_INVERT;
    ESP_ERROR_CHECK(stepper_new(&cfg, &motor));

    calibrar();
    mostrar_reposo();

    int ciclo_dir = -1;                 /* modo demo: ping-pong 3 -> 2 -> 1 -> 2 -> 3 ... */
    uint32_t ocioso_ms = 0;
    while (1) {
        leer_botones();

        int dest = -1;
        if (pending >= 0 && pending != cur_floor) {
            dest = pending;
        } else if (MODO_DEMO && ocioso_ms >= DEMO_ESPERA_MS) {
            if (cur_floor + ciclo_dir < 0 || cur_floor + ciclo_dir > 2) {
                ciclo_dir = -ciclo_dir;
            }
            dest = cur_floor + ciclo_dir;
        }
        pending = -1;

        if (dest >= 0) {
            ir_a_piso(dest);
            mostrar_reposo();
            ocioso_ms = 0;
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
            ocioso_ms += 20;
        }
    }
}
