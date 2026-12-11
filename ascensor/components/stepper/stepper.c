#include "stepper.h"

#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "stepper";

#define RMT_RES_HZ        1000000   /* 1 tick = 1 µs */
#define RMT_MAX_DURATION  32767     /* duration0/duration1 son de 15 bits */
#define CRUISE_CHUNK      256       /* pasos por bloque en crucero */

struct stepper {
    stepper_config_t cfg;

    rmt_channel_handle_t chan;
    rmt_encoder_handle_t enc;

    rmt_symbol_word_t *accel_tbl;   /* un símbolo (= un paso) por entrada */
    rmt_symbol_word_t *decel_tbl;   /* la misma tabla, invertida */
    rmt_symbol_word_t *cruise_buf;  /* CRUISE_CHUNK pasos a max_speed */
    uint32_t ramp_len;

    QueueHandle_t queue;            /* comandos: pasos con signo */
    SemaphoreHandle_t lock;         /* protege planned + encolado */
    SemaphoreHandle_t done;         /* la tarea avisa al terminar (stepper_del) */
    TaskHandle_t task;

    _Atomic int32_t position;       /* posición real (la escribe la tarea, la leen todos) */
    _Atomic int32_t planned;        /* posición objetivo (suma de lo encolado) */
    _Atomic bool quit;
};

/* ------------------------------ Utilidades ------------------------------ */

static void set_enable(stepper_handle_t h, bool on)
{
    if (h->cfg.en_pin == GPIO_NUM_NC) {
        return;
    }
    int active = h->cfg.en_active_low ? 0 : 1;
    gpio_set_level(h->cfg.en_pin, on ? active : !active);
}

/* Un paso = un símbolo RMT: pulso alto + pausa baja = periodo 1/velocidad */
static rmt_symbol_word_t make_symbol(float speed, uint32_t pulse_us)
{
    uint32_t period_us = (uint32_t)(1e6f / speed);
    rmt_symbol_word_t s = {
        .level0 = 1,
        .duration0 = pulse_us,
        .level1 = 0,
        .duration1 = period_us - pulse_us,
    };
    return s;
}

static esp_err_t check_profile(const stepper_config_t *c)
{
    ESP_RETURN_ON_FALSE(c->start_speed > 0 && c->max_speed >= c->start_speed && c->accel > 0,
                        ESP_ERR_INVALID_ARG, TAG,
                        "se requiere 0 < start_speed <= max_speed y accel > 0");

    uint32_t pulse = c->pulse_high_us;
    uint32_t period_max = (uint32_t)(1e6f / c->max_speed);
    uint32_t period_start = (uint32_t)(1e6f / c->start_speed);

    ESP_RETURN_ON_FALSE(period_max > pulse, ESP_ERR_INVALID_ARG, TAG,
                        "max_speed demasiado alta para pulse_high_us=%lu", (unsigned long)pulse);
    ESP_RETURN_ON_FALSE(period_start - pulse <= RMT_MAX_DURATION, ESP_ERR_INVALID_ARG, TAG,
                        "start_speed demasiado baja (minimo ~31 pasos/s)");
    return ESP_OK;
}

/* Construye las tablas de rampa. Si falla, deja las anteriores intactas. */
static esp_err_t build_tables(stepper_handle_t h, const stepper_config_t *c)
{
    uint32_t len = (uint32_t)((c->max_speed * c->max_speed - c->start_speed * c->start_speed) /
                              (2.0f * c->accel)) + 1;
    size_t bytes = len * sizeof(rmt_symbol_word_t);
    uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;  /* RAM interna: la lee la ISR de RMT */

    rmt_symbol_word_t *acc = heap_caps_malloc(bytes, caps);
    rmt_symbol_word_t *dec = heap_caps_malloc(bytes, caps);
    rmt_symbol_word_t *cru = heap_caps_malloc(CRUISE_CHUNK * sizeof(rmt_symbol_word_t), caps);
    if (!acc || !dec || !cru) {
        free(acc);
        free(dec);
        free(cru);
        return ESP_ERR_NO_MEM;
    }

    /* v(i) = sqrt(v0^2 + 2*a*i), limitada a max_speed */
    for (uint32_t i = 0; i < len; i++) {
        float v = sqrtf(c->start_speed * c->start_speed + 2.0f * c->accel * (float)i);
        if (v > c->max_speed) {
            v = c->max_speed;
        }
        acc[i] = make_symbol(v, c->pulse_high_us);
        dec[len - 1 - i] = acc[i];
    }
    for (uint32_t i = 0; i < CRUISE_CHUNK; i++) {
        cru[i] = make_symbol(c->max_speed, c->pulse_high_us);
    }

    free(h->accel_tbl);
    free(h->decel_tbl);
    free(h->cruise_buf);
    h->accel_tbl = acc;
    h->decel_tbl = dec;
    h->cruise_buf = cru;
    h->ramp_len = len;
    return ESP_OK;
}

static void send(stepper_handle_t h, const rmt_symbol_word_t *syms, uint32_t count)
{
    if (count == 0) {
        return;
    }
    rmt_transmit_config_t tx = { .loop_count = 0 };
    /* Solo bloquea si la cola de transacciones RMT está llena (dentro de la tarea del motor) */
    ESP_ERROR_CHECK(rmt_transmit(h->chan, h->enc, syms, count * sizeof(rmt_symbol_word_t), &tx));
}

/* ------------------------------ Tarea del motor ------------------------------ */

static void run_move(stepper_handle_t h, int32_t steps)
{
    set_enable(h, true);
    gpio_set_level(h->cfg.dir_pin, (steps > 0) ^ h->cfg.dir_invert);
    esp_rom_delay_us(1000);                    /* el driver despierta y DIR se estabiliza */

    uint32_t n = (uint32_t)abs(steps);
    uint32_t k = n / 2;                        /* pasos de rampa */
    if (k > h->ramp_len) {
        k = h->ramp_len;                       /* trapezoidal: rampa completa */
    }
    uint32_t cruise = n - 2 * k;

    if (n == 1) {
        send(h, h->accel_tbl, 1);              /* un solo paso a velocidad de arranque */
    } else {
        send(h, h->accel_tbl, k);              /* aceleración */

        if (k < h->ramp_len) {
            /* Perfil triangular (movimiento corto): el posible paso impar
             * se da a la velocidad pico alcanzada, sin saltos de velocidad. */
            send(h, &h->accel_tbl[k - 1], cruise);
        } else {
            while (cruise > 0) {               /* crucero en bloques */
                uint32_t c = cruise > CRUISE_CHUNK ? CRUISE_CHUNK : cruise;
                send(h, h->cruise_buf, c);
                cruise -= c;
            }
        }

        send(h, &h->decel_tbl[h->ramp_len - k], k);  /* desaceleración */
    }

    ESP_ERROR_CHECK(rmt_tx_wait_all_done(h->chan, -1));
    h->position += steps;

    if (h->cfg.auto_disable && uxQueueMessagesWaiting(h->queue) == 0) {
        set_enable(h, false);                  /* motor libre al quedar inactivo */
    }
}

static void motor_task(void *arg)
{
    stepper_handle_t h = arg;
    int32_t steps;

    while (1) {
        xQueueReceive(h->queue, &steps, portMAX_DELAY);
        if (h->quit) {
            break;
        }
        if (steps != 0) {
            run_move(h, steps);
        }
    }

    xSemaphoreGive(h->done);
    vTaskDelete(NULL);
}

static void destroy(stepper_handle_t h)
{
    if (h->chan) {
        rmt_disable(h->chan);                  /* si no estaba habilitado, el error se ignora */
        rmt_del_channel(h->chan);
    }
    if (h->enc) {
        rmt_del_encoder(h->enc);
    }
    free(h->accel_tbl);
    free(h->decel_tbl);
    free(h->cruise_buf);
    if (h->queue) {
        vQueueDelete(h->queue);
    }
    if (h->lock) {
        vSemaphoreDelete(h->lock);
    }
    if (h->done) {
        vSemaphoreDelete(h->done);
    }
    free(h);
}

/* El mutex debe estar tomado. */
static esp_err_t enqueue_locked(stepper_handle_t h, int32_t steps)
{
    h->planned += steps;                       /* antes de encolar, para que is_moving() nunca mienta */
    if (xQueueSend(h->queue, &steps, 0) != pdTRUE) {
        h->planned -= steps;
        return ESP_ERR_NO_MEM;                 /* cola llena */
    }
    return ESP_OK;
}

/* ------------------------------ API pública ------------------------------ */

esp_err_t stepper_new(const stepper_config_t *config, stepper_handle_t *out_handle)
{
    esp_err_t ret = ESP_OK;
    stepper_handle_t h = NULL;

    ESP_RETURN_ON_FALSE(config && out_handle, ESP_ERR_INVALID_ARG, TAG, "argumento nulo");
    ESP_RETURN_ON_FALSE(GPIO_IS_VALID_OUTPUT_GPIO(config->step_pin) &&
                        GPIO_IS_VALID_OUTPUT_GPIO(config->dir_pin),
                        ESP_ERR_INVALID_ARG, TAG, "pin STEP/DIR invalido");
    ESP_RETURN_ON_FALSE(config->en_pin == GPIO_NUM_NC || GPIO_IS_VALID_OUTPUT_GPIO(config->en_pin),
                        ESP_ERR_INVALID_ARG, TAG, "pin EN invalido");

    stepper_config_t cfg = *config;
    if (cfg.pulse_high_us == 0) {
        cfg.pulse_high_us = 5;
    }
    if (cfg.queue_len == 0) {
        cfg.queue_len = 8;
    }
    if (cfg.task_priority == 0) {
        cfg.task_priority = 10;
    }
    if (cfg.task_stack == 0) {
        cfg.task_stack = 4096;
    }
    ESP_RETURN_ON_ERROR(check_profile(&cfg), TAG, "perfil de velocidad invalido");

    h = calloc(1, sizeof(*h));
    ESP_RETURN_ON_FALSE(h, ESP_ERR_NO_MEM, TAG, "sin memoria");
    h->cfg = cfg;

    /* Pines DIR y EN (STEP lo maneja RMT) */
    uint64_t mask = 1ULL << cfg.dir_pin;
    if (cfg.en_pin != GPIO_NUM_NC) {
        mask |= 1ULL << cfg.en_pin;
    }
    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_GOTO_ON_ERROR(gpio_config(&io), err, TAG, "gpio_config fallo");
    set_enable(h, false);
    gpio_set_level(cfg.dir_pin, 0);

    ESP_GOTO_ON_ERROR(build_tables(h, &cfg), err, TAG, "sin memoria para las tablas de rampa");

    /* Canal RMT en el pin STEP */
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = cfg.step_pin,
        .mem_block_symbols = 64,
        .resolution_hz = RMT_RES_HZ,
        .trans_queue_depth = 4,
    };
    ESP_GOTO_ON_ERROR(rmt_new_tx_channel(&tx_cfg, &h->chan), err, TAG, "no hay canal RMT libre");

    rmt_copy_encoder_config_t enc_cfg = {};
    ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&enc_cfg, &h->enc), err, TAG, "no se pudo crear el encoder");
    ESP_GOTO_ON_ERROR(rmt_enable(h->chan), err, TAG, "rmt_enable fallo");

    /* Cola, sincronización y tarea */
    h->queue = xQueueCreate(cfg.queue_len, sizeof(int32_t));
    h->lock = xSemaphoreCreateMutex();
    h->done = xSemaphoreCreateBinary();
    ESP_GOTO_ON_FALSE(h->queue && h->lock && h->done, ESP_ERR_NO_MEM, err, TAG, "sin memoria");
    ESP_GOTO_ON_FALSE(xTaskCreate(motor_task, "stepper", cfg.task_stack, h,
                                  cfg.task_priority, &h->task) == pdPASS,
                      ESP_ERR_NO_MEM, err, TAG, "no se pudo crear la tarea");

    *out_handle = h;
    ESP_LOGI(TAG, "STEP=%d DIR=%d: rampa de %lu pasos, crucero %.0f pasos/s",
             (int)cfg.step_pin, (int)cfg.dir_pin, (unsigned long)h->ramp_len, cfg.max_speed);
    return ESP_OK;

err:
    destroy(h);
    return ret;
}

esp_err_t stepper_del(stepper_handle_t h)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle nulo");

    int32_t wake = 0;
    h->quit = true;
    xQueueSend(h->queue, &wake, portMAX_DELAY);   /* despierta la tarea */
    xSemaphoreTake(h->done, portMAX_DELAY);       /* espera a que termine el movimiento en curso */

    set_enable(h, false);
    destroy(h);
    return ESP_OK;
}

esp_err_t stepper_move(stepper_handle_t h, int32_t steps)
{
    ESP_RETURN_ON_FALSE(h && steps != INT32_MIN, ESP_ERR_INVALID_ARG, TAG, "argumento invalido");
    if (steps == 0) {
        return ESP_OK;
    }
    xSemaphoreTake(h->lock, portMAX_DELAY);
    esp_err_t ret = enqueue_locked(h, steps);
    xSemaphoreGive(h->lock);
    return ret;
}

esp_err_t stepper_move_to(stepper_handle_t h, int32_t target)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    esp_err_t ret = ESP_OK;
    xSemaphoreTake(h->lock, portMAX_DELAY);
    int64_t delta = (int64_t)target - (int64_t)h->planned;
    if (delta > INT32_MAX || delta <= INT32_MIN) {
        ret = ESP_ERR_INVALID_ARG;
    } else if (delta != 0) {
        ret = enqueue_locked(h, (int32_t)delta);
    }
    xSemaphoreGive(h->lock);
    return ret;
}

int32_t stepper_get_position(stepper_handle_t h)
{
    return h->position;
}

bool stepper_is_moving(stepper_handle_t h)
{
    return h->position != h->planned;
}

esp_err_t stepper_wait_idle(stepper_handle_t h, TickType_t timeout)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    TickType_t start = xTaskGetTickCount();
    while (stepper_is_moving(h)) {
        if (timeout != portMAX_DELAY && (xTaskGetTickCount() - start) >= timeout) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }
    return ESP_OK;
}

esp_err_t stepper_set_position(stepper_handle_t h, int32_t position)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    esp_err_t ret = ESP_OK;
    xSemaphoreTake(h->lock, portMAX_DELAY);
    if (stepper_is_moving(h)) {
        ret = ESP_ERR_INVALID_STATE;
    } else {
        h->position = position;
        h->planned = position;
    }
    xSemaphoreGive(h->lock);
    return ret;
}

esp_err_t stepper_set_profile(stepper_handle_t h, float start_speed, float max_speed, float accel)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle nulo");

    stepper_config_t c = h->cfg;
    c.start_speed = start_speed;
    c.max_speed = max_speed;
    c.accel = accel;
    ESP_RETURN_ON_ERROR(check_profile(&c), TAG, "perfil de velocidad invalido");

    esp_err_t ret = ESP_OK;
    xSemaphoreTake(h->lock, portMAX_DELAY);   /* con el mutex nadie puede encolar movimientos nuevos */
    if (stepper_is_moving(h)) {
        ret = ESP_ERR_INVALID_STATE;
    } else {
        ret = build_tables(h, &c);
        if (ret == ESP_OK) {
            h->cfg = c;
        }
    }
    xSemaphoreGive(h->lock);
    return ret;
}

esp_err_t stepper_enable(stepper_handle_t h, bool enable)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    set_enable(h, enable);
    return ESP_OK;
}
