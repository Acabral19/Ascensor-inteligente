/**
 * @file stepper.h
 * @brief Driver modular para motores paso a paso con interfaz STEP/DIR
 *        (A4988, DRV8825, TB6600, etc.) usando el periférico RMT de ESP-IDF.
 *
 * - Un handle por motor (puedes crear varios; cada uno usa un canal RMT TX).
 * - Pulsos por hardware con rampa de aceleración/desaceleración.
 * - Comandos no bloqueantes: se encolan y los ejecuta una tarea por motor.
 * - Control de posición relativa y absoluta.
 *
 * Requiere ESP-IDF >= 5.0 (API nueva de RMT).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hal/gpio_types.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Handle opaco de un motor. */
typedef struct stepper *stepper_handle_t;

/** Configuración de un motor. Los campos en 0 usan valores por defecto. */
typedef struct {
    gpio_num_t step_pin;      /**< Pin STEP (salida por RMT) */
    gpio_num_t dir_pin;       /**< Pin DIR */
    gpio_num_t en_pin;        /**< Pin ENABLE, o GPIO_NUM_NC si no se usa */
    bool en_active_low;       /**< true: el driver se habilita con nivel bajo (A4988/DRV8825) */
    bool dir_invert;          /**< Invierte el sentido de giro */
    bool auto_disable;        /**< true: apaga el driver (EN) cuando no quedan movimientos */
    uint32_t pulse_high_us;   /**< Ancho del pulso STEP en µs (0 = 5) */
    float start_speed;        /**< Velocidad de arranque (pasos/s) */
    float max_speed;          /**< Velocidad de crucero (pasos/s) */
    float accel;              /**< Aceleración (pasos/s^2) */
    uint8_t queue_len;        /**< Movimientos que caben en la cola (0 = 8) */
    uint8_t task_priority;    /**< Prioridad de la tarea del motor (0 = 10) */
    uint32_t task_stack;      /**< Stack de la tarea en bytes (0 = 4096) */
} stepper_config_t;

/** Configuración por defecto: conservadora (4000 pasos/s, 10000 pasos/s^2). */
#define STEPPER_CONFIG_DEFAULT(step, dir, en) { \
    .step_pin = (step),                         \
    .dir_pin = (dir),                           \
    .en_pin = (en),                             \
    .en_active_low = true,                      \
    .dir_invert = false,                        \
    .auto_disable = true,                       \
    .pulse_high_us = 5,                         \
    .start_speed = 500.0f,                      \
    .max_speed = 4000.0f,                       \
    .accel = 10000.0f,                          \
    .queue_len = 8,                             \
    .task_priority = 10,                        \
    .task_stack = 4096,                         \
}

/**
 * @brief Crea un motor: configura pines, canal RMT, tablas de rampa y tarea.
 * @return ESP_OK, ESP_ERR_INVALID_ARG (config inválida), ESP_ERR_NO_MEM,
 *         o el error del driver RMT (p. ej. ESP_ERR_NOT_FOUND si no hay canales libres).
 */
esp_err_t stepper_new(const stepper_config_t *config, stepper_handle_t *out_handle);

/**
 * @brief Elimina el motor y libera todo. Termina el movimiento en curso y
 *        descarta los que estén pendientes en la cola.
 */
esp_err_t stepper_del(stepper_handle_t handle);

/**
 * @brief Movimiento relativo (pasos con signo: + y - cambian el sentido).
 *        No bloquea: encola el comando. Es seguro llamarla desde varias tareas.
 * @return ESP_OK, o ESP_ERR_NO_MEM si la cola está llena.
 */
esp_err_t stepper_move(stepper_handle_t handle, int32_t steps);

/**
 * @brief Movimiento a posición absoluta (en pasos, respecto al cero actual).
 *        Calcula la diferencia contra el último objetivo encolado.
 */
esp_err_t stepper_move_to(stepper_handle_t handle, int32_t target);

/** Posición real actual (se actualiza al terminar cada movimiento). */
int32_t stepper_get_position(stepper_handle_t handle);

/** true si hay movimientos en curso o pendientes. */
bool stepper_is_moving(stepper_handle_t handle);

/**
 * @brief Espera a que terminen todos los movimientos.
 * @param timeout Ticks máximos de espera (portMAX_DELAY = sin límite).
 * @return ESP_OK o ESP_ERR_TIMEOUT.
 */
esp_err_t stepper_wait_idle(stepper_handle_t handle, TickType_t timeout);

/**
 * @brief Define la posición actual como `position` (p. ej. 0 tras un homing).
 *        Solo con el motor detenido (si no, ESP_ERR_INVALID_STATE).
 */
esp_err_t stepper_set_position(stepper_handle_t handle, int32_t position);

/**
 * @brief Cambia velocidad de arranque, crucero y aceleración (reconstruye las
 *        tablas de rampa). Solo con el motor detenido (si no, ESP_ERR_INVALID_STATE).
 */
esp_err_t stepper_set_profile(stepper_handle_t handle, float start_speed,
                              float max_speed, float accel);

/** Habilita/deshabilita manualmente el driver (pin EN), p. ej. para mantener torque. */
esp_err_t stepper_enable(stepper_handle_t handle, bool enable);

#ifdef __cplusplus
}
#endif
