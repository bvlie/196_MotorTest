#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdarg.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "driver/ledc.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_http_server.h"

/* ============================================================
   Smart Pill Bottle Dispenser - ESP-IDF Full Demo Firmware

   Hardware:
   - ESP32-S3
   - SoftAP webpage at 192.168.4.1
   - Physical dispense button on GPIO6, active LOW
   - Digital IR beam sensor on GPIO4, active LOW when beam is broken
   - DRV8835 phase/enable style motor driver
       M1 PHASE  GPIO17
       M1 ENABLE GPIO18 PWM
       M2 PHASE  GPIO33
       M2 ENABLE GPIO34 PWM

   Tuned movement:
   - One motor attempt = one 1/3 gear rotation
   - Motor 1 step = 380 ms at 37% PWM
   - Motor 2 step = 400 ms at 34% PWM
   - If IR confirms a pill, it is counted.
   - If no pill is confirmed after the timeout, another 1/3 step is tried.
   ============================================================ */

static const char *TAG = "PILLSTATION";

/* -----------------------------
   Wi-Fi SoftAP config
----------------------------- */
#define AP_SSID        "PillPort"
#define AP_PASS        "pillstation"
#define AP_CHANNEL     1
#define AP_MAX_CONN    4

/* -----------------------------
   GPIO config
----------------------------- */
#define DISPENSE_BUTTON_GPIO  GPIO_NUM_6   // active LOW
#define IR_SENSOR_GPIO        GPIO_NUM_4   // active LOW when beam broken

#define M1_PHASE_GPIO         GPIO_NUM_17
#define M1_ENABLE_GPIO        GPIO_NUM_18
#define M2_PHASE_GPIO         GPIO_NUM_33
#define M2_ENABLE_GPIO        GPIO_NUM_34

/* -----------------------------
   Motor PWM config
----------------------------- */
#define MOTOR_PWM_FREQ_HZ      5000
#define MOTOR_PWM_RES          LEDC_TIMER_10_BIT
#define MOTOR_PWM_MAX_DUTY     1023

#define MOTOR_PWM_MODE         LEDC_LOW_SPEED_MODE
#define MOTOR_PWM_TIMER        LEDC_TIMER_0
#define M1_PWM_CHANNEL         LEDC_CHANNEL_0
#define M2_PWM_CHANNEL         LEDC_CHANNEL_1

/* -----------------------------
   Fixed calibrated motor movement

   Motor 1 and Motor 2 are separated because the same PWM/time
   can produce slightly different physical rotation on each mechanism.
----------------------------- */
#define DEFAULT_M1_ONE_THIRD_STEP_MS  380
#define M1_MOTOR_SPEED_PERCENT        37

#define DEFAULT_M2_ONE_THIRD_STEP_MS  400
#define M2_MOTOR_SPEED_PERCENT        34

#define MIN_MOTOR_STEP_MS             100
#define MAX_MOTOR_STEP_MS             1500

/* -----------------------------
   Defaults / tunables from webpage
----------------------------- */
#define NUM_BOTTLES                    2
#define DEFAULT_PILL_TIMEOUT_MS        1200   // check window after each 1/3 step; if no IR hit, retry
#define INTER_BOTTLE_DELAY_MS          1200   // extra wait after a bottle finishes before next bottle starts
#define DEFAULT_MIN_COUNT_GAP_MS       80     // ignore extra LOW edges inside this gap
#define DEFAULT_JAM_BLOCK_MS           500    // beam LOW this long = possible jam
#define BUTTON_DEBOUNCE_MS             250

/* Safety: prevents infinite spinning if bottle is empty or jammed. */
#define MAX_ATTEMPTS_PER_PILL          12

/* Watchdog safety: guarantee at least 1 tick in polling loops. */
#define SAFE_DELAY_TICKS(ms)           ((pdMS_TO_TICKS(ms) > 0) ? pdMS_TO_TICKS(ms) : 1)

/* ============================================================
   Types
   ============================================================ */

typedef enum {
    FSM_IDLE = 0,
    FSM_DISPENSING,
    FSM_LOCKED,
    FSM_ERROR
} dispenser_state_t;

typedef enum {
    CMD_START_DAILY_DOSE = 0,
    CMD_TEST_ONE_PILL,
    CMD_RESET_ALL,
    CMD_STOP_ALL
} command_type_t;

typedef struct {
    command_type_t type;
    int slot;  // 0 or 1 for tests, ignored for daily/reset/stop
} dispenser_cmd_t;

/* ============================================================
   Global state
   ============================================================ */

static SemaphoreHandle_t g_state_mutex = NULL;
static QueueHandle_t g_cmd_q = NULL;

static dispenser_state_t g_state = FSM_IDLE;

/* Default demo: Bottle 1 = 1 pill, Bottle 2 = 2 pills. Webpage can change this. */
static uint8_t g_bottle_dose[NUM_BOTTLES] = {1, 2};
static uint8_t g_dispensed_today[NUM_BOTTLES] = {0, 0};
static bool g_bottle_locked[NUM_BOTTLES] = {false, false};

static int g_current_slot = -1;
static uint8_t g_current_target = 0;
static uint8_t g_current_count = 0;
static bool g_current_is_test = false;

static bool g_motor_running = false;
static bool g_waiting_for_ir_clear = false;
static bool g_drop_seen_this_attempt = false;
static bool g_inter_bottle_waiting = false;
static TickType_t g_inter_bottle_start_tick = 0;

static TickType_t g_motor_stop_tick = 0;
static TickType_t g_attempt_deadline_tick = 0;
static TickType_t g_beam_low_start_tick = 0;
static TickType_t g_last_count_tick = 0;
static uint8_t g_attempts_for_current_pill = 0;

static uint32_t g_m1_step_ms = DEFAULT_M1_ONE_THIRD_STEP_MS;
static uint32_t g_m2_step_ms = DEFAULT_M2_ONE_THIRD_STEP_MS;
static uint32_t g_pill_timeout_ms = DEFAULT_PILL_TIMEOUT_MS;
static uint32_t g_min_count_gap_ms = DEFAULT_MIN_COUNT_GAP_MS;
static uint32_t g_jam_block_ms = DEFAULT_JAM_BLOCK_MS;

static int g_last_ir_level = 1;

static char g_last_event[256] = "System booted. Ready.";
static const char *g_last_reset = "UNKNOWN";

/* ============================================================
   Utility helpers
   ============================================================ */

static const char *bool_str(bool v)
{
    return v ? "true" : "false";
}

static const char *fsm_state_str(dispenser_state_t s)
{
    switch (s) {
    case FSM_IDLE:       return "IDLE";
    case FSM_DISPENSING: return "DISPENSING";
    case FSM_LOCKED:     return "LOCKED";
    case FSM_ERROR:      return "ERROR";
    default:             return "UNKNOWN";
    }
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT_RESET";
    case ESP_RST_SW:        return "SOFTWARE_RESET";
    case ESP_RST_PANIC:     return "PANIC_EXCEPTION";
    case ESP_RST_INT_WDT:   return "INT_WATCHDOG";
    case ESP_RST_TASK_WDT:  return "TASK_WATCHDOG";
    case ESP_RST_WDT:       return "OTHER_WATCHDOG";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
    }
}

static void set_last_event_unlocked(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vsnprintf(g_last_event, sizeof(g_last_event), fmt, args);
    va_end(args);
    g_last_event[sizeof(g_last_event) - 1] = '\0';
    ESP_LOGI(TAG, "%s", g_last_event);
}

static bool all_bottles_locked_unlocked(void)
{
    for (int i = 0; i < NUM_BOTTLES; i++) {
        if (g_bottle_dose[i] > 0 && !g_bottle_locked[i]) {
            return false;
        }
    }
    return true;
}

static int find_next_unlocked_bottle_unlocked(void)
{
    for (int i = 0; i < NUM_BOTTLES; i++) {
        if (g_bottle_dose[i] > 0 && !g_bottle_locked[i]) {
            return i;
        }
    }
    return -1;
}

/* ============================================================
   Motor control
   ============================================================ */

static uint32_t duty_from_percent(uint8_t pct)
{
    if (pct > 100) pct = 100;
    return ((uint32_t)pct * MOTOR_PWM_MAX_DUTY) / 100;
}

static ledc_channel_t motor_channel_for_slot(int slot)
{
    return (slot == 0) ? M1_PWM_CHANNEL : M2_PWM_CHANNEL;
}

static void motor_pwm_set(int slot, uint8_t speed_percent)
{
    if (slot < 0 || slot >= NUM_BOTTLES) return;

    if (speed_percent < 10) speed_percent = 10;
    if (speed_percent > 100) speed_percent = 100;

    ledc_channel_t ch = motor_channel_for_slot(slot);
    uint32_t duty = duty_from_percent(speed_percent);

    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_PWM_MODE, ch, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_PWM_MODE, ch));
}

static void motor_pwm_stop(int slot)
{
    if (slot < 0 || slot >= NUM_BOTTLES) return;

    ledc_channel_t ch = motor_channel_for_slot(slot);
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_PWM_MODE, ch, 0));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_PWM_MODE, ch));
}

static void set_motor_direction(int slot, bool forward)
{
    if (slot == 0) {
        gpio_set_level(M1_PHASE_GPIO, forward ? 1 : 0);
    } else if (slot == 1) {
        gpio_set_level(M2_PHASE_GPIO, forward ? 1 : 0);
    }
}

static void stop_all_motors(void)
{
    motor_pwm_stop(0);
    motor_pwm_stop(1);
}

static void motor_gpio_pwm_init(void)
{
    gpio_config_t phase_conf = {
        .pin_bit_mask = (1ULL << M1_PHASE_GPIO) | (1ULL << M2_PHASE_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&phase_conf));

    gpio_set_level(M1_PHASE_GPIO, 0);
    gpio_set_level(M2_PHASE_GPIO, 0);

    ledc_timer_config_t timer_conf = {
        .speed_mode       = MOTOR_PWM_MODE,
        .timer_num        = MOTOR_PWM_TIMER,
        .duty_resolution  = MOTOR_PWM_RES,
        .freq_hz          = MOTOR_PWM_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t ch1 = {
        .gpio_num   = M1_ENABLE_GPIO,
        .speed_mode = MOTOR_PWM_MODE,
        .channel    = M1_PWM_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = MOTOR_PWM_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch1));

    ledc_channel_config_t ch2 = {
        .gpio_num   = M2_ENABLE_GPIO,
        .speed_mode = MOTOR_PWM_MODE,
        .channel    = M2_PWM_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = MOTOR_PWM_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch2));

    stop_all_motors();
    ESP_LOGI(TAG, "Motor GPIO/PWM initialized");
}

/* ============================================================
   GPIO input init
   ============================================================ */

static void input_gpio_init(void)
{
    gpio_config_t btn = {
        .pin_bit_mask = (1ULL << DISPENSE_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn));

    gpio_config_t ir = {
        .pin_bit_mask = (1ULL << IR_SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&ir));

    g_last_ir_level = gpio_get_level(IR_SENSOR_GPIO);

    ESP_LOGI(TAG, "Inputs initialized: button GPIO%d active-low, IR GPIO%d active-low",
             (int)DISPENSE_BUTTON_GPIO,
             (int)IR_SENSOR_GPIO);
}

/* ============================================================
   FSM helpers - caller must hold g_state_mutex
   ============================================================ */

static void stop_current_motor_unlocked(void)
{
    if (g_current_slot >= 0 && g_current_slot < NUM_BOTTLES) {
        motor_pwm_stop(g_current_slot);
    }
    g_motor_running = false;
}

static uint32_t one_third_step_ms_for_slot(int slot)
{
    return (slot == 0) ? g_m1_step_ms : g_m2_step_ms;
}

static uint8_t motor_speed_percent_for_slot(int slot)
{
    return (slot == 0) ? M1_MOTOR_SPEED_PERCENT : M2_MOTOR_SPEED_PERCENT;
}

static void start_one_third_attempt_unlocked(TickType_t now)
{
    if (g_current_slot < 0 || g_current_slot >= NUM_BOTTLES) return;

    uint32_t step_ms = one_third_step_ms_for_slot(g_current_slot);
    uint8_t speed_percent = motor_speed_percent_for_slot(g_current_slot);

    set_motor_direction(g_current_slot, true);
    motor_pwm_set(g_current_slot, speed_percent);

    g_motor_running = true;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;

    g_motor_stop_tick = now + SAFE_DELAY_TICKS(step_ms);
    g_attempt_deadline_tick = 0;  // only starts after the motor step finishes
    g_attempts_for_current_pill++;

    int ir_level = gpio_get_level(IR_SENSOR_GPIO);
    if (ir_level == 0) {
        g_beam_low_start_tick = now;
    }

    set_last_event_unlocked("Bottle %d attempt %u: motor step started, 1/3 turn (%lu ms @ %u%%). Count=%u/%u.",
                            g_current_slot + 1,
                            g_attempts_for_current_pill,
                            (unsigned long)step_ms,
                            speed_percent,
                            g_current_count,
                            g_current_target);
}

static void enter_error_unlocked(const char *reason)
{
    stop_all_motors();

    g_state = FSM_ERROR;
    g_current_slot = -1;
    g_current_target = 0;
    g_current_count = 0;
    g_current_is_test = false;
    g_motor_running = false;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;
    g_inter_bottle_waiting = false;
    g_inter_bottle_start_tick = 0;
    g_attempts_for_current_pill = 0;

    set_last_event_unlocked("ERROR: %s", reason);
}

static void begin_next_bottle_or_lock_unlocked(void)
{
    int finished_slot = g_current_slot;
    uint8_t counted = g_current_count;
    bool was_test = g_current_is_test;

    if (finished_slot < 0 || finished_slot >= NUM_BOTTLES) {
        g_state = FSM_IDLE;
        return;
    }

    if (!was_test) {
        g_dispensed_today[finished_slot] += counted;
        g_bottle_locked[finished_slot] = true;
    }

    if (was_test) {
        set_last_event_unlocked("Test complete: Bottle %d detected %u pill(s).",
                                finished_slot + 1,
                                counted);

        g_current_slot = -1;
        g_current_target = 0;
        g_current_count = 0;
        g_current_is_test = false;
        g_waiting_for_ir_clear = false;
        g_drop_seen_this_attempt = false;
        g_inter_bottle_waiting = false;
        g_inter_bottle_start_tick = 0;
        g_attempts_for_current_pill = 0;
        g_state = FSM_IDLE;
        return;
    }

    int next = find_next_unlocked_bottle_unlocked();

    if (next < 0) {
        set_last_event_unlocked("Daily dose complete. Bottle %d counted %u pill(s). System locked.",
                                finished_slot + 1,
                                counted);

        g_current_slot = -1;
        g_current_target = 0;
        g_current_count = 0;
        g_current_is_test = false;
        g_waiting_for_ir_clear = false;
        g_drop_seen_this_attempt = false;
        g_inter_bottle_waiting = false;
        g_inter_bottle_start_tick = 0;
        g_attempts_for_current_pill = 0;
        g_state = FSM_LOCKED;
        return;
    }

    g_current_slot = next;
    g_current_target = g_bottle_dose[next];
    if (g_current_target < 1) g_current_target = 1;
    if (g_current_target > 2) g_current_target = 2;
    g_current_count = 0;
    g_current_is_test = false;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;
    g_inter_bottle_waiting = true;
    g_inter_bottle_start_tick = xTaskGetTickCount() + SAFE_DELAY_TICKS(INTER_BOTTLE_DELAY_MS);
    g_attempts_for_current_pill = 0;
    g_state = FSM_DISPENSING;

    set_last_event_unlocked("Bottle %d complete. Waiting %d ms before starting Bottle %d, target=%u.",
                            finished_slot + 1,
                            INTER_BOTTLE_DELAY_MS,
                            next + 1,
                            g_current_target);
}

static bool start_daily_cycle_unlocked(void)
{
    if (g_state == FSM_DISPENSING) {
        set_last_event_unlocked("Busy: already dispensing.");
        return false;
    }

    if (g_state == FSM_ERROR) {
        set_last_event_unlocked("Cannot dispense: error state. Reset first.");
        return false;
    }

    if (all_bottles_locked_unlocked()) {
        g_state = FSM_LOCKED;
        set_last_event_unlocked("HELL NO: dose already dispensed this cycle. Locked until reset.");
        return false;
    }

    int next = find_next_unlocked_bottle_unlocked();

    if (next < 0) {
        g_state = FSM_LOCKED;
        set_last_event_unlocked("No unlocked bottles available.");
        return false;
    }

    g_current_slot = next;
    g_current_target = g_bottle_dose[next];
    if (g_current_target < 1) g_current_target = 1;
    if (g_current_target > 2) g_current_target = 2;
    g_current_count = 0;
    g_current_is_test = false;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;
    g_inter_bottle_waiting = false;
    g_inter_bottle_start_tick = 0;
    g_attempts_for_current_pill = 0;
    g_state = FSM_DISPENSING;

    set_last_event_unlocked("Daily dispense started: Bottle %d target=%u.",
                            next + 1,
                            g_current_target);

    start_one_third_attempt_unlocked(xTaskGetTickCount());
    return true;
}

static bool start_test_cycle_unlocked(int slot)
{
    if (slot < 0 || slot >= NUM_BOTTLES) {
        set_last_event_unlocked("Bad test slot.");
        return false;
    }

    if (g_state == FSM_DISPENSING) {
        set_last_event_unlocked("Busy: already dispensing.");
        return false;
    }

    if (g_state == FSM_ERROR) {
        set_last_event_unlocked("Cannot test: error state. Reset first.");
        return false;
    }

    g_current_slot = slot;
    g_current_target = 1;
    g_current_count = 0;
    g_current_is_test = true;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;
    g_inter_bottle_waiting = false;
    g_inter_bottle_start_tick = 0;
    g_attempts_for_current_pill = 0;
    g_state = FSM_DISPENSING;

    set_last_event_unlocked("Test started: Bottle %d target=1.", slot + 1);
    start_one_third_attempt_unlocked(xTaskGetTickCount());
    return true;
}

static void reset_all_unlocked(void)
{
    stop_all_motors();

    for (int i = 0; i < NUM_BOTTLES; i++) {
        g_dispensed_today[i] = 0;
        g_bottle_locked[i] = false;
    }

    g_current_slot = -1;
    g_current_target = 0;
    g_current_count = 0;
    g_current_is_test = false;
    g_motor_running = false;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;
    g_inter_bottle_waiting = false;
    g_inter_bottle_start_tick = 0;
    g_attempts_for_current_pill = 0;
    g_state = FSM_IDLE;

    set_last_event_unlocked("Reset complete: bottles unlocked, motors stopped.");
}

static void stop_all_unlocked(void)
{
    stop_all_motors();

    g_current_slot = -1;
    g_current_target = 0;
    g_current_count = 0;
    g_current_is_test = false;
    g_motor_running = false;
    g_waiting_for_ir_clear = false;
    g_drop_seen_this_attempt = false;
    g_inter_bottle_waiting = false;
    g_inter_bottle_start_tick = 0;
    g_attempts_for_current_pill = 0;

    if (g_state == FSM_DISPENSING) {
        g_state = FSM_IDLE;
    }

    set_last_event_unlocked("Emergency stop: motors stopped, current dispense canceled.");
}

/* ============================================================
   Tasks
   ============================================================ */

static void button_task(void *arg)
{
    bool was_pressed = false;
    TickType_t last_event_tick = 0;

    while (true) {
        bool pressed = (gpio_get_level(DISPENSE_BUTTON_GPIO) == 0);
        TickType_t now = xTaskGetTickCount();

        if (pressed && !was_pressed) {
            uint32_t elapsed_ms = (uint32_t)((now - last_event_tick) * portTICK_PERIOD_MS);

            if (elapsed_ms >= BUTTON_DEBOUNCE_MS) {
                dispenser_cmd_t cmd = {
                    .type = CMD_START_DAILY_DOSE,
                    .slot = -1
                };

                if (xQueueSend(g_cmd_q, &cmd, 0) != pdPASS) {
                    ESP_LOGW(TAG, "Button press ignored: command queue full");
                } else {
                    ESP_LOGI(TAG, "Physical dispense button pressed");
                }

                last_event_tick = now;
            }
        }

        was_pressed = pressed;
        vTaskDelay(SAFE_DELAY_TICKS(10));
    }
}

static void dispenser_fsm_task(void *arg)
{
    while (true) {
        dispenser_cmd_t cmd;

        while (xQueueReceive(g_cmd_q, &cmd, 0) == pdPASS) {
            xSemaphoreTake(g_state_mutex, portMAX_DELAY);

            switch (cmd.type) {
            case CMD_START_DAILY_DOSE:
                start_daily_cycle_unlocked();
                break;

            case CMD_TEST_ONE_PILL:
                start_test_cycle_unlocked(cmd.slot);
                break;

            case CMD_RESET_ALL:
                reset_all_unlocked();
                break;

            case CMD_STOP_ALL:
                stop_all_unlocked();
                break;

            default:
                set_last_event_unlocked("Unknown command.");
                break;
            }

            xSemaphoreGive(g_state_mutex);
        }

        int ir_level = gpio_get_level(IR_SENSOR_GPIO);  // active LOW
        bool beam_broken = (ir_level == 0);
        TickType_t now = xTaskGetTickCount();

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);

        if (g_state == FSM_DISPENSING && g_current_slot >= 0) {
            if (g_inter_bottle_waiting) {
                if ((int32_t)(now - g_inter_bottle_start_tick) >= 0) {
                    g_inter_bottle_waiting = false;
                    g_inter_bottle_start_tick = 0;

                    set_last_event_unlocked("Inter-bottle pause complete. Starting Bottle %d.",
                                            g_current_slot + 1);

                    start_one_third_attempt_unlocked(now);
                }
            } else {
            /* 1) Motor phase: always finish the full calibrated per-motor step.
                  IR may be seen during this time, but the motor is NOT stopped early. */
            if (g_motor_running && (int32_t)(now - g_motor_stop_tick) >= 0) {
                stop_current_motor_unlocked();
                g_attempt_deadline_tick = now + SAFE_DELAY_TICKS(g_pill_timeout_ms);

                set_last_event_unlocked("Bottle %d motor step done. Checking IR for %lu ms.",
                                        g_current_slot + 1,
                                        (unsigned long)g_pill_timeout_ms);
            }

            /* Jam detection: beam stays LOW too long. */
            if (beam_broken) {
                if (g_last_ir_level != 0) {
                    g_beam_low_start_tick = now;
                } else {
                    uint32_t low_ms = (uint32_t)((now - g_beam_low_start_tick) * portTICK_PERIOD_MS);

                    if (low_ms >= g_jam_block_ms) {
                        enter_error_unlocked("IR beam blocked too long, possible jam.");
                    }
                }
            }

            /* 2) IR detection: HIGH -> LOW transition confirms ONE pill.
                  Do not immediately start the next motor step. Just remember it. */
            if (g_state == FSM_DISPENSING &&
                !g_drop_seen_this_attempt &&
                g_last_ir_level == 1 &&
                ir_level == 0) {

                uint32_t since_count_ms = (uint32_t)((now - g_last_count_tick) * portTICK_PERIOD_MS);

                if (since_count_ms >= g_min_count_gap_ms) {
                    g_current_count++;
                    g_last_count_tick = now;
                    g_drop_seen_this_attempt = true;

                    set_last_event_unlocked("IR confirmed: Bottle %d count %u/%u. Waiting for check window to finish.",
                                            g_current_slot + 1,
                                            g_current_count,
                                            g_current_target);
                }
            }

            /* 3) If the check window finished, decide what to do next.
                  This enforces Motor -> 1.2s IR check -> Motor, instead of jittery immediate restart. */
            if (g_state == FSM_DISPENSING &&
                !g_motor_running &&
                !g_waiting_for_ir_clear &&
                g_attempt_deadline_tick != 0 &&
                (int32_t)(now - g_attempt_deadline_tick) >= 0) {

                if (g_drop_seen_this_attempt) {
                    if (beam_broken) {
                        g_waiting_for_ir_clear = true;
                        set_last_event_unlocked("Pill counted. Waiting for IR beam to clear before continuing.");
                    } else {
                        g_drop_seen_this_attempt = false;
                        g_attempt_deadline_tick = 0;
                        g_attempts_for_current_pill = 0;

                        if (g_current_count >= g_current_target) {
                            begin_next_bottle_or_lock_unlocked();
                        } else {
                            start_one_third_attempt_unlocked(now);
                        }
                    }
                } else {
                    if (g_attempts_for_current_pill >= MAX_ATTEMPTS_PER_PILL) {
                        char reason[128];
                        snprintf(reason, sizeof(reason),
                                 "Bottle %d failed after %u attempts for pill %u/%u.",
                                 g_current_slot + 1,
                                 g_attempts_for_current_pill,
                                 g_current_count + 1,
                                 g_current_target);
                        enter_error_unlocked(reason);
                    } else {
                        set_last_event_unlocked("No pill detected after check window. Retrying Bottle %d with another 1/3 step.",
                                                g_current_slot + 1);
                        start_one_third_attempt_unlocked(now);
                    }
                }
            }

            /* 4) If a pill was counted but the long IR beam was still LOW at the end
                  of the check window, wait for it to return HIGH before starting Bottle 2
                  or the next pill attempt. */
            if (g_state == FSM_DISPENSING &&
                g_waiting_for_ir_clear &&
                !beam_broken) {

                g_waiting_for_ir_clear = false;
                g_drop_seen_this_attempt = false;
                g_attempt_deadline_tick = 0;
                g_attempts_for_current_pill = 0;

                if (g_current_count >= g_current_target) {
                    begin_next_bottle_or_lock_unlocked();
                } else {
                    start_one_third_attempt_unlocked(now);
                }
            }
            }
        }

        g_last_ir_level = ir_level;

        xSemaphoreGive(g_state_mutex);
        vTaskDelay(SAFE_DELAY_TICKS(10));
    }
}

/* ============================================================
   HTTP helper functions
   ============================================================ */

static bool get_query_value(httpd_req_t *req, const char *key, char *out, size_t out_len)
{
    char query[192];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        return false;
    }

    return httpd_query_key_value(query, key, out, out_len) == ESP_OK;
}

static bool get_slot_from_req(httpd_req_t *req, int *out_slot)
{
    char slot_str[8];

    if (!get_query_value(req, "slot", slot_str, sizeof(slot_str))) {
        return false;
    }

    int slot = atoi(slot_str) - 1;

    if (slot < 0 || slot >= NUM_BOTTLES) {
        return false;
    }

    *out_slot = slot;
    return true;
}

static bool enqueue_cmd(command_type_t type, int slot)
{
    dispenser_cmd_t cmd = {
        .type = type,
        .slot = slot
    };

    return xQueueSend(g_cmd_q, &cmd, 0) == pdPASS;
}

/* ============================================================
   HTTP handlers
   ============================================================ */

static esp_err_t root_get_handler(httpd_req_t *req)
{
    const char *html =
        "<!DOCTYPE html>"
        "<html>"
        "<head>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>"
        "<title>PillPort</title>"
        "<style>"
        ":root{--blue:#2563eb;--dark:#0f172a;--muted:#64748b;--bg:#eef4ff;--card:#ffffff;--green:#16a34a;--red:#dc2626;--amber:#d97706;}"
        "*{box-sizing:border-box;}"
        "body{font-family:Inter,Arial,sans-serif;margin:0;background:linear-gradient(135deg,#e0f2fe,#f8fafc 45%,#eef2ff);color:var(--dark);}"
        ".wrap{max-width:980px;margin:0 auto;padding:22px;}"
        ".hero{background:linear-gradient(135deg,#1d4ed8,#2563eb);color:white;border-radius:24px;padding:24px;margin-bottom:18px;box-shadow:0 12px 28px #1d4ed844;}"
        ".hero h1{margin:0 0 8px 0;font-size:32px;}"
        ".hero p{margin:0;opacity:.92;font-size:16px;}"
        ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:16px;}"
        ".card{background:rgba(255,255,255,.95);border:1px solid #dbeafe;border-radius:20px;padding:18px;box-shadow:0 8px 24px #0f172a18;}"
        ".card h2{margin:0 0 12px 0;font-size:21px;}"
        ".dose-card{border:2px solid #bfdbfe;}"
        ".dose-line{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:12px 0;padding:12px;border-radius:16px;background:#eff6ff;}"
        ".dose-line b{font-size:18px;}"
        "button{font-size:15px;font-weight:700;padding:11px 14px;margin:4px;border:0;border-radius:12px;background:var(--blue);color:white;cursor:pointer;box-shadow:0 4px 12px #1d4ed82b;}"
        "button:hover{filter:brightness(.95);}"
        "button.small{background:#475569;}"
        "button.green{background:var(--green);}"
        "button.danger{background:var(--red);}"
        "button.reset{background:var(--amber);}"
        "input{font-size:16px;padding:9px;margin:4px;width:110px;border:1px solid #cbd5e1;border-radius:10px;}"
        "label{display:inline-block;width:190px;color:var(--muted);font-weight:700;}"
        "pre{background:#020617;color:#22c55e;padding:16px;border-radius:16px;overflow:auto;min-height:220px;font-size:13px;}"
        ".pill{display:inline-block;background:#dbeafe;color:#1e40af;border-radius:999px;padding:5px 10px;font-weight:800;font-size:13px;}"
        "</style>"
        "</head>"
        "<body><div class='wrap'>"
        "<div class='hero'>"
        "<h1>Smart Pill Dispenser</h1>"
        "<p>Set Bottle 1 and Bottle 2 dosage here. Caregiver or Patient presses the physical button once. IR confirms each pill drop, then the system locks.</p>"
        "</div>"

        "<div class='grid'>"
        "<div class='card dose-card'>"
        "<h2>Bottle 1 Dose</h2>"
        "<div class='dose-line'><b>Programmed dose</b><span class='pill'>1 or 2 pills</span></div>"
        "<button onclick=\"api('/set?slot=1&dose=1')\">Set Bottle 1: 1 pill</button>"
        "<button onclick=\"api('/set?slot=1&dose=2')\">Set Bottle 1: 2 pills</button>"
        "</div>"

        "<div class='card dose-card'>"
        "<h2>Bottle 2 Dose</h2>"
        "<div class='dose-line'><b>Programmed dose</b><span class='pill'>1 or 2 pills</span></div>"
        "<button onclick=\"api('/set?slot=2&dose=1')\">Set Bottle 2: 1 pill</button>"
        "<button onclick=\"api('/set?slot=2&dose=2')\">Set Bottle 2: 2 pills</button>"
        "</div>"
        "</div>"

                "<div class='grid' style='margin-top:16px;'>"
        "<div class='card'>"
        "<h2>Motor / IR Tuning</h2>"
        "<p style='color:#64748b;margin-top:0;'>Motor speeds are fixed in firmware: Motor 1 = <b>37%</b>, Motor 2 = <b>34%</b>. Use this panel to tune only the motor step time and IR confirmation behavior.</p>"
        "<label>Motor 1 step (ms):</label><input id='m1step' type='number' min='100' max='1500' value='380'><br>"
        "<label>Motor 2 step (ms):</label><input id='m2step' type='number' min='100' max='1500' value='400'><br>"
        "<label>Pill timeout (ms):</label><input id='timeout' type='number' min='450' max='10000' value='1200'><br>"
        "<label>Min count gap (ms):</label><input id='mingap' type='number' min='5' max='2000' value='80'><br>"
        "<label>Jam threshold (ms):</label><input id='jam' type='number' min='50' max='5000' value='500'><br>"
        "<button class='small' onclick=\"setTune()\">Apply Tuning</button>"
        "</div>"

        "<div class='card'>"
        "<h2>Controls</h2>"
        "<button class='green' onclick=\"api('/start')\">Simulate Physical Button</button><br>"
        "<button class='small' onclick=\"api('/test?slot=1')\">Test Bottle 1: 1 Pill</button>"
        "<button class='small' onclick=\"api('/test?slot=2')\">Test Bottle 2: 1 Pill</button><br>"
        "<button class='danger' onclick=\"api('/stop')\">Emergency Stop</button>"
        "<button class='reset' onclick=\"api('/reset')\">Reset / Unlock</button>"
        "</div>"
        "</div>"

        "<h2>Status</h2>"
        "<pre id='status'>Loading...</pre>"

        "<script>"
                "async function api(path){"
        "  try{let r=await fetch(path);let t=await r.text();console.log(r.status,t);}catch(e){console.log(e);}"
        "  await loadStatus();"
        "}"
        "async function setTune(){"
        "  let m1=document.getElementById('m1step').value;"
        "  let m2=document.getElementById('m2step').value;"
        "  let timeout=document.getElementById('timeout').value;"
        "  let mingap=document.getElementById('mingap').value;"
        "  let jam=document.getElementById('jam').value;"
        "  await api('/tune?m1step='+m1+'&m2step='+m2+'&timeout='+timeout+'&mingap='+mingap+'&jam='+jam);"
        "}"
        "function setInputIfNotEditing(id,val){"
        "  const el=document.getElementById(id);"
        "  if(document.activeElement!==el){el.value=val;}"
        "}"
        "async function loadStatus(){"
        "  try{"
        "    let r=await fetch('/status');let t=await r.text();"
        "    document.getElementById('status').textContent=t;"
        "    try{"
        "      let j=JSON.parse(t);"
        "      setInputIfNotEditing('m1step',j.motor1_step_ms);"
        "      setInputIfNotEditing('m2step',j.motor2_step_ms);"
        "      setInputIfNotEditing('timeout',j.pill_timeout_ms);"
        "      setInputIfNotEditing('mingap',j.min_count_gap_ms);"
        "      setInputIfNotEditing('jam',j.jam_block_ms);"
        "    }catch(e){}"
        "  }catch(e){document.getElementById('status').textContent='Status fetch failed: '+e;}"
        "}"
        "setInterval(loadStatus,1500);loadStatus();"
        "</script>"
        "</div></body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    dispenser_state_t state;
    uint8_t dose0, dose1, disp0, disp1;
    bool lock0, lock1;
    int current_slot;
    uint8_t current_target, current_count, attempts;
    bool is_test, motor_running, waiting_clear, drop_seen, inter_bottle_waiting;
    uint32_t m1_step_ms, m2_step_ms, timeout_ms, mingap_ms, jam_ms;
    int ir_level, button_level;
    char event_copy[sizeof(g_last_event)];

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);

    state = g_state;
    dose0 = g_bottle_dose[0];
    dose1 = g_bottle_dose[1];
    disp0 = g_dispensed_today[0];
    disp1 = g_dispensed_today[1];
    lock0 = g_bottle_locked[0];
    lock1 = g_bottle_locked[1];
    current_slot = g_current_slot;
    current_target = g_current_target;
    current_count = g_current_count;
    attempts = g_attempts_for_current_pill;
    is_test = g_current_is_test;
    motor_running = g_motor_running;
    waiting_clear = g_waiting_for_ir_clear;
    inter_bottle_waiting = g_inter_bottle_waiting;
    drop_seen = g_drop_seen_this_attempt;
    m1_step_ms = g_m1_step_ms;
    m2_step_ms = g_m2_step_ms;
    timeout_ms = g_pill_timeout_ms;
    mingap_ms = g_min_count_gap_ms;
    jam_ms = g_jam_block_ms;

    strncpy(event_copy, g_last_event, sizeof(event_copy) - 1);
    event_copy[sizeof(event_copy) - 1] = '\0';

    xSemaphoreGive(g_state_mutex);

    ir_level = gpio_get_level(IR_SENSOR_GPIO);
    button_level = gpio_get_level(DISPENSE_BUTTON_GPIO);

    char resp[2000];

    snprintf(resp, sizeof(resp),
             "{\n"
             "  \"state\": \"%s\",\n"
             "  \"last_reset\": \"%s\",\n"
             "  \"motor1_step_ms\": %lu,\n"
             "  \"motor1_speed_percent\": %d,\n"
             "  \"motor2_step_ms\": %lu,\n"
             "  \"motor2_speed_percent\": %d,\n"
             "  \"inter_bottle_delay_ms\": %d,\n"
             "  \"pill_timeout_ms\": %lu,\n"
             "  \"min_count_gap_ms\": %lu,\n"
             "  \"jam_block_ms\": %lu,\n"
             "  \"ir_level\": %d,\n"
             "  \"ir_beam_broken\": %s,\n"
             "  \"button_level\": %d,\n"
             "  \"button_pressed\": %s,\n"
             "  \"current\": {\n"
             "    \"slot\": %d,\n"
             "    \"target\": %u,\n"
             "    \"count\": %u,\n"
             "    \"attempts_for_current_pill\": %u,\n"
             "    \"motor_running\": %s,\n"
             "    \"waiting_for_ir_clear\": %s,\n"
             "    \"inter_bottle_waiting\": %s,\n"
             "    \"drop_seen_this_attempt\": %s,\n"
             "    \"test_mode\": %s\n"
             "  },\n"
             "  \"bottle1\": {\"dose\": %u, \"dispensed_today\": %u, \"locked\": %s},\n"
             "  \"bottle2\": {\"dose\": %u, \"dispensed_today\": %u, \"locked\": %s},\n"
             "  \"last_event\": \"%s\"\n"
             "}\n",
             fsm_state_str(state),
             g_last_reset,
             (unsigned long)m1_step_ms,
             M1_MOTOR_SPEED_PERCENT,
             (unsigned long)m2_step_ms,
             M2_MOTOR_SPEED_PERCENT,
             INTER_BOTTLE_DELAY_MS,
             (unsigned long)timeout_ms,
             (unsigned long)mingap_ms,
             (unsigned long)jam_ms,
             ir_level,
             bool_str(ir_level == 0),
             button_level,
             bool_str(button_level == 0),
             current_slot + 1,
             current_target,
             current_count,
             attempts,
             bool_str(motor_running),
             bool_str(waiting_clear),
             bool_str(inter_bottle_waiting),
             bool_str(drop_seen),
             bool_str(is_test),
             dose0, disp0, bool_str(lock0),
             dose1, disp1, bool_str(lock1),
             event_copy);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}


static esp_err_t start_get_handler(httpd_req_t *req)
{
    if (!enqueue_cmd(CMD_START_DAILY_DOSE, -1)) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "Command queue full.");
        return ESP_OK;
    }

    httpd_resp_sendstr(req, "Start command queued.");
    return ESP_OK;
}

static esp_err_t test_get_handler(httpd_req_t *req)
{
    int slot = -1;

    if (!get_slot_from_req(req, &slot)) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "Bad slot. Use /test?slot=1 or /test?slot=2");
        return ESP_OK;
    }

    if (!enqueue_cmd(CMD_TEST_ONE_PILL, slot)) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "Command queue full.");
        return ESP_OK;
    }

    httpd_resp_sendstr(req, "Test command queued.");
    return ESP_OK;
}

static esp_err_t reset_get_handler(httpd_req_t *req)
{
    if (!enqueue_cmd(CMD_RESET_ALL, -1)) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "Command queue full.");
        return ESP_OK;
    }

    httpd_resp_sendstr(req, "Reset command queued.");
    return ESP_OK;
}

static esp_err_t stop_get_handler(httpd_req_t *req)
{
    if (!enqueue_cmd(CMD_STOP_ALL, -1)) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "Command queue full.");
        return ESP_OK;
    }

    httpd_resp_sendstr(req, "Stop command queued.");
    return ESP_OK;
}

static esp_err_t set_get_handler(httpd_req_t *req)
{
    int slot = -1;
    char dose_str[8];

    if (!get_slot_from_req(req, &slot)) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "Bad slot. Use /set?slot=1&dose=2");
        return ESP_OK;
    }

    if (!get_query_value(req, "dose", dose_str, sizeof(dose_str))) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "Missing dose. Use dose=1 or dose=2");
        return ESP_OK;
    }

    int dose = atoi(dose_str);

    if (dose != 1 && dose != 2) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "Dose must be 1 or 2.");
        return ESP_OK;
    }

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);

    if (g_state == FSM_DISPENSING) {
        xSemaphoreGive(g_state_mutex);
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "Cannot change dose while dispensing.");
        return ESP_OK;
    }

    g_bottle_dose[slot] = (uint8_t)dose;
    set_last_event_unlocked("Bottle %d dose set to %d pill(s).", slot + 1, dose);

    xSemaphoreGive(g_state_mutex);

    httpd_resp_sendstr(req, "Dose updated.");
    return ESP_OK;
}

static esp_err_t tune_get_handler(httpd_req_t *req)
{
    char m1step_str[16];
    char m2step_str[16];
    char timeout_str[16];
    char mingap_str[16];
    char jam_str[16];

    if (!get_query_value(req, "m1step", m1step_str, sizeof(m1step_str)) ||
        !get_query_value(req, "m2step", m2step_str, sizeof(m2step_str)) ||
        !get_query_value(req, "timeout", timeout_str, sizeof(timeout_str)) ||
        !get_query_value(req, "mingap", mingap_str, sizeof(mingap_str)) ||
        !get_query_value(req, "jam", jam_str, sizeof(jam_str))) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "Use /tune?m1step=380&m2step=400&timeout=1200&mingap=80&jam=500");
        return ESP_OK;
    }

    int m1step = atoi(m1step_str);
    int m2step = atoi(m2step_str);
    int timeout = atoi(timeout_str);
    int mingap = atoi(mingap_str);
    int jam = atoi(jam_str);

    if (m1step < MIN_MOTOR_STEP_MS) m1step = MIN_MOTOR_STEP_MS;
    if (m1step > MAX_MOTOR_STEP_MS) m1step = MAX_MOTOR_STEP_MS;

    if (m2step < MIN_MOTOR_STEP_MS) m2step = MIN_MOTOR_STEP_MS;
    if (m2step > MAX_MOTOR_STEP_MS) m2step = MAX_MOTOR_STEP_MS;

    int larger_step = (m1step > m2step) ? m1step : m2step;
    int min_timeout = larger_step + 50;

    if (timeout < min_timeout) timeout = min_timeout;
    if (timeout > 10000) timeout = 10000;

    if (mingap < 5) mingap = 5;
    if (mingap > 2000) mingap = 2000;

    if (jam < 50) jam = 50;
    if (jam > 5000) jam = 5000;

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);

    if (g_state == FSM_DISPENSING) {
        xSemaphoreGive(g_state_mutex);
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "Cannot tune motor timing while dispensing.");
        return ESP_OK;
    }

    g_m1_step_ms = (uint32_t)m1step;
    g_m2_step_ms = (uint32_t)m2step;
    g_pill_timeout_ms = (uint32_t)timeout;
    g_min_count_gap_ms = (uint32_t)mingap;
    g_jam_block_ms = (uint32_t)jam;

    set_last_event_unlocked("Tuning updated: M1=%dms M2=%dms timeout=%dms mingap=%dms jam=%dms.",
                            m1step, m2step, timeout, mingap, jam);

    xSemaphoreGive(g_state_mutex);

    httpd_resp_sendstr(req, "Tuning updated.");
    return ESP_OK;
}

/* ============================================================
   Web server setup
   ============================================================ */

static httpd_handle_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;

    httpd_handle_t server = NULL;

    esp_err_t ret = httpd_start(&server, &config);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(ret));
        return NULL;
    }

    httpd_uri_t root_uri   = {.uri = "/",       .method = HTTP_GET, .handler = root_get_handler};
    httpd_uri_t status_uri = {.uri = "/status", .method = HTTP_GET, .handler = status_get_handler};
    httpd_uri_t start_uri  = {.uri = "/start",  .method = HTTP_GET, .handler = start_get_handler};
    httpd_uri_t test_uri   = {.uri = "/test",   .method = HTTP_GET, .handler = test_get_handler};
    httpd_uri_t reset_uri  = {.uri = "/reset",  .method = HTTP_GET, .handler = reset_get_handler};
    httpd_uri_t stop_uri   = {.uri = "/stop",   .method = HTTP_GET, .handler = stop_get_handler};
    httpd_uri_t set_uri    = {.uri = "/set",    .method = HTTP_GET, .handler = set_get_handler};
    httpd_uri_t tune_uri   = {.uri = "/tune",   .method = HTTP_GET, .handler = tune_get_handler};

    httpd_register_uri_handler(server, &root_uri);
    httpd_register_uri_handler(server, &status_uri);
    httpd_register_uri_handler(server, &start_uri);
    httpd_register_uri_handler(server, &test_uri);
    httpd_register_uri_handler(server, &reset_uri);
    httpd_register_uri_handler(server, &stop_uri);
    httpd_register_uri_handler(server, &set_uri);
    httpd_register_uri_handler(server, &tune_uri);

    ESP_LOGI(TAG, "HTTP server started");
    return server;
}

/* ============================================================
   Wi-Fi SoftAP setup
   ============================================================ */

static void wifi_init_softap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {0};

    strncpy((char *)wifi_config.ap.ssid, AP_SSID, sizeof(wifi_config.ap.ssid));
    strncpy((char *)wifi_config.ap.password, AP_PASS, sizeof(wifi_config.ap.password));

    wifi_config.ap.ssid_len = strlen(AP_SSID);
    wifi_config.ap.channel = AP_CHANNEL;
    wifi_config.ap.max_connection = AP_MAX_CONN;
    wifi_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "SoftAP started");
    ESP_LOGI(TAG, "SSID: %s", AP_SSID);
    ESP_LOGI(TAG, "PASS: %s", AP_PASS);
    ESP_LOGI(TAG, "Open browser: http://192.168.4.1/");
}

/* ============================================================
   app_main
   ============================================================ */

void app_main(void)
{
    g_last_reset = reset_reason_str(esp_reset_reason());
    ESP_LOGI(TAG, "Booting PillPort. Last reset: %s", g_last_reset);

    g_state_mutex = xSemaphoreCreateMutex();

    if (g_state_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return;
    }

    g_cmd_q = xQueueCreate(8, sizeof(dispenser_cmd_t));

    if (g_cmd_q == NULL) {
        ESP_LOGE(TAG, "Failed to create command queue");
        return;
    }

    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    ESP_ERROR_CHECK(err);

    motor_gpio_pwm_init();
    input_gpio_init();

    xTaskCreate(button_task, "button_task", 4096, NULL, 3, NULL);
    xTaskCreate(dispenser_fsm_task, "dispenser_fsm_task", 8192, NULL, 3, NULL);

    wifi_init_softap();
    start_webserver();

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    set_last_event_unlocked("Ready. Connect to PillPort and open http://192.168.4.1/");
    xSemaphoreGive(g_state_mutex);
}