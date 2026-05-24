#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"

#include "esp_err.h"
#include "esp_log.h"

const char *TAG = "MotorTest";

// -----------------------------
// Pin config
// -----------------------------
#define M1_PHASE_GPIO   GPIO_NUM_17 // AIN1 / phase for motor A
#define M1_ENABLE_GPIO  GPIO_NUM_18 // AIN2 / enable for motor A
#define M2_PHASE_GPIO   GPIO_NUM_33 // BIN1 / phase for motor B
#define M2_ENABLE_GPIO  GPIO_NUM_34 // BIN2 / enable for motor B

// -----------------------------
// Protocol bytes
// -----------------------------
#define S_OK            0xAA
#define S_ERR           0xFF
#define CMD_ROTATE      0x20

// Simple GPIO motor control (on/off + direction) for two motors.

// Calibrate: time (ms) for the motor shaft to complete ONE revolution.
// Used by both motors for preset timing. Adjust to calibrate.
#define MS_PER_MOTOR_REV     100

// Motor runtime state (per motor)
static bool motor_active_m1 = false;
static bool motor_active_m2 = false;
static TickType_t motor_stop_tick_m1 = 0;
static TickType_t motor_stop_tick_m2 = 0;

static void send_status(uint8_t b)
{
    esp_err_t err = usb_serial_jtag_write_bytes(&b, 1, pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to send status byte 0x%02X: %s", b, esp_err_to_name(err));
    }
}

static void motor_gpio_init(void)
{
    // Configure phase + enable pins for both motors as outputs
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << M1_PHASE_GPIO) | (1ULL << M2_PHASE_GPIO) | (1ULL << M1_ENABLE_GPIO) | (1ULL << M2_ENABLE_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_LOGI(TAG, "GPIO init: M1_PHASE=%d M1_ENABLE=%d M2_PHASE=%d M2_ENABLE=%d", M1_PHASE_GPIO, M1_ENABLE_GPIO, M2_PHASE_GPIO, M2_ENABLE_GPIO);
    ESP_ERROR_CHECK(gpio_set_level(M1_PHASE_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(M2_PHASE_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(M1_ENABLE_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(M2_ENABLE_GPIO, 0));
    ESP_LOGI(TAG, "All GPIO pins set to 0");
}

static void set_motor_enable(uint8_t motor, bool on)
{
    if (motor == 1) {
        ESP_LOGI(TAG, "M1 enable: %d", on ? 1 : 0);
        ESP_ERROR_CHECK(gpio_set_level(M1_ENABLE_GPIO, on ? 1 : 0));
    } else if (motor == 2) {
        ESP_LOGI(TAG, "M2 enable: %d", on ? 1 : 0);
        ESP_ERROR_CHECK(gpio_set_level(M2_ENABLE_GPIO, on ? 1 : 0));
    }
}

static void set_motor_direction(uint8_t motor, bool forward)
{
    if (motor == 1) {
        ESP_LOGI(TAG, "M1 direction: %s", forward ? "forward" : "reverse");
        ESP_ERROR_CHECK(gpio_set_level(M1_PHASE_GPIO, forward ? 1 : 0));
    } else if (motor == 2) {
        ESP_LOGI(TAG, "M2 direction: %s", forward ? "forward" : "reverse");
        ESP_ERROR_CHECK(gpio_set_level(M2_PHASE_GPIO, forward ? 1 : 0));
    }
}

static void stop_motor1(void)
{
    set_motor_enable(1, false);
    motor_active_m1 = false;
}

static void stop_motor2(void)
{
    set_motor_enable(2, false);
    motor_active_m2 = false;
}

static void start_motor1_manual(void)
{
    set_motor_direction(1, true);
    set_motor_enable(1, true);
    motor_active_m1 = false;
}

static void start_motor2_manual(void)
{
    set_motor_direction(2, true);
    set_motor_enable(2, true);
    motor_active_m2 = false;
}

static void start_motor_preset(uint8_t preset)
{
    if (preset < 1 || preset > 6) {
        send_status(S_ERR);
        return;
    }

    // Run both motors forward at full (enable=1)
    set_motor_direction(1, true);
    set_motor_direction(2, true);
    set_motor_enable(1, true);
    set_motor_enable(2, true);

    // Set unified stop time based on single calibration for both motors
    uint32_t run_ms = (uint32_t)MS_PER_MOTOR_REV * preset;
    motor_active_m1 = true;
    motor_active_m2 = true;
    motor_stop_tick_m1 = xTaskGetTickCount() + pdMS_TO_TICKS(run_ms);
    motor_stop_tick_m2 = xTaskGetTickCount() + pdMS_TO_TICKS(run_ms);

    send_status(S_OK);
}

static void check_motor_timeout(void)
{
    TickType_t now = xTaskGetTickCount();

    if (motor_active_m1 && (int32_t)(now - motor_stop_tick_m1) >= 0) {
        stop_motor1();
    }

    if (motor_active_m2 && (int32_t)(now - motor_stop_tick_m2) >= 0) {
        stop_motor2();
    }
}

static void usb_serial_init(void)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();

    esp_err_t err = usb_serial_jtag_driver_install(&cfg);

    // If console setup already installed it, do not crash.
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Motor Test Starting ===");
    motor_gpio_init();
    usb_serial_init();
    ESP_LOGI(TAG, "Initialization complete, waiting for commands");

    uint8_t b = 0;
    bool waiting_for_rotate_preset = false;

    while (true) {
        check_motor_timeout();

        int n = usb_serial_jtag_read_bytes(&b, 1, pdMS_TO_TICKS(10));

        if (n <= 0) {
            continue;
        }

        if (waiting_for_rotate_preset) {
            waiting_for_rotate_preset = false;
            start_motor_preset(b);
            continue;
        }

        // Rotation preset command.
        // Python sends: [CMD_ROTATE, preset]
        if (b == CMD_ROTATE) {
            waiting_for_rotate_preset = true;
            continue;
        }

        // Simple ASCII protocol:
        // '1' -> Start Motor 1 (forward)
        // '2' -> Stop Motor 1
        // '3' -> Start Motor 2 (forward)
        // '4' -> Stop Motor 2
        if (b == '1') {
            ESP_LOGI(TAG, "CMD: Start M1");
            start_motor1_manual();
            send_status(S_OK);
        } else if (b == '2') {
            ESP_LOGI(TAG, "CMD: Stop M1");
            stop_motor1();
            send_status(S_OK);
        } else if (b == '3') {
            ESP_LOGI(TAG, "CMD: Start M2");
            start_motor2_manual();
            send_status(S_OK);
        } else if (b == '4') {
            ESP_LOGI(TAG, "CMD: Stop M2");
            stop_motor2();
            send_status(S_OK);
        } else {
            send_status(S_ERR);
        }
    }
}
