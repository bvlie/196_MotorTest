#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"

#include "esp_err.h"

// -----------------------------
// Pin config
// -----------------------------
#define M1_PHASE_GPIO   GPIO_NUM_21 // AIN1 / phase for motor A
#define M1_ENABLE_GPIO  GPIO_NUM_22 // AIN2 / enable for motor A
#define M2_PHASE_GPIO   GPIO_NUM_28 // BIN1 / phase for motor B
#define M2_ENABLE_GPIO  GPIO_NUM_29 // BIN2 / enable for motor B

// -----------------------------
// Protocol bytes
// -----------------------------
#define S_OK            0xAA
#define S_ERR           0xFF
#define CMD_ROTATE      0x20

// -----------------------------
// LEDC PWM config
// -----------------------------
#define PWM_MODE        LEDC_LOW_SPEED_MODE
#define PWM_TIMER       LEDC_TIMER_0
#define PWM_CHANNEL_HI  LEDC_CHANNEL_0
#define PWM_CHANNEL_LO  LEDC_CHANNEL_1
#define PWM_RES         LEDC_TIMER_8_BIT
#define PWM_FREQ_HZ     20000

// -----------------------------
// Motor tuning
// -----------------------------
// Higher percent = faster motor. If this goes up, MS_PER_MOTOR_REV usually needs to go down.
#define MOTOR_DRIVE_PERCENT  70

// Calibrate, time for the small gear / motor shaft to complete ONE revolution at MOTOR_DRIVE_PERCENT.
#define MS_PER_MOTOR_REV     100

// -----------------------------
// Motor runtime state
// -----------------------------
static bool motor_active = false;
static TickType_t motor_stop_tick = 0;

static void send_status(uint8_t b)
{
    usb_serial_jtag_write_bytes(&b, 1, pdMS_TO_TICKS(100));
}

static void motor_gpio_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << M1_PHASE_GPIO) | (1ULL << M2_PHASE_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_ERROR_CHECK(gpio_set_level(M1_PHASE_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(M2_PHASE_GPIO, 0));
}

static void motor_pwm_init(void)
{
    ledc_timer_config_t timer_conf = {
        .speed_mode = PWM_MODE,
        .duty_resolution = PWM_RES,
        .timer_num = PWM_TIMER,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };

    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t ch_m1 = {
        .gpio_num = M1_ENABLE_GPIO,
        .speed_mode = PWM_MODE,
        .channel = PWM_CHANNEL_HI,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = PWM_TIMER,
        .duty = 0,
        .hpoint = 0,
    };

    ESP_ERROR_CHECK(ledc_channel_config(&ch_m1));

    ledc_channel_config_t ch_m2 = {
        .gpio_num = M2_ENABLE_GPIO,
        .speed_mode = PWM_MODE,
        .channel = PWM_CHANNEL_LO,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = PWM_TIMER,
        .duty = 0,
        .hpoint = 0,
    };

    ESP_ERROR_CHECK(ledc_channel_config(&ch_m2));
}

static void set_enable_duty(uint32_t m1_duty, uint32_t m2_duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(PWM_MODE, PWM_CHANNEL_HI, m1_duty));
    ESP_ERROR_CHECK(ledc_update_duty(PWM_MODE, PWM_CHANNEL_HI));

    ESP_ERROR_CHECK(ledc_set_duty(PWM_MODE, PWM_CHANNEL_LO, m2_duty));
    ESP_ERROR_CHECK(ledc_update_duty(PWM_MODE, PWM_CHANNEL_LO));
}

static void set_motor_percent(int percent)
{
    if (percent > 100) {
        percent = 100;
    }

    if (percent < -100) {
        percent = -100;
    }

    if (percent == 0) {
        set_enable_duty(0, 0);
        return;
    }

    uint32_t duty = (uint32_t)((abs(percent) * 255) / 100);
    int phase_level = percent > 0 ? 1 : 0;

    ESP_ERROR_CHECK(gpio_set_level(M1_PHASE_GPIO, phase_level));
    ESP_ERROR_CHECK(gpio_set_level(M2_PHASE_GPIO, phase_level));

    set_enable_duty(duty, duty);
}

static void stop_motor(void)
{
    set_motor_percent(0);
    motor_active = false;
}

static void start_motor_preset(uint8_t preset)
{
    if (preset < 1 || preset > 6) {
        send_status(S_ERR);
        return;
    }

    // Gear ratio:
    // small gear = 11 teeth
    // big gear   = 33 teeth
    // ratio      = 3:1
    //
    // Preset 1 = 1 motor rev = 1/3 big gear turn
    // Preset 2 = 2 motor revs = 2/3 big gear turn
    // Preset 3 = 3 motor revs = 1 full big gear turn
    // Preset 4 = 4 motor revs = 1 1/3 big gear turns
    // Preset 5 = 5 motor revs = 1 2/3 big gear turns
    // Preset 6 = 6 motor revs = 2 full big gear turns
    // Presets in main.py
    uint32_t run_ms = MS_PER_MOTOR_REV * preset;

    set_motor_percent(MOTOR_DRIVE_PERCENT);

    motor_active = true;
    motor_stop_tick = xTaskGetTickCount() + pdMS_TO_TICKS(run_ms);

    send_status(S_OK);
}

static void check_motor_timeout(void)
{
    if (!motor_active) {
        return;
    }

    TickType_t now = xTaskGetTickCount();

    if ((int32_t)(now - motor_stop_tick) >= 0) {
        stop_motor();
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
    motor_gpio_init();
    motor_pwm_init();
    usb_serial_init();

    bool waiting_for_rotate_preset = false;
    uint8_t b = 0;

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
        } else {
            send_status(S_ERR);
        }
    }
}