#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"

#include "esp_log.h"
#include "esp_err.h"

#define BUTTON_PLUS_GPIO   GPIO_NUM_4
#define BUTTON_MINUS_GPIO  GPIO_NUM_5

#define ENCODER_S1_GPIO    GPIO_NUM_6
#define ENCODER_S2_GPIO    GPIO_NUM_7

#define MOTOR_PWM_GPIO     GPIO_NUM_18

#define BUTTON_DEBOUNCE_MS      50

#define ENCODER_COUNTS_PER_REV  84

#define PWM_FREQUENCY            5000
#define PWM_RESOLUTION           LEDC_TIMER_10_BIT
#define PWM_MAX_DUTY             1023

#define MOTOR_MIN_PWM_PERCENT    65.0f
#define MOTOR_MAX_PWM_PERCENT    100.0f

#define MIN_TARGET_RPM           70
#define MAX_TARGET_RPM           120
#define RPM_STEP                 10
#define START_TARGET_RPM         90

#define PID_PERIOD_MS            500

static const char *TAG = "PID_MOTOR";

typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;
    float previous_error;

    float output_min;
    float output_max;
} pid_controller_t;

static volatile int32_t encoder_count = 0;
static volatile uint8_t encoder_prev_state = 0;

static volatile int target_rpm = START_TARGET_RPM;

static float current_rpm = 0.0f;
static float motor_pwm_percent = MOTOR_MIN_PWM_PERCENT;

static pid_controller_t pid = {
    .kp = 0.35f,
    .ki = 0.15f,
    .kd = 0.0f,

    .integral = 0.0f,
    .previous_error = 0.0f,

    .output_min = MOTOR_MIN_PWM_PERCENT,
    .output_max = MOTOR_MAX_PWM_PERCENT
};

static const int8_t encoder_transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static void IRAM_ATTR encoder_isr_handler(void *arg)
{
    uint8_t s1 = gpio_get_level(ENCODER_S1_GPIO);
    uint8_t s2 = gpio_get_level(ENCODER_S2_GPIO);

    uint8_t current_state = (s1 << 1) | s2;

    uint8_t transition =
        (encoder_prev_state << 2) | current_state;

    encoder_count += encoder_transition_table[transition];

    encoder_prev_state = current_state;
}

static void init_buttons(void)
{
    gpio_config_t config = {
        .pin_bit_mask =
            (1ULL << BUTTON_PLUS_GPIO) |
            (1ULL << BUTTON_MINUS_GPIO),

        .mode = GPIO_MODE_INPUT,

        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&config));
}

static void init_encoder(void)
{
    gpio_config_t config = {
        .pin_bit_mask =
            (1ULL << ENCODER_S1_GPIO) |
            (1ULL << ENCODER_S2_GPIO),

        .mode = GPIO_MODE_INPUT,

        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        .intr_type = GPIO_INTR_ANYEDGE
    };

    ESP_ERROR_CHECK(gpio_config(&config));

    encoder_prev_state =
        (gpio_get_level(ENCODER_S1_GPIO) << 1) |
        gpio_get_level(ENCODER_S2_GPIO);

    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    ESP_ERROR_CHECK(
        gpio_isr_handler_add(
            ENCODER_S1_GPIO,
            encoder_isr_handler,
            NULL
        )
    );

    ESP_ERROR_CHECK(
        gpio_isr_handler_add(
            ENCODER_S2_GPIO,
            encoder_isr_handler,
            NULL
        )
    );
}

static void set_motor_pwm(float percent)
{
    if (percent < 0.0f) {
        percent = 0.0f;
    }

    if (percent > 100.0f) {
        percent = 100.0f;
    }

    motor_pwm_percent = percent;

    uint32_t duty =
        (uint32_t)((PWM_MAX_DUTY * percent) / 100.0f);

    ESP_ERROR_CHECK(
        ledc_set_duty(
            LEDC_LOW_SPEED_MODE,
            LEDC_CHANNEL_0,
            duty
        )
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(
            LEDC_LOW_SPEED_MODE,
            LEDC_CHANNEL_0
        )
    );
}

static void init_motor_pwm(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RESOLUTION,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(
        ledc_timer_config(&timer_config)
    );

    ledc_channel_config_t channel_config = {
        .gpio_num = MOTOR_PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(
        ledc_channel_config(&channel_config)
    );

    set_motor_pwm(MOTOR_MIN_PWM_PERCENT);
}

static float pid_update(
    pid_controller_t *controller,
    float setpoint,
    float process_value,
    float dt
)
{
    float error = setpoint - process_value;

    controller->integral += error * dt;

    float derivative =
        (error - controller->previous_error) / dt;

    float output =
        MOTOR_MIN_PWM_PERCENT +
        controller->kp * error +
        controller->ki * controller->integral +
        controller->kd * derivative;

    /*
     * Anti-windup:
     * if output hits a limit, cancel the latest
     * integral accumulation in the same direction.
     */
    if (output > controller->output_max) {
        output = controller->output_max;

        if (error > 0.0f) {
            controller->integral -= error * dt;
        }
    }

    if (output < controller->output_min) {
        output = controller->output_min;

        if (error < 0.0f) {
            controller->integral -= error * dt;
        }
    }

    controller->previous_error = error;

    return output;
}

static void buttons_task(void *arg)
{
    int last_plus_state =
        gpio_get_level(BUTTON_PLUS_GPIO);

    int last_minus_state =
        gpio_get_level(BUTTON_MINUS_GPIO);

    while (1) {
        int plus_state =
            gpio_get_level(BUTTON_PLUS_GPIO);

        int minus_state =
            gpio_get_level(BUTTON_MINUS_GPIO);

        if (last_plus_state == 1 &&
            plus_state == 0) {

            target_rpm += RPM_STEP;

            if (target_rpm > MAX_TARGET_RPM) {
                target_rpm = MAX_TARGET_RPM;
            }

            ESP_LOGI(
                TAG,
                "Target RPM increased: %d",
                target_rpm
            );
        }

        if (last_minus_state == 1 &&
            minus_state == 0) {

            target_rpm -= RPM_STEP;

            if (target_rpm < MIN_TARGET_RPM) {
                target_rpm = MIN_TARGET_RPM;
            }

            ESP_LOGI(
                TAG,
                "Target RPM decreased: %d",
                target_rpm
            );
        }

        last_plus_state = plus_state;
        last_minus_state = minus_state;

        vTaskDelay(
            pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS)
        );
    }
}

static void pid_task(void *arg)
{
    int32_t previous_count = encoder_count;

    const float dt =
        (float)PID_PERIOD_MS / 1000.0f;

    while (1) {
        vTaskDelay(
            pdMS_TO_TICKS(PID_PERIOD_MS)
        );

        int32_t current_count = encoder_count;

        int32_t counts =
            current_count - previous_count;

        previous_count = current_count;

        int32_t absolute_counts = abs(counts);

        current_rpm =
            ((float)absolute_counts * 60.0f) /
            (ENCODER_COUNTS_PER_REV * dt);

        float pwm =
            pid_update(
                &pid,
                (float)target_rpm,
                current_rpm,
                dt
            );

        set_motor_pwm(pwm);

        float error =
            (float)target_rpm - current_rpm;

        ESP_LOGI(
            TAG,
            "SP: %d | "
            "PV: %.1f | "
            "Error: %.1f | "
            "PWM: %.1f%%",
            target_rpm,
            current_rpm,
            error,
            motor_pwm_percent
        );
    }
}

void app_main(void)
{
    ESP_LOGI(
        TAG,
        "PIDMotorSpeedControl starting..."
    );

    ESP_LOGI(
        TAG,
        "PID: Kp=%.2f Ki=%.2f Kd=%.2f",
        pid.kp,
        pid.ki,
        pid.kd
    );

    ESP_LOGI(
        TAG,
        "Encoder: %d counts/revolution",
        ENCODER_COUNTS_PER_REV
    );

    init_buttons();
    init_encoder();
    init_motor_pwm();

    xTaskCreate(
        buttons_task,
        "buttons_task",
        2048,
        NULL,
        5,
        NULL
    );

    xTaskCreate(
        pid_task,
        "pid_task",
        3072,
        NULL,
        5,
        NULL
    );
}