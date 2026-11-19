#include <math.h>
#include "motors.h"


#include "driver/gpio.h"
#include "driver/ledc.h"


#define PIN_STBY 33

/*left*/
#define PIN_PWA 25
#define PIN_AIN1 26
#define PIN_AIN2 32
/*right*/
#define PIN_PWB 4
#define PIN_BIN1 17
#define PIN_BIN2 16


#define PWM_FREQ_HZ 20000
#define DUTY_MAX 255

#define INVERT_LEFT 0
#define INVERT_RIGHT 0


static void set_one(ledc_channel_t ch, gpio_num_t in1, gpio_num_t in2, float u) {
    if (u > 1.0f) u = 1.0f;
    if (u < -1.0f) u = -1.0f;

    gpio_set_level(in1, u > 0);
    gpio_set_level(in2, u < 0);
    uint32_t duty = (uint32_t) (fabsf(u) * DUTY_MAX + 0.5f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void motors_set(float left, float right) {
    if (INVERT_LEFT) left = -left;
    if (INVERT_RIGHT) right = -right;

    set_one(LEDC_CHANNEL_0,PIN_AIN1,PIN_AIN2, left);
    set_one(LEDC_CHANNEL_1,PIN_BIN1,PIN_BIN2, right);
}


void motors_stop(void) {
    motors_set(0.0f, 0.0f);
}


void motors_init(void) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_STBY) | (1ULL << PIN_AIN1) | (1ULL << PIN_AIN2) | (1ULL << PIN_BIN1) | (
                            1ULL << PIN_BIN2),
        .mode = GPIO_MODE_OUTPUT,
    };

    ESP_ERROR_CHECK(gpio_config(&io));

    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,

    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t ch = {
        .gpio_num = PIN_PWA,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
    ch.gpio_num = PIN_PWB;
    ch.channel = LEDC_CHANNEL_1;
    ESP_ERROR_CHECK(ledc_channel_config(&ch));

    motors_stop();
    gpio_set_level(PIN_STBY, 1);
}
