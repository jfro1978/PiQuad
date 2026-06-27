#include "esc.h"
#include "config.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include <algorithm>

namespace quad {

namespace {
constexpr float PWM_CLK_DIV = 125.0f; // 125 MHz / 125 = 1 MHz, so one PWM count = 1 us
constexpr uint16_t PWM_WRAP = 20000;   // 20 ms period, standard servo/ESC PWM
}

EscMixer::EscMixer(unsigned int front_right_pin, unsigned int front_left_pin, unsigned int rear_right_pin, unsigned int rear_left_pin)
    : pins_{front_right_pin, front_left_pin, rear_right_pin, rear_left_pin} {}

void EscMixer::initialise() {
    for (unsigned int pin : pins_) {
        configure_pin(pin);
    }
    stop_all();
}

void EscMixer::write_all(uint16_t front_right_us, uint16_t front_left_us, uint16_t rear_right_us, uint16_t rear_left_us) {
    write_pin_us(pins_[0], front_right_us);
    write_pin_us(pins_[1], front_left_us);
    write_pin_us(pins_[2], rear_right_us);
    write_pin_us(pins_[3], rear_left_us);
}

void EscMixer::stop_all() {
    write_all(config::PWM_MIN_US, config::PWM_MIN_US, config::PWM_MIN_US, config::PWM_MIN_US);
}

void EscMixer::configure_pin(unsigned int pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    const unsigned int slice = pwm_gpio_to_slice_num(pin);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, PWM_CLK_DIV);
    pwm_config_set_wrap(&cfg, PWM_WRAP);
    pwm_init(slice, &cfg, true);
}

void EscMixer::write_pin_us(unsigned int pin, uint16_t us) {
    us = std::clamp<uint16_t>(us, config::PWM_MIN_US, config::PWM_MAX_US);
    pwm_set_gpio_level(pin, us);
}

}
