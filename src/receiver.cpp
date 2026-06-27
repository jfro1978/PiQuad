#include "receiver.h"
#include "config.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include <algorithm>

namespace quad {

Receiver* Receiver::instance_ = nullptr;

Receiver::Receiver(unsigned int pitch_pin, unsigned int roll_pin, unsigned int throttle_pin, unsigned int yaw_pin)
    : pins_{pitch_pin, roll_pin, throttle_pin, yaw_pin} {}

void Receiver::initialise() {
    instance_ = this;

    for (unsigned int pin : pins_) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_down(pin);
    }

    gpio_set_irq_enabled_with_callback(pins_[0], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &Receiver::gpio_callback);
    for (size_t i = 1; i < pins_.size(); ++i) {
        gpio_set_irq_enabled(pins_[i], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    }
}

ReceiverChannels Receiver::read() const {
    ReceiverChannels out{};
    out.pitch_us = pulse_width_us_[0];
    out.roll_us = pulse_width_us_[1];
    out.throttle_us = pulse_width_us_[2];
    out.yaw_us = pulse_width_us_[3];

    const uint32_t now = time_us_32();
    out.healthy = true;
    for (size_t i = 0; i < pins_.size(); ++i) {
        const uint16_t pulse = pulse_width_us_[i];
        if (pulse < config::PWM_MIN_US || pulse > config::PWM_MAX_US ||
            static_cast<uint32_t>(now - last_update_us_[i]) > config::RX_FAILSAFE_US) {
            out.healthy = false;
        }
    }
    return out;
}

void Receiver::gpio_callback(unsigned int gpio, uint32_t events) {
    if (instance_ != nullptr) {
        instance_->handle_edge(gpio, events);
    }
}

void Receiver::handle_edge(unsigned int gpio, uint32_t events) {
    const int ch = channel_from_gpio(gpio);
    if (ch < 0) {
        return;
    }

    const uint32_t now = time_us_32();
    if ((events & GPIO_IRQ_EDGE_RISE) != 0) {
        rising_edge_us_[ch] = now;
    }
    if ((events & GPIO_IRQ_EDGE_FALL) != 0) {
        const uint32_t width = now - rising_edge_us_[ch];
        if (width >= 900 && width <= 2100) {
            pulse_width_us_[ch] = static_cast<uint16_t>(width);
            last_update_us_[ch] = now;
        }
    }
}

int Receiver::channel_from_gpio(unsigned int gpio) const {
    for (size_t i = 0; i < pins_.size(); ++i) {
        if (pins_[i] == gpio) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

}
