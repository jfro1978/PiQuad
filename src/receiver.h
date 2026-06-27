#pragma once

#include <array>
#include <cstdint>

namespace quad {

struct ReceiverChannels {
    uint16_t pitch_us = 1500;
    uint16_t roll_us = 1500;
    uint16_t throttle_us = 1000;
    uint16_t yaw_us = 1500;
    bool healthy = false;
};

class Receiver {
public:
    Receiver(unsigned int pitch_pin, unsigned int roll_pin, unsigned int throttle_pin, unsigned int yaw_pin);

    void initialise();
    ReceiverChannels read() const;

private:
    static void gpio_callback(unsigned int gpio, uint32_t events);
    void handle_edge(unsigned int gpio, uint32_t events);
    int channel_from_gpio(unsigned int gpio) const;

    std::array<unsigned int, 4> pins_;
    volatile uint32_t rising_edge_us_[4]{};
    volatile uint16_t pulse_width_us_[4]{1500, 1500, 1000, 1500};
    volatile uint32_t last_update_us_[4]{};

    static Receiver* instance_;
};

}
