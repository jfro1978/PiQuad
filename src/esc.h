#pragma once

#include <array>
#include <cstdint>

namespace quad {

class EscMixer {
public:
    EscMixer(unsigned int front_right_pin, unsigned int front_left_pin, unsigned int rear_right_pin, unsigned int rear_left_pin);

    void initialise();
    void write_all(uint16_t front_right_us, uint16_t front_left_us, uint16_t rear_right_us, uint16_t rear_left_us);
    void stop_all();

private:
    void configure_pin(unsigned int pin);
    void write_pin_us(unsigned int pin, uint16_t us);

    std::array<unsigned int, 4> pins_;
};

}
