#pragma once

#include "hardware/i2c.h"
#include <cstdint>

namespace quad {

struct ImuSample {
    float accel_x_g = 0.0f;
    float accel_y_g = 0.0f;
    float accel_z_g = 0.0f;
    float gyro_x_dps = 0.0f;
    float gyro_y_dps = 0.0f;
    float gyro_z_dps = 0.0f;
};

class Mpu6050 {
public:
    explicit Mpu6050(i2c_inst_t* i2c);

    bool initialise();
    void calibrate(unsigned int samples = 1000);
    bool read(ImuSample& sample);

private:
    bool write_reg(uint8_t reg, uint8_t value);
    bool read_regs(uint8_t start_reg, uint8_t* buffer, uint8_t length);
    int16_t read_i16_be(const uint8_t* data) const;

    i2c_inst_t* i2c_;
    float gyro_x_offset_ = 0.0f;
    float gyro_y_offset_ = 0.0f;
    float gyro_z_offset_ = 0.0f;
    float accel_x_offset_ = 0.0f;
    float accel_y_offset_ = 0.0f;
    float accel_z_offset_ = 0.0f;
};

}
