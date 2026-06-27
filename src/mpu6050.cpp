#include "mpu6050.h"
#include "pico/stdlib.h"

namespace quad {
namespace {
constexpr uint8_t MPU6050_ADDR = 0x68;
constexpr uint8_t WHO_AM_I     = 0x75;
constexpr uint8_t PWR_MGMT_1   = 0x6B;
constexpr uint8_t SMPLRT_DIV   = 0x19;
constexpr uint8_t CONFIG       = 0x1A;
constexpr uint8_t GYRO_CONFIG  = 0x1B;
constexpr uint8_t ACCEL_CONFIG = 0x1C;
constexpr uint8_t ACCEL_XOUT_H = 0x3B;

constexpr float GYRO_LSB_PER_DPS = 131.0f;     // +/- 250 dps
constexpr float ACCEL_LSB_PER_G = 16384.0f;    // +/- 2 g
}

Mpu6050::Mpu6050(i2c_inst_t* i2c) : i2c_(i2c) {}

bool Mpu6050::initialise() {
    uint8_t who = 0;
    if (!read_regs(WHO_AM_I, &who, 1)) {
        return false;
    }

    // Some MPU-6050 modules report 0x68; AD0-high variants can report 0x69 if address changed.
    if (who != 0x68) {
        return false;
    }

    // Wake device and use X gyro PLL as clock source.
    if (!write_reg(PWR_MGMT_1, 0x01)) return false;
    sleep_ms(100);

    // 1 kHz / (1 + 3) = 250 Hz sample rate, DLPF enabled.
    if (!write_reg(SMPLRT_DIV, 0x03)) return false;
    if (!write_reg(CONFIG, 0x03)) return false;       // DLPF about 44 Hz gyro / 42 Hz accel
    if (!write_reg(GYRO_CONFIG, 0x00)) return false;  // +/- 250 dps
    if (!write_reg(ACCEL_CONFIG, 0x00)) return false; // +/- 2 g

    return true;
}

void Mpu6050::calibrate(unsigned int samples) {
    ImuSample sample{};
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;

    for (unsigned int i = 0; i < samples; ++i) {
        if (read(sample)) {
            gx += sample.gyro_x_dps;
            gy += sample.gyro_y_dps;
            gz += sample.gyro_z_dps;
            ax += sample.accel_x_g;
            ay += sample.accel_y_g;
            az += sample.accel_z_g - 1.0f; // assume level and stationary, Z sees +1 g
        }
        sleep_ms(3);
    }

    const float n = static_cast<float>(samples);
    gyro_x_offset_ = gx / n;
    gyro_y_offset_ = gy / n;
    gyro_z_offset_ = gz / n;
    accel_x_offset_ = ax / n;
    accel_y_offset_ = ay / n;
    accel_z_offset_ = az / n;
}

bool Mpu6050::read(ImuSample& sample) {
    uint8_t data[14]{};
    if (!read_regs(ACCEL_XOUT_H, data, sizeof(data))) {
        return false;
    }

    const int16_t ax = read_i16_be(&data[0]);
    const int16_t ay = read_i16_be(&data[2]);
    const int16_t az = read_i16_be(&data[4]);
    const int16_t gx = read_i16_be(&data[8]);
    const int16_t gy = read_i16_be(&data[10]);
    const int16_t gz = read_i16_be(&data[12]);

    sample.accel_x_g = (static_cast<float>(ax) / ACCEL_LSB_PER_G) - accel_x_offset_;
    sample.accel_y_g = (static_cast<float>(ay) / ACCEL_LSB_PER_G) - accel_y_offset_;
    sample.accel_z_g = (static_cast<float>(az) / ACCEL_LSB_PER_G) - accel_z_offset_;

    sample.gyro_x_dps = (static_cast<float>(gx) / GYRO_LSB_PER_DPS) - gyro_x_offset_;
    sample.gyro_y_dps = (static_cast<float>(gy) / GYRO_LSB_PER_DPS) - gyro_y_offset_;
    sample.gyro_z_dps = (static_cast<float>(gz) / GYRO_LSB_PER_DPS) - gyro_z_offset_;

    return true;
}

bool Mpu6050::write_reg(uint8_t reg, uint8_t value) {
    const uint8_t data[2] = {reg, value};
    return i2c_write_blocking(i2c_, MPU6050_ADDR, data, 2, false) == 2;
}

bool Mpu6050::read_regs(uint8_t start_reg, uint8_t* buffer, uint8_t length) {
    if (i2c_write_blocking(i2c_, MPU6050_ADDR, &start_reg, 1, true) != 1) {
        return false;
    }
    return i2c_read_blocking(i2c_, MPU6050_ADDR, buffer, length, false) == length;
}

int16_t Mpu6050::read_i16_be(const uint8_t* data) const {
    return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

}
