#include "config.h"
#include "esc.h"
#include "mpu6050.h"
#include "pid.h"
#include "receiver.h"

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include <algorithm>
#include <cstdio>

namespace {

float map_stick_rate(uint16_t pwm_us, float max_rate_dps) {
    const int32_t delta = static_cast<int32_t>(pwm_us) - quad::config::PWM_MID_US;
    if (std::abs(delta) <= quad::config::RX_DEADBAND_US) {
        return 0.0f;
    }
    return static_cast<float>(delta) * max_rate_dps / 500.0f;
}

uint16_t clamp_motor(float value) {
    return static_cast<uint16_t>(std::clamp(value,
        static_cast<float>(quad::config::PWM_MIN_US),
        static_cast<float>(quad::config::PWM_MAX_US)));
}

bool arm_command(const quad::ReceiverChannels& rx) {
    return rx.healthy &&
           rx.throttle_us < quad::config::PWM_ARM_MAX_THROTTLE_US &&
           rx.yaw_us < 1100;
}

bool disarm_command(const quad::ReceiverChannels& rx) {
    return !rx.healthy ||
           (rx.throttle_us < quad::config::PWM_ARM_MAX_THROTTLE_US && rx.yaw_us > 1900);
}

} // namespace

int main() {
    stdio_init_all();

    gpio_init(quad::config::STATUS_LED_PIN);
    gpio_set_dir(quad::config::STATUS_LED_PIN, GPIO_OUT);
    gpio_put(quad::config::STATUS_LED_PIN, 0);

    i2c_inst_t* i2c = quad::config::I2C_PORT_INDEX == 0 ? i2c0 : i2c1;
    i2c_init(i2c, quad::config::I2C_BAUD_HZ);
    gpio_set_function(quad::config::I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(quad::config::I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(quad::config::I2C_SDA_PIN);
    gpio_pull_up(quad::config::I2C_SCL_PIN);

    quad::Receiver receiver(
        quad::config::RX_PITCH_PIN,
        quad::config::RX_ROLL_PIN,
        quad::config::RX_THROTTLE_PIN,
        quad::config::RX_YAW_PIN);
    receiver.initialise();

    quad::EscMixer esc(
        quad::config::ESC_FRONT_RIGHT_PIN,
        quad::config::ESC_FRONT_LEFT_PIN,
        quad::config::ESC_REAR_RIGHT_PIN,
        quad::config::ESC_REAR_LEFT_PIN);
    esc.initialise();

    quad::Mpu6050 imu(i2c);
    if (!imu.initialise()) {
        // MPU failed. Keep motors stopped and blink quickly.
        while (true) {
            esc.stop_all();
            gpio_put(quad::config::STATUS_LED_PIN, 1);
            sleep_ms(100);
            gpio_put(quad::config::STATUS_LED_PIN, 0);
            sleep_ms(100);
        }
    }

    // Keep the quad completely still and level during this step.
    gpio_put(quad::config::STATUS_LED_PIN, 1);
    imu.calibrate(1000);
    gpio_put(quad::config::STATUS_LED_PIN, 0);

    quad::Pid pitch_pid(quad::config::PITCH_KP, quad::config::PITCH_KI, quad::config::PITCH_KD,
                        quad::config::PID_OUTPUT_LIMIT_US, quad::config::PID_INTEGRAL_LIMIT);
    quad::Pid roll_pid(quad::config::ROLL_KP, quad::config::ROLL_KI, quad::config::ROLL_KD,
                       quad::config::PID_OUTPUT_LIMIT_US, quad::config::PID_INTEGRAL_LIMIT);
    quad::Pid yaw_pid(quad::config::YAW_KP, quad::config::YAW_KI, quad::config::YAW_KD,
                      quad::config::PID_OUTPUT_LIMIT_US, quad::config::PID_INTEGRAL_LIMIT);

    bool armed = false;
    uint32_t arm_started_us = 0;
    uint32_t next_loop_us = time_us_32();

    quad::ImuSample imu_sample{};

    while (true) {
        const uint32_t now = time_us_32();
        if (static_cast<int32_t>(now - next_loop_us) < 0) {
            tight_loop_contents();
            continue;
        }
        next_loop_us += quad::config::CONTROL_LOOP_US;

        const quad::ReceiverChannels rx = receiver.read();

        if (disarm_command(rx)) {
            armed = false;
            arm_started_us = 0;
            pitch_pid.reset();
            roll_pid.reset();
            yaw_pid.reset();
        }

        if (!armed) {
            esc.stop_all();
            gpio_put(quad::config::STATUS_LED_PIN, 0);

            if (arm_command(rx)) {
                if (arm_started_us == 0) {
                    arm_started_us = now;
                } else if (static_cast<uint32_t>(now - arm_started_us) > 1000000) {
                    armed = true;
                    pitch_pid.reset();
                    roll_pid.reset();
                    yaw_pid.reset();
                    gpio_put(quad::config::STATUS_LED_PIN, 1);
                }
            } else {
                arm_started_us = 0;
            }
            continue;
        }

        if (!imu.read(imu_sample)) {
            armed = false;
            esc.stop_all();
            continue;
        }

        const float dt_s = quad::config::CONTROL_LOOP_US / 1000000.0f;

        // Axis assumption: MPU gyro X = pitch rate, gyro Y = roll rate, gyro Z = yaw rate.
        // If a motor correction reinforces motion instead of damping it, invert that axis sign below
        // or swap the affected motor-mix signs.
        const float desired_pitch_rate = map_stick_rate(rx.pitch_us, quad::config::MAX_PITCH_RATE_DPS);
        const float desired_roll_rate  = map_stick_rate(rx.roll_us,  quad::config::MAX_ROLL_RATE_DPS);
        const float desired_yaw_rate   = map_stick_rate(rx.yaw_us,   quad::config::MAX_YAW_RATE_DPS);

        const float pitch_correction = pitch_pid.update(desired_pitch_rate, imu_sample.gyro_x_dps, dt_s);
        const float roll_correction  = roll_pid.update(desired_roll_rate,  imu_sample.gyro_y_dps, dt_s);
        const float yaw_correction   = yaw_pid.update(desired_yaw_rate,   imu_sample.gyro_z_dps, dt_s);

        const float throttle = std::clamp(static_cast<float>(rx.throttle_us),
            static_cast<float>(quad::config::PWM_IDLE_ARMED_US),
            static_cast<float>(quad::config::PWM_MIX_MAX_THROTTLE_US));

        // X-frame mixer. Motor order:
        // Front Right: throttle - pitch + roll - yaw
        // Front Left : throttle - pitch - roll + yaw
        // Rear Right : throttle + pitch + roll + yaw
        // Rear Left  : throttle + pitch - roll - yaw
        const uint16_t front_right = clamp_motor(throttle - pitch_correction + roll_correction - yaw_correction);
        const uint16_t front_left  = clamp_motor(throttle - pitch_correction - roll_correction + yaw_correction);
        const uint16_t rear_right  = clamp_motor(throttle + pitch_correction + roll_correction + yaw_correction);
        const uint16_t rear_left   = clamp_motor(throttle + pitch_correction - roll_correction - yaw_correction);

        esc.write_all(front_right, front_left, rear_right, rear_left);
    }
}
