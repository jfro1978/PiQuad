#include "pid.h"
#include <algorithm>

namespace quad {

Pid::Pid(float kp, float ki, float kd, float output_limit, float integral_limit)
    : kp_(kp), ki_(ki), kd_(kd), output_limit_(output_limit), integral_limit_(integral_limit) {}

void Pid::reset() {
    integral_ = 0.0f;
    previous_error_ = 0.0f;
    has_previous_ = false;
}

float Pid::update(float setpoint, float measurement, float dt_s) {
    if (dt_s <= 0.0f) {
        return 0.0f;
    }

    const float error = setpoint - measurement;

    integral_ += error * dt_s;
    integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);

    float derivative = 0.0f;
    if (has_previous_) {
        derivative = (error - previous_error_) / dt_s;
    }

    previous_error_ = error;
    has_previous_ = true;

    const float output = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    return std::clamp(output, -output_limit_, output_limit_);
}

}
