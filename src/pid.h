#pragma once

namespace quad {

class Pid {
public:
    Pid(float kp, float ki, float kd, float output_limit, float integral_limit);

    void reset();
    float update(float setpoint, float measurement, float dt_s);

private:
    float kp_;
    float ki_;
    float kd_;
    float output_limit_;
    float integral_limit_;
    float integral_ = 0.0f;
    float previous_error_ = 0.0f;
    bool has_previous_ = false;
};

}
