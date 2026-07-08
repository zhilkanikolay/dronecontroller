#include "PID.h"
#include <algorithm>

PID::PID(double kp, double ki, double kd, double min_out, double max_out)
    : kp_(kp), ki_(ki), kd_(kd), min_out_(min_out), max_out_(max_out) {}

double PID::calculate(double setpoint, double current, double dt) {
    if (dt <= 0.0) return 0.0;

    double error = setpoint - current;
    integral_ += error * dt;
    double derivative = (error - prev_error_) / dt;

    double output = kp_ * error + ki_ * integral_ + kd_ * derivative;
    output = std::max(min_out_, std::min(max_out_, output));

    prev_error_ = error;
    return output;
}

void PID::reset() {
    prev_error_ = 0.0;
    integral_ = 0.0;
}
