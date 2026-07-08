#pragma once

class PID {
public:
    PID(double kp, double ki, double kd, double min_out, double max_out);
    ~PID() = default;

    double calculate(double setpoint, double current, double dt);
    void reset();

private:
    double kp_;
    double ki_;
    double kd_;
    double min_out_;
    double max_out_;

    double prev_error_{0.0};
    double integral_{0.0};
};
