#pragma once
#include <mavsdk/plugins/mavlink_passthrough/mavlink_passthrough.h>
#include <memory>

class RCOverride {
public:
    explicit RCOverride(std::shared_ptr<mavsdk::System> system);
    ~RCOverride() = default;

    void send_override(uint16_t roll_pwm, uint16_t pitch_pwm, uint16_t throttle_pwm, uint16_t yaw_pwm);
    void release_override();

private:
    mavsdk::MavlinkPassthrough mavlink_passthrough_;
};
