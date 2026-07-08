#include "RCOverride.h"
#include <mavsdk/mavlink/common/mavlink.h>
#include <mavsdk/mavlink_address.h>
#include <iostream>

RCOverride::RCOverride(std::shared_ptr<mavsdk::System> system)
    : mavlink_passthrough_(system) {}

void RCOverride::send_override(uint16_t roll_pwm, uint16_t pitch_pwm, uint16_t throttle_pwm, uint16_t yaw_pwm) {
    mavlink_passthrough_.queue_message([this, roll_pwm, pitch_pwm, throttle_pwm, yaw_pwm](MavlinkAddress address, uint8_t channel) {
        mavlink_message_t message;
        mavlink_rc_channels_override_t rc_override{};

        rc_override.target_system = mavlink_passthrough_.get_target_sysid();
        rc_override.target_component = mavlink_passthrough_.get_target_compid();

        rc_override.chan1_raw = roll_pwm;      // Roll
        rc_override.chan2_raw = pitch_pwm;     // Pitch
        rc_override.chan3_raw = throttle_pwm;  // Throttle
        rc_override.chan4_raw = yaw_pwm;       // Yaw

        rc_override.chan5_raw = 65535;
        rc_override.chan6_raw = 65535;
        rc_override.chan7_raw = 65535;
        rc_override.chan8_raw = 65535;
        rc_override.chan9_raw = 65535;
        rc_override.chan10_raw = 65535;
        rc_override.chan11_raw = 65535;
        rc_override.chan12_raw = 65535;
        rc_override.chan13_raw = 65535;
        rc_override.chan14_raw = 65535;
        rc_override.chan15_raw = 65535;
        rc_override.chan16_raw = 65535;
        rc_override.chan17_raw = 65535;
        rc_override.chan18_raw = 65535;

        mavlink_msg_rc_channels_override_pack_chan(
            address.system_id,
            address.component_id,
            channel,
            &message,
            rc_override.target_system,
            rc_override.target_component,
            rc_override.chan1_raw,
            rc_override.chan2_raw,
            rc_override.chan3_raw,
            rc_override.chan4_raw,
            rc_override.chan5_raw,
            rc_override.chan6_raw,
            rc_override.chan7_raw,
            rc_override.chan8_raw,
            rc_override.chan9_raw,
            rc_override.chan10_raw,
            rc_override.chan11_raw,
            rc_override.chan12_raw,
            rc_override.chan13_raw,
            rc_override.chan14_raw,
            rc_override.chan15_raw,
            rc_override.chan16_raw,
            rc_override.chan17_raw,
            rc_override.chan18_raw
        );

        return message;
    });
}

void RCOverride::release_override() {
    send_override(0, 0, 0, 0);
}
