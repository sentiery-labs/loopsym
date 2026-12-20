#pragma once
#include <cstdint>

// Fields used by RateControl::getRateControlStatus in the desktop-only test.
// No uORB transport or PX4 scheduler is linked into this process.
struct rate_ctrl_status_s {
    std::uint64_t timestamp;
    float rollspeed_integ, pitchspeed_integ, yawspeed_integ, wheel_rate_integ;
};
