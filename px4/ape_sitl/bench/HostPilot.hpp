#pragma once
// Desktop comparison only. Link unmodified PX4 v1.16.0 AttitudeControl and
// RateControl sources to the generated plant, with no PX4 runtime or Gazebo.
#include <AttitudeControl.hpp>
#include <rate_control.hpp>
#include "../ApePitch.hpp"

class HostPilot
{
    using V = matrix::Vector3f;
    AttitudeControl attitude;
    RateControl rate;
    loopsym::ApePitch core;
    V last_rate{}, residual{};
    bool apply = false, seeded = false;
    float sample_dt = 0.f;
    float predicted = 0.f;
    float stock = 0.f;
    bool active = false;

public:
    V command{};
    // Provisional normalized torque to angular acceleration for roll and pitch.
    // Yaw full scale corresponds to the paper's hover collective and moment arm.
    V gain{200.f, 200.f, 8.12526405f};
    int stride = 4;

    HostPilot()
    {
        attitude.setProportionalGain(V{6.5f, 6.5f, 2.8f}, .4f);
        attitude.setRateLimit(V{math::radians(220.f), math::radians(220.f), math::radians(200.f)});
        attitude.setAttitudeSetpoint(matrix::Quatf{1.f, 0.f, 0.f, 0.f}, 0.f);
        rate.setPidGains(V{.15f, .15f, .2f}, V{.2f, .2f, .1f}, V{.003f, .003f, 0.f});
        rate.setIntegratorLimit(V{.3f, .3f, .3f});
        rate.setFeedForwardGain(V{0.f, 0.f, 0.f});
    }

    void configure(bool enable, int interval, double dt)
    {
        apply = enable;
        stride = interval;
        sample_dt = float(dt * interval);
    }

    void update(double roll, double pitch, double yaw, double p, double q, double r, double drift)
    {
        const matrix::Quatf body{matrix::Eulerf{float(roll), float(pitch), float(yaw)}};
        const auto sp = attitude.update(body);
        const V rates{float(p), float(q), float(r)};
        V acceleration{};
        if (seeded) { acceleration = (rates - last_rate) / sample_dt; }
        last_rate = rates;
        seeded = true;
        for (int i=0; i<3; ++i) {
            rate.setPositiveSaturationFlag(i, residual(i) > 1.e-6f);
            rate.setNegativeSaturationFlag(i, residual(i) < -1.e-6f);
        }
        command = rate.update(rates, sp, acceleration, sample_dt, false);
        stock = command(1);
        const bool valid = std::abs(roll) < .26 && std::abs(pitch) < .26;
        const auto result = core.step({sample_dt, -float(pitch), rates(1), acceleration(1),
                                       float(drift), stock, residual(1), valid}, apply);
        predicted = result.candidate;
        active = result.running;
        command(1) = result.output;
    }

    void allocated(double roll_acc, double pitch_acc, double yaw_acc)
    {
        residual = command - V{float(roll_acc)/gain(0), float(pitch_acc)/gain(1), float(yaw_acc)/gain(2)};
    }

    void record() const
    {
        std::cout << ',' << stock << ',' << predicted << ',' << command(1) << ',' << int(active);
    }
};
