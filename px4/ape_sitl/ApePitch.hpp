#pragma once

#include <cmath>
#include "GeneratedApe.hpp"

// Fixed-reference, near-hover experiment. SI internally, normalized PX4 torque
// only at the boundary. For gz_x500 simulation, never for a flight target.
namespace loopsym
{
class ApePitch
{
public:
	struct Sample {
		float dt, error, rate, acceleration, drift;
		float pid, unallocated;
		bool valid;
	};

	struct Result {
		float output, candidate;
		bool running;
	};

	void reset() { *this = ApePitch{}; }

	Result step(const Sample &s, bool apply)
	{
		if (!s.valid || !std::isfinite(s.dt) || s.dt < .000125f || s.dt > .02f
		    || !std::isfinite(s.error) || fabsf(s.error) > .26f
		    || !std::isfinite(s.rate) || fabsf(s.rate) > 2.f
		    || !std::isfinite(s.acceleration) || !std::isfinite(s.drift)
		    || !std::isfinite(s.pid) || fabsf(s.pid) > 1.f
		    || !std::isfinite(s.unallocated) || fabsf(s.unallocated) > 1.f) {
			reset();
			return {s.pid, s.pid, false};
		}

		if (!_running) {
			_running = true;
			_x.q_hat = _prev_q = s.rate;
			_prev_output = s.pid;
			_x.v = s.drift + scale * s.pid;
			return {s.pid, s.pid, true};
		}

		// Approximate the previous allocated command using the latest CA
		// residual. This is not a measurement of motor thrust.
		const float nominal = s.drift + scale * (_prev_output - s.unallocated);
		const int n = static_cast<int>(ceilf(s.dt / .0005f));
		const float h = s.dt / static_cast<float>(n);

		for (int i = 0; i < n; ++i) {
			const float q = _prev_q + (s.rate - _prev_q) * (static_cast<float>(i) / static_cast<float>(n));
			// The generated model uses zero reference and error = -angle.
			const auto dx = generated::pitch(_x, -s.error, q, s.acceleration, nominal);
			_x.q_hat += h * dx.q_hat;
			_x.xi += h * dx.xi;
			_x.gamma += h * dx.gamma;
			_x.v += h * dx.v;
			_x.ei += h * dx.ei;
			_x.z += h * dx.z;

			if (!std::isfinite(_x.v) || !std::isfinite(_x.q_hat) || !std::isfinite(_x.xi)
			    || !std::isfinite(_x.gamma) || _x.gamma > 500.f || fabsf(_x.xi) > 100.f) {
				reset();
				return {s.pid, s.pid, false};
			}
		}

		_prev_q = s.rate;
		const float candidate = (_x.v - s.drift) / scale;
		const float limited = bound(s.pid + bound(candidate - s.pid, .08f), 1.f);
		_prev_output = apply ? limited : s.pid;
		return {_prev_output, candidate, true};
	}

private:
	// Provisional hover gain [rad/s^2 per normalized torque]. Identify in SITL.
	static constexpr float scale = 200.f;
	static float bound(float v, float limit) { return fmaxf(-limit, fminf(limit, v)); }
	generated::State<float> _x{};
	float _prev_q{}, _prev_output{};
	bool _running{false};
};
} // namespace loopsym
