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
	static constexpr int max_delay = 16;

	struct Sample {
		float dt, error, rate, acceleration, drift;
		float pid, unallocated;
		bool valid;
	};

	enum Reason { NORMAL, GATE, STALE, INVALID, NONFINITE, GAMMA, XI, HEIGHT };

	struct Result {
		float output, candidate;
		bool running;
		float gamma, xi;
		Reason reason;
		float allocated, age;
	};

	// Keep conversion fixed when varying only the observer gain. 0 retains
	// the original previous-command behavior. N > 0 means u[k-N].
	bool configure(float scale, int delay, float conversion = 200.f)
	{
		if (!(scale >= 50.f && scale <= 400.f && conversion >= 50.f && conversion <= 400.f)
		    || delay < 0 || delay > max_delay) {
			return false;
		}

		_scale = scale;
		_delay = delay;
		_conversion = conversion;
		reset();
		return true;
	}

	void reset()
	{
		_x = {};
		_running = false;
		_head = _count = 0;
		_time = 0.f;
	}

	Result stop(float pid, Reason reason)
	{
		const Result r{pid, pid, false, _x.gamma, _x.xi, reason, NAN, NAN};
		reset();
		return r;
	}

	Result step(const Sample &s, bool apply)
	{
		if (!s.valid || !std::isfinite(s.dt) || s.dt < .000125f || s.dt > .02f
		    || !std::isfinite(s.error) || fabsf(s.error) > .26f
		    || !std::isfinite(s.rate) || fabsf(s.rate) > 2.f
		    || !std::isfinite(s.acceleration) || !std::isfinite(s.drift)
		    || !std::isfinite(s.pid) || fabsf(s.pid) > 1.f
		    || !std::isfinite(s.unallocated) || fabsf(s.unallocated) > 1.f) {
			return stop(s.pid, INVALID);
		}

		if (!_running) {
			_running = true;
			_x.q_hat = _prev_q = s.rate;
			_prev_output = s.pid;
			_x.v = s.drift + _conversion * s.pid;
			return {s.pid, s.pid, true, 0.f, 0.f, NORMAL, NAN, NAN};
		}

		// Pair the previous output with the latest CA residual before
		// buffering. Hold the oldest available pair during history warmup.
		_history[_head] = {_prev_output - s.unallocated, _time};
		_time += static_cast<double>(s.dt);
		_head = (_head + 1) % max_delay;

		if (_count < max_delay) { ++_count; }

		const int age = _delay == 0 ? 1 : (_count < _delay ? _count : _delay);
		const auto &cmd = _history[(_head + max_delay - age) % max_delay];
		const float nominal = s.drift + _scale * cmd.value;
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
			    || !std::isfinite(_x.gamma) || !std::isfinite(_x.ei) || !std::isfinite(_x.z)) {
				return stop(s.pid, NONFINITE);
			}

			if (_x.gamma > 500.f) { return stop(s.pid, GAMMA); }

			if (fabsf(_x.xi) > 100.f) { return stop(s.pid, XI); }
		}

		_prev_q = s.rate;
		const float candidate = (_x.v - s.drift) / _conversion;
		const float limited = bound(s.pid + bound(candidate - s.pid, .08f), 1.f);
		_prev_output = apply ? limited : s.pid;
		return {_prev_output, candidate, true, _x.gamma, _x.xi, NORMAL, cmd.value, static_cast<float>(_time - cmd.time)};
	}

private:
	struct Command { float value; double time; };
	Command _history[max_delay]{};
	int _head{}, _count{}, _delay{};
	float _scale{200.f}, _conversion{200.f};
	double _time{};
	static float bound(float v, float limit) { return fmaxf(-limit, fminf(limit, v)); }
	generated::State<float> _x{};
	float _prev_q{}, _prev_output{};
	bool _running{false};
};
} // namespace loopsym
