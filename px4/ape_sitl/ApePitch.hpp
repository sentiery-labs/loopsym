#pragma once

#include <cmath>
#include "GeneratedApe.hpp"

// Fixed-reference, near-hover experiment. SI internally, normalized PX4 torque
// only at the boundary. For gz_x500 simulation, never for a flight target.
namespace loopsym
{
// Short, unity-DC-gain pitch PID filter for an X500 auto-landing impact.
// Never use simulated contact or ground truth as a controller input.
class TouchdownFilter
{
public:
	float weight() const { return _weight; }
	bool reset_integral() const { return _on_support; }

	// Retain the sign of the current damping request instead of accumulating
	// the impact in the slow filter. Unit slope for small corrections.
	float damp(float pid, float roll_rate = 0.f) const
	{
		constexpr float knee = .029f;
		// A one-sided impact can reverse the D term while the airframe
		// is still rolling. Add rate braking only during the first 60 ms.
		const float brake = .15f * roll_rate * fmaxf(0.f, 1.f - _elapsed / .060f);
		return pid + _weight * (fmaxf(-knee, fminf(knee, pid - brake)) - pid);
	}

	float step(float pid, float dt, bool eligible, float vz, float az, bool crawl = false)
	{
		if (!eligible || !std::isfinite(dt) || dt < .000125f || dt > .02f ||
		    !std::isfinite(pid) || !std::isfinite(vz) || !std::isfinite(az)) {
			*this = {};
			return pid;
		}

		// Require an actual descent before the impact. vz is down-positive.
		if (!_triggered && _descent > 0.f && az < (crawl ? -15.f : -18.f)) {
			_triggered = true;
		}

		// A supported, stationary airframe cannot track further rotations.
		// Resume integrating if it starts moving vertically again.
		_on_support = _triggered && fabsf(vz) < .12f;
		_descent = vz > (crawl ? .06f : .15f) ? .15f : fmaxf(0.f, _descent - dt);
		if (!_triggered || _elapsed >= .32f) {
			_filtered = pid;
			_weight = 0.f;
			return pid;
		}

		// Low-pass the impulse and blend back to the unmodified rate PID.
		_weight = fminf(1.f, (.32f - _elapsed) / .12f);
		_filtered += (pid - _filtered) * dt / (.26f + dt);
		_elapsed += dt;
		return pid + _weight * (_filtered - pid);
	}

private:
	float _descent{}, _elapsed{}, _weight{}, _filtered{};
	bool _triggered{}, _on_support{};
};

// A live, deliberate low-to-high switch selection is required after each
// disarm, stale input or exit from the three supported pilot modes.
class AuxSwitch
{
public:
	bool step(bool available, float aux, float dt)
	{
		if (!available || !std::isfinite(aux) || fabsf(aux) > 1.f ||
		    !(dt > 0.f && dt <= .02f)) {
			*this = {};
		} else if (aux < -.5f) {
			_ready = true;
			_high = 0.f;
			_selected = false;
		} else if (aux > .5f && _ready) {
			_high += dt;
			_selected = _high >= .08f;
		} else {
			_high = 0.f;
			_selected = false;
		}
		return _selected;
	}

private:
	bool _ready{}, _selected{};
	float _high{};
};

class ApePitch
{
public:
	static constexpr int max_delay = 16;

	struct Sample {
		float dt, error, rate, acceleration, drift;
		float pid, unallocated;
		bool valid;
		float reference{0.f};
		bool direct_stick{false};
		bool switched{false};
	};

	enum Reason { NORMAL, GATE, STALE, INVALID, NONFINITE, GAMMA, XI, HEIGHT };

	bool running() const { return _running; }

	struct Result {
		float output, candidate;
		bool running;
		float gamma, xi;
		Reason reason;
		float allocated, age;
	};

	// Keep conversion fixed when varying only the observer gain. 0 retains
	// the original previous-command behavior. N > 0 means u[k-N].
	bool configure(float scale, int delay, float conversion = 200.f, bool tuned = false, bool roll = false)
	{
		if (!(scale >= 50.f && scale <= 400.f && conversion >= 50.f && conversion <= 400.f)
		    || delay < 0 || delay > max_delay) {
			return false;
		}

		_scale = scale;
		_delay = delay;
		_conversion = conversion;
		_tuned = tuned;
		_roll = roll;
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
		    || !std::isfinite(s.reference) || !std::isfinite(s.error) || fabsf(s.error) > .26f
		    || !std::isfinite(s.rate) || fabsf(s.rate) > 2.f
		    || !std::isfinite(s.acceleration) || !std::isfinite(s.drift)
		    || !std::isfinite(s.pid) || fabsf(s.pid) > 1.f
		    || !std::isfinite(s.unallocated) || fabsf(s.unallocated) > 1.f) {
			return stop(s.pid, INVALID);
		}

		if (!_running) {
			_running = true;
			// Critical damping of the initial innovation dynamics for the
			// reference pitch model (alpha = 4000). Adaptation stays active.
			_x.gamma = _tuned ? 2.f * sqrtf(4000.f) : 0.f;
			_x.q_hat = _prev_q = s.rate;
			_reference = s.reference;
			_prev_output = s.pid;
			_x.v = s.drift + _conversion * s.pid;
			return {s.pid, s.pid, true, _x.gamma, 0.f, NORMAL, NAN, NAN};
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
		// The near-hover slope on sigma=0 at zero acceleration and
		// integral is (Kp*lambda+Ki)/(Kp+Kd*lambda). Match MC_PITCH_P
		// without scaling the measured rate, observer or validity checks.
		constexpr float match = 6.5f * (6.f + .18f * 3.2f) / (6.f * 3.2f + .0001f);
		// Position has a velocity-loop reference and no stick lead.
		const float slope = s.switched && !s.direct_stick ? 1.22f : 1.f;
		const float error = _tuned ? match * slope * s.error : s.error;

		for (int i = 0; i < n; ++i) {
			const float q = _prev_q + (s.rate - _prev_q) * (static_cast<float>(i) / static_cast<float>(n));
			// Same estimated-acceleration input as icaect._dsc(estimated=True).
			const float accel = _tuned ? _x.v + _x.xi : s.acceleration;
			const auto dx = _roll ? generated::roll(_x, -error, q, accel, nominal)
					: generated::pitch(_x, -error, q, accel, nominal);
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
		// Short setpoint lead on manual stick steps. This changes the applied
		// command, so include it in the observer's command history.
		_reference += (s.reference - _reference) * s.dt / (.055f + s.dt);
		const float lead = s.direct_stick ? .95f * (s.reference - _reference) : 0.f;
		// Integrate allocated commands still in transit over the measured
		// lag. On sigma=0 the acceleration slope vs rate is -(Kp+Kd*lambda)/Kd.
		float pending_rate = 0.f;
		if (s.switched) {
			double end = _time;
			for (int j = 1; j <= age; ++j) {
				const auto &past = _history[(_head + max_delay - j) % max_delay];
				pending_rate += _scale * past.value * static_cast<float>(end - past.time);
				end = past.time;
			}
		}
		constexpr float rate_gain = (6.f + .18f * 3.2f) / .18f;
		const float brake = (s.direct_stick ? .68f : .85f) * rate_gain * pending_rate;
		const float candidate = (_x.v - s.drift - brake) / _conversion + lead;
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
	float _reference{}, _prev_q{}, _prev_output{};
	bool _running{false}, _tuned{false}, _roll{false};
};
} // namespace loopsym
