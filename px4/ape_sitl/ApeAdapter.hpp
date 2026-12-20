#pragma once

#if !defined(LOOPSYM_APE_SITL) || !defined(__PX4_POSIX)
#error "This experiment requires the PX4 SITL overlay"
#endif

#include "ApePitch.hpp"
#include <cstdlib>
#include <cstring>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <lib/matrix/matrix/math.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/debug_array.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>

namespace loopsym
{
class ApeAdapter
{
public:
	void init(bool vtol)
	{
		const char *mode = std::getenv("LOOPSYM_APE_MODE");
		const char *model = std::getenv("PX4_SIM_MODEL");
		const bool x500 = model && (!std::strcmp(model, "gz_x500") || !std::strcmp(model, "x500"));
		_apply = mode && !std::strcmp(mode, "pitch");
		_enabled = !vtol && x500 && mode && (_apply || !std::strcmp(mode, "shadow"));
		PX4_INFO("LOOPSYM_APE mode=%s", _enabled ? (_apply ? "pitch" : "shadow") : "off");

		if (_enabled && !_apply) {
			// Isolated 10-degree sample, never sent to the allocator.
			const auto dx = generated::pitch<float>({}, .1745329252f, 0.f, 0.f, 0.f);

			if (std::isfinite(dx.v)) {
				PX4_INFO("LOOPSYM_APE sample_dv=%.6f", static_cast<double>(dx.v));
			}
		}
	}

	float update(float pid, const matrix::Vector3f &rates, float accel, uint64_t sample, bool flying)
	{
		if (!_enabled) { return pid; }

		vehicle_attitude_s a{};
		vehicle_attitude_setpoint_s sp{};
		control_allocator_status_s ca{};
		const float dt = sample > _sample ? static_cast<float>(sample - _sample) * 1.e-6f : 0.f;
		_sample = sample;

		if (!flying || !_att.copy(&a) || !_target.copy(&sp) || !_allocation.copy(&ca)
		    || hrt_elapsed_time(&a.timestamp) > 50000 || hrt_elapsed_time(&sp.timestamp) > 150000
		    || hrt_elapsed_time(&ca.timestamp) > 50000 || sp.reset_integral) {
			_core.reset();
			record(pid, NAN, pid, NAN, false, flying, false, NAN, accel, dt);
			return pid;
		}

		const matrix::Quatf q{a.q};
		const matrix::Quatf goal{sp.q_d};
		const matrix::Eulerf actual{q};
		const matrix::Eulerf reference{goal};
		const bool valid = fabsf(q.norm() - 1.f) < .01f && fabsf(goal.norm() - 1.f) < .01f
				   && fabsf(actual.phi()) < .26f && fabsf(actual.theta()) < .26f
				   && fabsf(reference.theta()) < .17f;
		// X500 base inertia approximation. The reference is piecewise constant.
		const float drift = (.04f - .02166667f) / .02166667f * rates(0) * rates(2);
		const auto result = _core.step({dt, reference.theta() - actual.theta(), rates(1), accel,
						drift, pid, ca.unallocated_torque[1], valid}, _apply);

		if (result.running && sample - _log_time >= 500000) {
			_log_time = sample;
			PX4_INFO("LOOPSYM_APE pitch pid=%.5f raw=%.5f sent=%.5f residual=%.5f",
				 static_cast<double>(pid), static_cast<double>(result.candidate),
				 static_cast<double>(result.output), static_cast<double>(ca.unallocated_torque[1]));
		}

		record(pid, result.candidate, result.output, ca.unallocated_torque[1], result.running, true, valid,
		       reference.theta() - actual.theta(), accel, dt);
		return result.output;
	}

private:
	// SITL record at the rate-loop rate, logged with SDLOG_PROFILE debug bit (5). Slots:
	// 0 pid, 1 candidate, 2 sent, 3 unallocated pitch torque, 4 running, 5 flying gate, 6 valid,
	// 7 pitch error rad, 8 pitch angular accel, 9 dt s, 10 limited candidate (what pitch mode sends).
	void record(float pid, float candidate, float sent, float residual, bool running, bool flying, bool valid,
		    float error, float accel, float dt)
	{
		debug_array_s d{};
		d.id = 1;
		std::strncpy(d.name, "LOOPSYM", sizeof(d.name));
		const float limited = std::isfinite(candidate)
				      ? fmaxf(-1.f, fminf(1.f, pid + fmaxf(-.08f, fminf(.08f, candidate - pid)))) : NAN;
		const float v[] {pid, candidate, sent, residual, running ? 1.f : 0.f, flying ? 1.f : 0.f, valid ? 1.f : 0.f,
				 error, accel, dt, limited};
		std::memcpy(d.data, v, sizeof(v));
		d.timestamp = hrt_absolute_time();
		_debug.publish(d);
	}

	uORB::Publication<debug_array_s> _debug{ORB_ID(debug_array)};
	uORB::Subscription _att{ORB_ID(vehicle_attitude)};
	uORB::Subscription _target{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _allocation{ORB_ID(control_allocator_status)};
	ApePitch _core{};
	uint64_t _sample{}, _log_time{};
	bool _enabled{false}, _apply{false};
};
} // namespace loopsym
