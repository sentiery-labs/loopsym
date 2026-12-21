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
#include <systemlib/mavlink_log.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/rc_channels.h>
#include <uORB/topics/parameter_update.h>
#include <px4_platform_common/param.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/vehicle_local_position.h>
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
		_switch = mode && !std::strcmp(mode, "switch");
		_apply = _switch || (mode && !std::strcmp(mode, "pitch"));
		_enabled = !vtol && x500 && mode && (_apply || !std::strcmp(mode, "shadow"));
		if (_enabled && _switch) {
			_mapping = param_find("RC_MAP_APE_SW");
			update_mapping();
		}
		_tuned = setting("LOOPSYM_APE_TUNED", _switch ? 1 : 0);
		_scale = setting("LOOPSYM_APE_SCALE", _tuned ? 153 : 200);
		_delay = setting("LOOPSYM_APE_DELAY", _tuned ? 7 : 0);
		_conversion = setting("LOOPSYM_APE_CONVERSION", 200);
		_gate = setting("LOOPSYM_APE_GATE", _tuned ? 1 : 0);
		_reset_i = setting("LOOPSYM_APE_RESET_I", _tuned ? 1 : 0);

		// X500 roll gain, measured from PID stick pulses at 28 ms lag.
		// The roll conversion preserves the pitch conversion/gain ratio.
		const bool roll_ok = !_switch || (_gate && _tuned && _reset_i
						 && _roll.configure(111.f, _delay, 145.f, true, true));

		if (_enabled && ((_tuned != 0 && _tuned != 1)
				 || !_core.configure(static_cast<float>(_scale), _delay, static_cast<float>(_conversion), _tuned == 1)
				 || !roll_ok
				 || (_gate != 0 && _gate != 1) || (_reset_i != 0 && _reset_i != 1))) {
			PX4_ERR("Invalid LOOPSYM_APE settings, using PID");
			_enabled = false;
		}

		_filter = _enabled && _apply && _gate ? setting("LOOPSYM_TOUCH_FILTER", 0) : 0;
		PX4_INFO("LOOPSYM_TOUCH_FILTER=%d", int(_filter));
		PX4_INFO("LOOPSYM_APE scale=%d delay=%d conversion=%d gate=%d tuned=%d reset_i=%d",
			 _scale, _delay, _conversion, _gate, _tuned, _reset_i);
		PX4_INFO("LOOPSYM_APE mode=%s", _enabled ? (_switch ? "switch" : (_apply ? "pitch" : "shadow")) : "off");

		if (_enabled && !_apply) {
			// Isolated 10-degree sample, never sent to the allocator.
			const auto dx = generated::pitch<float>({}, .1745329252f, 0.f, 0.f, 0.f);

			if (std::isfinite(dx.v)) {
				PX4_INFO("LOOPSYM_APE sample_dv=%.6f", static_cast<double>(dx.v));
			}
		}
	}

	// Called immediately after update(). Keep standby pitch PID from
	// accumulating an integral it cannot apply. Shadow must never do this.
	bool reset_pitch_integral() const
	{
		return _enabled && _apply && ((_reset_i && _core.running()) || (_filter && _touch.reset_integral()));
	}

	bool reset_roll_integral() const { return (_switch && _roll.running()) || (_filter == 2 && _touch.reset_integral()); }

	float update(matrix::Vector3f &torque, const matrix::Vector3f &rates, const matrix::Vector3f &angular_accel,
		     uint64_t sample, bool flying)
	{
		const float pid = torque(1), accel = angular_accel(1);
		_roll_pid = _roll_sent = torque(0);
		if (!_enabled) { return pid; }

		vehicle_attitude_s a{};
		vehicle_attitude_setpoint_s sp{};
		control_allocator_status_s ca{};
		const float dt = sample > _sample ? static_cast<float>(sample - _sample) * 1.e-6f : 0.f;
		_sample = sample;

		// In the flat gz_x500 test world the local origin is at the pad.
		// Keep the original flying flag separate from this optional gate.
		vehicle_local_position_s pos{};
		const bool height_ok = !_gate || (_position.copy(&pos) && pos.z_valid
						&& hrt_elapsed_time(&pos.timestamp) <= 100000 && pos.z < -.5f);

		float landed_pid = _filter ? landing_pid(pid, rates, dt, flying, pos) : pid;
		if (_filter == 2 && _touch.weight() > 0.f) {
			landed_pid = _touch.damp(pid);
			_roll_sent = torque(0) = _touch.damp(_roll_pid, rates(0));
		}

		const bool selected = !_switch || switch_selected(flying && height_ok, dt);
		if (!selected || !flying || !height_ok || !_att.copy(&a) || !_target.copy(&sp) || !_allocation.copy(&ca)
		    || hrt_elapsed_time(&a.timestamp) > 50000 || hrt_elapsed_time(&sp.timestamp) > 150000
		    || hrt_elapsed_time(&ca.timestamp) > 50000 || sp.reset_integral) {
			const auto reason = !flying ? ApePitch::GATE : (!height_ok ? ApePitch::HEIGHT : ApePitch::STALE);
			_roll.reset();
			_roll_candidate = NAN;
			auto result = _core.stop(landed_pid, selected ? reason : ApePitch::GATE);
			result.candidate = NAN;
			record(pid, result, NAN, flying, false, NAN, accel, dt);
			return result.output;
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
		auto result = _core.step({dt, reference.theta() - actual.theta(), rates(1), accel,
						drift, pid, ca.unallocated_torque[1], valid, reference.theta(), _direct_stick, _switch}, _apply);

		if (_switch) {
			const float roll_error = reference.phi() - actual.phi();
			const float roll_drift = -(.04f - .02166667f) / .02166667f * rates(1) * rates(2);
			auto roll = _roll.step({dt, roll_error, rates(0), angular_accel(0), roll_drift, _roll_pid,
					       ca.unallocated_torque[0], valid && fabsf(reference.phi()) < .17f, reference.phi(), _direct_stick, _switch}, true);
			_roll_candidate = roll.candidate;
			if (!result.running || !roll.running) {
				// One axis rejected a sample. Return both axes to PX4 together.
				_roll.reset();
				if (result.running) { result = _core.stop(pid, roll.reason); }
			} else {
				_roll_sent = torque(0) = roll.output;
			}
		}

		if (result.running && sample - _log_time >= 500000) {
			_log_time = sample;
			PX4_INFO("LOOPSYM_APE pitch pid=%.5f raw=%.5f sent=%.5f residual=%.5f",
				 static_cast<double>(pid), static_cast<double>(result.candidate),
				 static_cast<double>(result.output), static_cast<double>(ca.unallocated_torque[1]));
		}

		record(pid, result, ca.unallocated_torque[1], true, valid,
		       reference.theta() - actual.theta(), accel, dt);
		return result.output;
	}

private:
	void update_mapping()
	{
		int32_t channel{}, mode{}, failsafe{};
		if (param_get(_mapping, &channel) != 0 || param_get(param_find("RC_MAP_FLTMODE"), &mode) != 0
		    || param_get(param_find("RC_MAP_FAILSAFE"), &failsafe) != 0 || channel == mode || channel == failsafe) {
			channel = 0;
		}
		if (_channel != channel) {
			_selector = {};
			_channel = channel;
		}
	}

	float switch_value(const manual_control_setpoint_s &rc)
	{
		if (_channel <= 0) { return NAN; }
		if (rc.data_source != manual_control_setpoint_s::SOURCE_RC) {
			// Joystick extensions are a separate namespace from RC channels.
			if (rc.data_source < manual_control_setpoint_s::SOURCE_MAVLINK_0
			    || rc.data_source > manual_control_setpoint_s::SOURCE_MAVLINK_5
			    || hrt_elapsed_time(&rc.timestamp_sample) >= 150000) { return NAN; }
			const float aux[] {rc.aux1, rc.aux2, rc.aux3, rc.aux4, rc.aux5, rc.aux6};
			return _channel >= 19 && _channel <= 24 ? aux[_channel - 19] : NAN;
		}

		// Use calibrated values, including channel reversal. Reject stale frames,
		// unpopulated MAVLink override fields and channels used by other switches.
		rc_channels_s channels{};
		input_rc_s frame{};
		const int index = _channel - 1;
		if (index >= 18 || !_channels.copy(&channels) || channels.signal_lost
		    || index >= channels.channel_count || hrt_elapsed_time(&channels.timestamp) >= 150000
		    || !_receiver.copy(&frame) || frame.rc_lost || frame.rc_failsafe
		    || index >= frame.channel_count || hrt_elapsed_time(&frame.timestamp_last_signal) >= 150000
		    || frame.values[index] == 0 || frame.values[index] >= UINT16_MAX - 1) { return NAN; }
		for (const auto mapped : channels.function) {
			if (mapped == index) { return NAN; }
		}
		return channels.channels[index];
	}

	bool switch_selected(bool flying, float dt)
	{
		vehicle_status_s s{};
		manual_control_setpoint_s rc{};
		bool fresh = flying && _status.copy(&s) && !s.failsafe && hrt_elapsed_time(&s.timestamp) < 1000000
				   && (s.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB
				       || s.nav_state == vehicle_status_s::NAVIGATION_STATE_ALTCTL
				       || s.nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL)
				   && _manual.copy(&rc) && rc.valid && rc.timestamp_sample != 0
				   && hrt_elapsed_time(&rc.timestamp_sample) < 400000;
		parameter_update_s update{};
		if (_parameters.update(&update)) { update_mapping(); }
		if (_source != rc.data_source) {
			_selector = {};
			_source = rc.data_source;
		}
		// Position mode generates attitude from the velocity loop. Do not
		// amplify its rapid setpoint updates with direct-stick lead.
		_direct_stick = fresh && s.nav_state != vehicle_status_s::NAVIGATION_STATE_POSCTL;
		_aux = fresh ? switch_value(rc) : NAN;
		_selected = _selector.step(fresh, _aux, dt);
		return _selected;
	}

	float landing_pid(float pid, const matrix::Vector3f &rates, float dt, bool flying,
			  const vehicle_local_position_s &pos)
	{
		vehicle_status_s status{};
		vehicle_attitude_s attitude{};
		sensor_accel_s imu{};
		_impact_az = NAN;

		if (flying && pos.z_valid && pos.v_z_valid && pos.z > -.35f && pos.z < (_filter == 2 ? .65f : .35f)
		    && hrt_elapsed_time(&pos.timestamp) < 100000
		    && _status.copy(&status) && status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND
		    && !status.failsafe && hrt_elapsed_time(&status.timestamp) < 1000000
		    && _att.copy(&attitude) && hrt_elapsed_time(&attitude.timestamp) < 50000
		    && fabsf(rates(0)) < 2.f && fabsf(rates(1)) < 2.f) {
			const matrix::Eulerf angles{matrix::Quatf{attitude.q}};
			if (fabsf(angles.phi()) < .17f && fabsf(angles.theta()) < .17f) {
				for (unsigned i = 0; i < sensor_accel_s::ORB_QUEUE_LENGTH && _imu.update(&imu); ++i) {
					if (hrt_elapsed_time(&imu.timestamp) < 12000) { _impact_az = imu.z; }
				}
			}
		}

		return _touch.step(pid, dt, std::isfinite(_impact_az), pos.vz, _impact_az, _filter == 2);
	}

	static int setting(const char *key, int fallback)
	{
		const char *value = std::getenv(key);

		if (!value) { return fallback; }

		char *end = nullptr;
		const long parsed = std::strtol(value, &end, 10);
		return (end != value && *end == 0 && parsed >= 0 && parsed <= 10000) ? static_cast<int>(parsed) : -1;
	}

	// SITL record at the rate-loop rate, logged with SDLOG_PROFILE debug bit (5). Slots:
	// 0 pid, 1 candidate, 2 sent, 3 unallocated pitch torque, 4 running, 5 flying gate, 6 valid,
	// 7 pitch error rad, 8 pitch angular accel, 9 dt s, 10 limited candidate (what pitch mode sends).
	// 11 gamma, 12 xi (both before reset), 13 Reason, 14 observer command, 15 command age s,
	// 16 observer scale, 17 delay setting, 18 conversion, 19 height gate setting, 20 tuned,
	// 21 reset_i setting, 22 actual pitch integral reset request.
	// 23 raw-PID low-pass blend weight, 24 measured vertical specific force, 25 filter enabled,
	// 26 post-impact integral reset (distinct from APE-active anti-windup).
	// 27 roll PID, 28 sent roll, 29 roll candidate, 30 roll running,
	// 31 selected input, 32 switch request, 33 roll integral reset, 34 RC_MAP_APE_SW.
	void record(float pid, const ApePitch::Result &r, float residual, bool flying, bool valid,
		    float error, float accel, float dt)
	{
		if (_switch && _announced != r.running) {
			_announced = r.running;
			const char *name = r.running ? "APE roll + pitch" : "PX4 PID";
			mavlink_log_info(&_message, "Attitude: %s", name);
		}
		debug_array_s d{};
		d.id = 1;
		std::strncpy(d.name, "LOOPSYM", sizeof(d.name));
		const float candidate = r.candidate;
		const float limited = std::isfinite(candidate)
				      ? fmaxf(-1.f, fminf(1.f, pid + fmaxf(-.08f, fminf(.08f, candidate - pid)))) : NAN;
		const float v[] {pid, candidate, r.output, residual, r.running ? 1.f : 0.f, flying ? 1.f : 0.f, valid ? 1.f : 0.f,
				 error, accel, dt, limited, r.gamma, r.xi, static_cast<float>(r.reason), r.allocated, r.age,
				 static_cast<float>(_scale), static_cast<float>(_delay), static_cast<float>(_conversion),
				 static_cast<float>(_gate), static_cast<float>(_tuned), static_cast<float>(_reset_i),
				 reset_pitch_integral() ? 1.f : 0.f, _touch.weight(), _impact_az, static_cast<float>(_filter),
				 _touch.reset_integral() ? 1.f : 0.f, _roll_pid, _roll_sent,
				 _roll_candidate, _roll.running() ? 1.f : 0.f, _aux, _selected ? 1.f : 0.f,
				 reset_roll_integral() ? 1.f : 0.f, static_cast<float>(_channel)};
		std::memcpy(d.data, v, sizeof(v));
		d.timestamp = hrt_absolute_time();
		_debug.publish(d);
	}

	uORB::Publication<debug_array_s> _debug{ORB_ID(debug_array)};
	uORB::Subscription _att{ORB_ID(vehicle_attitude)};
	uORB::Subscription _target{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _allocation{ORB_ID(control_allocator_status)};
	uORB::Subscription _position{ORB_ID(vehicle_local_position)};
	int _scale{}, _delay{}, _conversion{}, _gate{}, _tuned{}, _reset_i{};
	uORB::Subscription _status{ORB_ID(vehicle_status)};
	uORB::Subscription _imu{ORB_ID(sensor_accel)};
	TouchdownFilter _touch{};
	float _impact_az{NAN};
	int _filter{};
	float _roll_pid{}, _roll_sent{};
	param_t _mapping{PARAM_INVALID};
	int32_t _channel{};
	uint8_t _source{};
	uORB::Subscription _parameters{ORB_ID(parameter_update)};
	uORB::Subscription _channels{ORB_ID(rc_channels)};
	uORB::Subscription _receiver{ORB_ID(input_rc)};
	uORB::Subscription _manual{ORB_ID(manual_control_setpoint)};
	orb_advert_t _message{};
	AuxSwitch _selector{};
	bool _switch{}, _selected{}, _announced{}, _direct_stick{};
	float _aux{NAN}, _roll_candidate{NAN};
	ApePitch _core{}, _roll{};
	uint64_t _sample{}, _log_time{};
	bool _enabled{false}, _apply{false};
};
} // namespace loopsym
