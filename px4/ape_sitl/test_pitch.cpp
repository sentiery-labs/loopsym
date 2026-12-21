#include "ApePitch.hpp"
#include <cassert>
#include <initializer_list>
#include <limits>

int main()
{
	loopsym::AuxSwitch aux;
	// Starting high or recovering high must never engage APE.
	for (int i = 0; i < 100; ++i) { assert(!aux.step(true, 1.f, .004f)); }
	assert(!aux.step(true, -1.f, .004f));
	for (int i = 0; i < 19; ++i) { assert(!aux.step(true, 1.f, .004f)); }
	assert(!aux.step(true, .1f, .004f));
	for (int i = 0; i < 19; ++i) { assert(!aux.step(true, 1.f, .004f)); }
	assert(aux.step(true, 1.f, .004f));
	assert(!aux.step(true, -1.f, .004f));
	for (int i = 0; i < 21; ++i) { aux.step(true, 1.f, .004f); }
	assert(aux.step(true, .9f, .004f));
	assert(!aux.step(false, .9f, .004f));
	for (int i = 0; i < 100; ++i) { assert(!aux.step(true, 1.f, .004f)); }
	assert(!aux.step(true, -1.f, .004f));
	assert(!aux.step(true, NAN, .004f));
	for (int i = 0; i < 100; ++i) { assert(!aux.step(true, 1.f, .004f)); }

	// The optional landing response does nothing in cruise or without a
	// preceding descent. A large vertical impulse starts one short filter.
	loopsym::TouchdownFilter filter;
	assert(filter.step(.2f, .004f, false, .3f, -70.f) == .2f);
	assert(filter.step(.1f, .004f, true, 0.f, -70.f) == .1f);
	assert(filter.weight() == 0.f && !filter.reset_integral());
	assert(filter.step(0.f, .004f, true, .3f, -9.8f) == 0.f);
	float first = filter.step(-.25f, .004f, true, .3f, -70.f);
	assert(first < 0.f && first > -.01f && filter.weight() == 1.f);
	assert(fabsf(filter.damp(-.25f) + .029f) < .00001f);
	assert(fabsf(filter.damp(.25f) - .029f) < .00001f);
	assert(fabsf(filter.damp(.001f) - .001f) < .000001f);
	assert(!filter.reset_integral());
	for (int i = 0; i < 85; ++i) {
		const float before = filter.weight();
		filter.step(.04f, .004f, true, 0.f, -9.8f);
		assert(filter.weight() <= before && filter.reset_integral());
	}
	assert(filter.weight() == 0.f);
	assert(filter.damp(.12f) == .12f);
	assert(filter.step(.2f, .004f, true, -.4f, -40.f) == .2f);
	assert(!filter.reset_integral());
	assert(filter.step(.1f, .004f, false, 0.f, -9.8f) == .1f);
	filter.step(0.f, .004f, true, .4f, -10.f);
	filter.step(.5f, .004f, true, 0.f, -30.f);
	assert(filter.weight() == 1.f);
	assert(filter.step(.2f, .004f, true, 0.f, NAN) == .2f);
	assert(filter.weight() == 0.f && !filter.reset_integral());

	// The slower crawl has its own descent and acceleration thresholds.
	// Check the sign, duration and magnitude of the extra roll brake.
	for (float sign : {-1.f, 1.f}) {
		filter = {};
		filter.step(0.f, .004f, true, .1f, -9.8f, true);
		filter.step(0.f, .004f, true, .1f, -16.f, true);
		assert(filter.weight() == 1.f);
		assert(sign * filter.damp(0.f, sign * .1f) < -.01f);
		assert(fabsf(filter.damp(sign * .5f, -sign * .2f)) < .03f);
		for (int i = 0; i < 16; ++i) { filter.step(0.f, .004f, true, .01f, -10.f, true); }
		assert(filter.damp(0.f, sign * .1f) == 0.f);
	}
	filter = {};
	filter.step(0.f, .004f, true, .1f, -9.8f);
	filter.step(0.f, .004f, true, .1f, -16.f);
	assert(filter.weight() == 0.f);

	using loopsym::ApePitch;
	// The direct-stick lead must start without a kick and stay out of
	// Position's attitude setpoint path. Use independent roll states.
	ApePitch direct, position;
	assert(direct.configure(111.f, 7, 145.f, true, true));
	assert(position.configure(111.f, 7, 145.f, true, true));
	ApePitch::Sample roll{.004f, .01f, 0.f, 0.f, 0.f, .004f, 0.f, true, .01f, true};
	assert(direct.step(roll, true).output == roll.pid);
	roll.direct_stick = false;
	assert(position.step(roll, true).output == roll.pid);
	roll.reference += .04f;
	roll.error += .04f;
	const auto velocity_request = position.step(roll, true);
	roll.direct_stick = true;
	const auto stick_request = direct.step(roll, true);
	assert(fabsf(stick_request.candidate - velocity_request.candidate - .95f * .04f * .055f / .059f) < 1.e-6f);
	roll.reference = NAN;
	assert(!direct.step(roll, true).running && position.running());

	ApePitch c;
	ApePitch::Sample s{.004f, .05f, 0.f, 0.f, 0.f, 0.f, 0.f, true};
	assert(c.step(s, false).running);
	auto r = c.step(s, false);
	assert(r.candidate > 0.f && r.output == 0.f);
	// Upper/lower signs, clipping relative to the running PID, and reset.
	s.error = .25f;
	for (int i = 0; i < 100; ++i) {
		r = c.step(s, true);
		assert(fabsf(r.output - s.pid) <= .080001f);
	}
	s.valid = false;
	s.pid = -.07f;
	r = c.step(s, true);
	assert(!r.running && r.output == s.pid);
	s.valid = true;
	assert(c.step(s, true).output == s.pid);
	s.acceleration = std::numeric_limits<float>::quiet_NaN();
	assert(!c.step(s, true).running);
	s.acceleration = 0.f;
	s.dt = .025f;
	assert(!c.step(s, true).running);

	// Small-angle sampled double integrator with 4 ms sample and ZOH.
	for (float initial : {-.08f, .08f}) {
		c.reset();
		float angle = initial;
		s = {.004f, -angle, 0.f, 0.f, 0.f, 0.f, 0.f, true};
		for (int i = 0; i < 500; ++i) {
			s.error = -angle;
			r = c.step(s, true);
			assert(r.running && std::isfinite(r.output));
			s.acceleration = 200.f * r.output;
			angle += s.dt * (s.rate + .5f * s.acceleration * s.dt);
			s.rate += s.dt * s.acceleration;
		}
		assert(fabsf(angle) < .005f);
	}

	// With no setpoint change the only difference here is the rate still
	// pending in the actuators. Use unequal time steps and a CA residual.
	for (float sign : {-1.f, 1.f}) {
		ApePitch classic, predictor;
		assert(classic.configure(153.f, 7, 200.f, true));
		assert(predictor.configure(153.f, 7, 200.f, true));
		ApePitch::Sample sample{.004f, 0.f, 0.f, 0.f, 0.f, sign * .02f, sign * .005f, true, 0.f, true};
		// Shadow holds the applied torque constant for this comparison.
		float horizon = 0.f;
		for (float dt : {.004f, .003f, .005f}) {
			sample.dt = dt;
			if (classic.running()) { horizon += dt; }
			sample.switched = false;
			const auto base = classic.step(sample, false);
			sample.switched = true;
			const auto adjusted = predictor.step(sample, false);
			const float expected = .68f * (6.f + .18f * 3.2f) / .18f * 153.f * .015f * horizon / 200.f;
			assert(fabsf(sign * (base.candidate - adjusted.candidate) - expected) < 1.e-6f);
			assert(adjusted.output == sample.pid);
		}
	}

	// Only the residual differs. Check that feedback reaches the observer.
	ApePitch other;
	c.reset();
	s = {.004f, 0.f, 0.f, 0.f, 0.f, .03f, 0.f, true};
	c.step(s, false);
	other.step(s, false);
	const auto a = c.step(s, false);
	s.unallocated = .02f;
	const auto b = other.step(s, false);
	assert(fabsf(a.candidate - b.candidate) > 1.e-6f);

	// The 0 setting must preserve the original one-sample feedback. Check
	// wraparound, residual pairing, and a missing sample in the time base.
	for (const int delay : {0, 1, 4, 7, 10, ApePitch::max_delay}) {
		assert(c.configure(153.f, delay));
		s = {.004f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, true};
		float time[40]{};
		for (int k = 0; k < 40; ++k) {
			s.pid = .0001f * k;
			s.unallocated = -.00001f * k;
			s.dt = k == 18 ? .008f : .004f;
			r = c.step(s, false);
			assert(r.running && r.output == s.pid);
			if (k == 0) {
				assert(std::isnan(r.age));
				continue;
			}
			time[k] = time[k-1] + s.dt;
			const int age = delay == 0 ? 1 : (k < delay ? k : delay);
			const int j = k - age;
			assert(fabsf(r.allocated - (.0001f * j + .00001f * (j + 1))) < 1.e-8f);
			assert(fabsf(r.age - (time[k] - time[j])) < 1.e-6f);
		}
		c.reset();
		assert(std::isnan(c.step(s, false).age));
		assert(fabsf(c.step(s, false).age - s.dt) < 1.e-7f);
	}

	assert(!c.configure(NAN, 7));
	assert(!c.configure(153.f, -1));
	assert(!c.configure(153.f, ApePitch::max_delay + 1));
	assert(!c.configure(153.f, 7, 0.f));

	// Only the observer coefficient changes. Feedback must not change the
	// initial PID handover, and should change the ensuing observer state.
	assert(c.configure(153.f, 0));
	assert(other.configure(200.f, 0));
	s = {.004f, 0.f, 0.f, 0.f, 0.f, .03f, 0.f, true};
	assert(c.step(s, false).output == other.step(s, false).output);
	assert(c.step(s, false).gamma < other.step(s, false).gamma);

	// Force a large innovation. The report must contain the value that
	// actually tripped the guard, even though internal state was reset.
	s.pid = 0.f;
	s.dt = .02f;
	s.rate = -1.9f;
	c.reset();
	c.step(s, true);
	s.rate = 1.9f;
	r = c.step(s, true);
	assert(!r.running && r.output == s.pid && r.reason == ApePitch::GAMMA && r.gamma > 500.f);
	assert(c.step(s, true).gamma == 0.f);

	// Tuned X500 input conditioning. The two controllers see different
	// measured acceleration but use the same substep estimate v + xi.
	assert(c.configure(153.f, 7, 200.f, true));
	assert(other.configure(153.f, 7, 200.f, true));
	s = {.004f, .01f, 0.f, 0.f, 0.f, 0.f, 0.f, true};
	for (int i = 0; i < 20; ++i) {
		s.acceleration = 1.f;
		auto first = c.step(s, true);
		s.acceleration = -1.f;
		auto second = other.step(s, true);
		assert(first.running && second.running && first.output == second.output);
		assert(first.gamma >= 126.f && first.gamma < 500.f);
		if (i == 1) { assert(first.output > 0.f); }
	}
	c.stop(.01f, ApePitch::HEIGHT);
	s.pid = -.02f;
	r = c.step(s, true);
	assert(r.output == s.pid && std::isnan(r.age) && r.gamma > 126.f);
	s.acceleration = NAN;
	assert(c.step(s, true).reason == ApePitch::INVALID);
	return 0;
}
