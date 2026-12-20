#include "ApePitch.hpp"
#include <cassert>
#include <initializer_list>
#include <limits>

int main()
{
	using loopsym::ApePitch;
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
	return 0;
}
