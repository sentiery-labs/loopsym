"""Physical allocation, loop closure and portable PX4 controller smoke tests."""

from pathlib import Path
import random
import shutil
import subprocess

import pytest

from loopsym import Constant, Diagram, export_json, load_json, run
from loopsym.icaect import AXES, B, D, allocate, build as attitude, signals
from loopsym.motor_study import (HOVER, WEIGHT, build, first_crossing, motor_bank,
                                 motor_trace, transient_stats)
from loopsym.pitch import _put
from loopsym.webapi import _scope_paths


def allocated(u2, u3, u4, priority, ratio=2., minimum=0.):
    d = Diagram()
    inputs = [_put(d, Constant(v), 0, 60*i) for i, v in enumerate((u2, u3, u4))]
    _put(d, motor_bank(ratio, minimum, priority=priority), 180, 0, *inputs)
    run(d, .001, .001)
    return {name: y[0] for _, scope in _scope_paths(d) for name, y in zip(scope.labels, scope.data)}


def test_inverse_and_independent_clip():
    req = (1.7, -.5, .29)
    trace = allocated(*req, False)
    actual = [trace[f"motor_{i}_N"] for i in range(1, 5)]
    feasible = [min(2*HOVER, max(0., x)) for x in allocate(WEIGHT, *req)[:4]]
    assert actual == pytest.approx(feasible)
    a, b, c, d = actual
    assert trace["U2_real_N"] == pytest.approx(d-b)
    assert trace["U3_real_N"] == pytest.approx(a-c)
    assert trace["U4_real_Nm"] == pytest.approx(D/B*(-a+b-c+d))


@pytest.mark.parametrize("ratio,minimum", [(1., 0.), (1.5, .4), (2., 0.), (3., .12)])
def test_priority_preserves_collective_and_maximal_feasible_tilt(ratio, minimum):
    gen = random.Random(314)
    hi = ratio * HOVER
    for _ in range(9):
        u, v, w = gen.uniform(-7, 7), gen.uniform(-7, 7), gen.uniform(-.4, .4)
        trace = allocated(u, v, w, True, ratio, minimum)
        assert trace["total_N"] == pytest.approx(WEIGHT)
        assert all(minimum <= trace[f"motor_{i}_N"] <= hi for i in range(1, 5))
        x, y, z = trace["U2_real_N"], trace["U3_real_N"], trace["U4_real_Nm"]
        assert x*v == pytest.approx(y*u, abs=1.e-12)
        assert -1.e-10 <= x/u <= 1. + 1.e-10
        # A slightly larger demand must violate at least one pair-sum constraint.
        if x/u < 1. - 1.e-7:
            a, b = abs(u)*(x/u + 1.e-7), abs(v)*(x/u + 1.e-7)
            assert (max(a, b) > hi-minimum or 4*minimum+a+b > WEIGHT or
                    4*hi-a-b < WEIGHT)
        if abs(z-w) > 1.e-7:
            forces = allocate(WEIGHT, x, y, z + .01*(w-z))[:4]
            assert min(forces) < minimum or max(forces) > hi


def test_saturation_changes_plant_and_observer_uses_realized_input():
    ideal = attitude("All")
    clip = load_json(export_json(build()))
    priority = load_json(export_json(build(priority=True)))
    for model in (ideal, clip, priority):
        run(model, .15)
    data = motor_trace(clip)
    assert any(data["low_count"]) and any(data["high_count"])
    assert abs(signals(ideal)["angle_deg"][-1] - signals(clip)["angle_deg"][-1]) > .01
    assert signals(priority)["angle_deg"] == pytest.approx(signals(ideal)["angle_deg"], abs=1.e-7)
    for model in (clip, priority):
        for axis in AXES:
            # Before 3 s no external disturbance exists, even while motors saturate.
            assert max(map(abs, signals(model, axis)["estimate_rad_s2"])) < 1.e-8


def test_diagnostics_and_invalid_configuration():
    for kwargs in (dict(ratio=.9), dict(minimum=HOVER), dict(ratio=None, priority=True)):
        with pytest.raises(ValueError):
            motor_bank(**kwargs)
    t = [i/10 for i in range(91)]
    x = [16.]*80 + [0., 2., -4., 3., 0., 7.] + [0.]*5
    assert first_crossing(t, [x], 4.) == 8.2
    assert first_crossing(t, [x], 8.) is None
    rows = list(transient_stats("test", {"time_s": t, **{a.lower()+"_deg": x for a in AXES}}))
    assert all(r["peak_abs_deg"] == 4 and r["samples"] == 5 for r in rows)


@pytest.mark.skipif(not shutil.which("g++"), reason="Requires a C++14 compiler")
def test_sitl_pitch_core(tmp_path):
    root = Path(__file__).resolve().parents[1] / "px4" / "ape_sitl"
    exe = tmp_path / "test_pitch.exe"
    subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    str(root / "test_pitch.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
