"""Regression checks for the ICAECT 2021 diagram, including both jumps."""

import csv
import math

import pytest

from loopsym import export_json, load_json, run, save_json, run_simulation
from loopsym.__main__ import _load_bundled
from loopsym.icaect import (AXES, B, D, DT, _comparison_checks, allocate, baseline, build,
                           replay, signals, statistics)


@pytest.fixture(scope="module")
def pitch():
    d = load_json(_load_bundled("ape"))
    run(d)
    return signals(d)


def test_paper_conditions_and_estimator(pitch):
    assert len(pitch["time_s"]) == 12001
    assert pitch["angle_deg"][0] == pytest.approx(10)
    assert pitch["s"][0] == pytest.approx(-6*math.radians(10))
    # s_dot(0) = Ki*e(0) for the stationary, undisturbed initial state.
    assert pitch["sigma"][0] == pytest.approx(-(3.2*6 + .0001)*math.radians(10))
    assert pitch["xi_rad_s2"][2999:3001] == pytest.approx([0., 5.])
    assert pitch["xi_rad_s2"][8000] == pytest.approx(12.)
    assert pitch["estimate_rad_s2"][3000] == 0.
    assert pitch["gamma"][3000] == 0.
    assert pitch["gamma"][8000] == pytest.approx(25.276, abs=.001)
    assert pitch["gamma"][-1] == pytest.approx(57.896, abs=.001)
    assert all(a <= b for a, b in zip(pitch["gamma"], pitch["gamma"][1:]))
    check = _comparison_checks(pitch)
    assert check["max_xi_hat_diff_rad_s2"] < .0001
    assert check["max_gamma_diff"] < .0001
    metrics = statistics("APE", "Pitch", pitch)
    assert metrics[-1]["peak_abs_deg"] == pytest.approx(.1513, abs=.0002)
    assert metrics[1]["peak_abs_deg"] == pytest.approx(.0485, abs=.0002)


def test_coupled_startup_matches_ideal_cancellation():
    full = load_json(_load_bundled("ape3"))
    run(full, .15)
    for axis in AXES:
        ref = build(axis)
        run(ref, .15)
        coupled, single = signals(full, axis), signals(ref, axis)
        assert coupled["angle_deg"] == pytest.approx(single["angle_deg"], abs=5e-6)
        if axis == "Yaw":
            assert coupled["angle_deg"][0] == pytest.approx(15)
        else:
            assert max(abs(x-y) for x, y in zip(coupled["U_N"], single["U_N"])) > .001


def test_estimated_mode_has_no_acceleration_wire():
    graph = export_json(build(estimated=True))
    controller = next(b for b in graph["blocks"] if b["name"] == "Controller")
    assert controller["n_in"] == 4
    plant = next(b for b in graph["blocks"] if b["name"] == "Dynamics")
    assert not any(w["src"] == [plant["id"], 2] for w in graph["wires"])


@pytest.mark.parametrize("u2,u3,u4", [(.12, -.32, .1), (.4, .1, -.27), (0., 0., 0.)])
def test_allocation_reconstructs_eq2_and_finds_boundary(u2, u3, u4):
    f1, f2, f3, f4, lower = allocate(10., u2, u3, u4)
    assert f1 + f2 + f3 + f4 == pytest.approx(10.)
    assert f4-f2 == pytest.approx(u2)
    assert f1-f3 == pytest.approx(u3)
    assert D/B*(-f1+f2-f3+f4) == pytest.approx(u4)
    assert min(allocate(lower, u2, u3, u4)[:4]) == pytest.approx(0.)
    assert min(allocate(lower-.001, u2, u3, u4)[:4]) < 0.


def test_edit_mask_and_replay(tmp_path):
    original = export_json(build())
    ctrl = next(b for b in original["blocks"] if b["name"] == "Controller")
    sta = next(b for b in ctrl["inner"]["blocks"] if b["name"] == "Super-Twisting")
    sta["params"]["k1"] = 0.
    sta["params"]["k2"] = 0.
    d = load_json(original)
    save_json(d, tmp_path/"edited.json", t_end=.1)
    replay(tmp_path/"edited.json", tmp_path/"result")
    with (tmp_path/"result"/"trace.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 101
    assert float(rows[-1]["Pitch/0_angle_deg"]) > 9.99
    assert float(rows[-1]["time_s"]) == .1


@pytest.mark.parametrize("name", ["PID", "SMC", "STSMC"])
def test_local_baselines_close_loop(name):
    import json
    d = baseline(name)
    res = json.loads(run_simulation(export_json(d), .3, DT))
    assert not res["errors"]
    assert abs(res["signals"]["Pitch"][0][-1]) < 9.
    assert res["signals"]["Input"][0][0] < 0.
