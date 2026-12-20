"""SITL overlay regressions that run without a simulator or flight hardware."""
import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.mark.skipif(not shutil.which("g++"), reason="Requires C++14")
def test_pitch_feedback(tmp_path):
    src = Path(__file__).resolve().parents[1] / "px4" / "ape_sitl" / "test_pitch.cpp"
    binary = tmp_path / "pitch.exe"
    subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


def test_hover_peak_and_state_resets():
    np = pytest.importorskip("numpy")
    pytest.importorskip("pyulog")
    from tools.analyze_ape_sitl import metrics

    t = np.arange(0, 10_000_000, 4000)
    u = .03 * np.sin(2 * np.pi * 7.8 * t * 1e-6)
    zeros = np.zeros(len(t))
    reason = zeros.copy()
    reason[:7] = [1, 2, 3, 4, 5, 6, 7]
    f = dict(t=t, rt=t, tt=t, mt=t, it=t, dt_=t, theta=zeros, err=zeros, rate=zeros,
             torque=u, integral=zeros, motors=np.full((4, len(t)), .5), pid=zeros, sent=u,
             running=reason == 0, scale=zeros + 153, delay=zeros + 7, conversion=zeros + 200,
             gate=zeros, tuned=zeros, gamma=zeros, xi=zeros, reason=reason, age=zeros + .028,
             reset_i=zeros, reset_requested=zeros)
    row = metrics(f, "hover", (0, 10_000_000))
    assert row["peak_hz"] == pytest.approx(7.8)
    assert row["peak_5_20"] == pytest.approx(.03)
    assert row["command_age_ms"] == pytest.approx(28.)
    assert row["gamma_resets"] == 1
    assert row["state_resets"] == 3
    assert row["invalid_samples"] == 2
    assert row["ape_at_limit_pct"] == 0
    f["motors"][3, -1] = .99
    assert metrics(f, "full", (0, 10_000_000))["motor_sat_pct"] == pytest.approx(.04)


def test_landing_peak_timing_and_missing_debug_sample():
    np = pytest.importorskip("numpy")
    pytest.importorskip("pyulog")
    from tools.analyze_ape_sitl import landing_peak

    t = np.arange(0, 24000, 4000, dtype=np.uint64)
    torque = np.array([.8, .01, .02, -.37, .08, .03])
    status = np.array([0, 0, 0, 0, 1, 1])
    f = dict(tt=t, torque=torque, rt=t, acc=np.arange(len(t)), dt_=t, pid=torque,
             running=np.array([1, 1, 0, 0, 0, 0]), flying=1 - status,
             detected=dict(timestamp=t, ground_contact=np.array([0, 0, 1, 1, 1, 1]),
                           maybe_landed=status, landed=np.zeros(len(t))))
    row = landing_peak(f, (4000, 24000))
    assert row["peak_torque_signed"] == row["peak_pid"] == -.37
    assert row["peak_flying"] == 1 and row["peak_ape_running"] == 0
    assert row["since_active_ms"] == 8
    assert row["ground_contact_after_peak_ms"] == -4
    assert row["maybe_landed_after_peak_ms"] == 4
    assert "landed_after_peak_ms" not in row
    f["dt_"] = np.delete(t, 3)
    assert "peak_pid" not in landing_peak(f, (4000, 24000))


def test_hook_upgrade_accepts_only_legacy_overlay(tmp_path, monkeypatch):
    from px4.ape_sitl import prepare

    src = tmp_path / prepare.MODULE / "MulticopterRateControl.cpp"
    src.parent.mkdir(parents=True)
    original = ("\t_controller_status_pub.advertise();\n"
                "\t\t\t\t_rate_control.update(rates, _rates_setpoint, angular_accel, dt, _maybe_landed || _landed);\n")
    monkeypatch.setattr(prepare, "git", lambda *args: prepare.REV)
    monkeypatch.setattr(prepare.subprocess, "check_output", lambda *args, **kw: original)
    previous = prepare.rate_overlay(original, legacy=True)
    src.write_text(previous + "// unrelated local edit\n")
    with pytest.raises(ValueError, match="Unrecognized"):
        prepare.upgrade_overlay(tmp_path)
    assert src.read_text().endswith("// unrelated local edit\n")
    src.write_text(previous)
    prepare.upgrade_overlay(tmp_path)
    prepare.upgrade_overlay(tmp_path)
    assert src.read_text() == prepare.rate_overlay(original)
    assert src.read_text().count("_rate_control.resetIntegral(1);") == 1
