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
             gate=zeros, tuned=zeros, gamma=zeros, xi=zeros, reason=reason, age=zeros + .028)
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
