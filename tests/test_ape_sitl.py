"""SITL overlay regressions that run without a simulator or flight hardware."""
import os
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
    # Impact filtering runs after APE deactivation. Its delta is not an APE limit hit.
    f["touch_weight"] = zeros.copy()
    f["touch_reset"] = zeros.copy()
    f["touch_weight"][1] = f["touch_reset"][1] = 1
    f["pid"] = zeros.copy()
    f["pid"][1] = -.4
    filtered = metrics(f, "full", (0, 10_000_000))
    assert filtered["touch_samples"] == filtered["touch_reset_samples"] == 1
    assert filtered["ape_at_limit_pct"] == 0
    assert filtered["ape_minus_pid_max"] == pytest.approx(.03, abs=1e-6)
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
    assert src.read_text().count("_rate_control.resetIntegral(0);") == 1
    src.write_text(prepare.rate_overlay(original, pitch_only=True))
    prepare.upgrade_overlay(tmp_path)
    assert src.read_text() == prepare.rate_overlay(original)


def test_landing_overlay_scoped_idempotent_and_strict(tmp_path, monkeypatch):
    from px4.ape_sitl import prepare

    original = "\tbool range_dist_available = PX4_ISFINITE(_dist_to_bottom);\n"
    src = tmp_path / prepare.AUTO
    src.parent.mkdir(parents=True)
    src.write_text(original)
    monkeypatch.setattr(prepare, "git", lambda *args: prepare.REV)
    monkeypatch.setattr(prepare.subprocess, "check_output", lambda *args, **kw: original)
    with pytest.raises(ValueError, match="pinned"):
        prepare.install_landing(tmp_path)
    module = tmp_path / prepare.MODULE
    module.mkdir(parents=True)
    (module / "ApeAdapter.hpp").touch()
    prepare.install_landing(tmp_path)
    prepare.install_landing(tmp_path)
    patch = src.read_text()
    assert patch.count('getenv("LOOPSYM_LAND")') == 1
    assert "CONFIG_ARCH_BOARD_PX4_SITL" in patch
    assert "!range_dist_available" in patch
    src.write_text(patch + "// user edits")
    with pytest.raises(ValueError, match="Unrecognized"):
        prepare.install_landing(tmp_path)
    assert src.read_text().endswith("// user edits")
    with pytest.raises(ValueError, match="Unexpected"):
        prepare.landing_overlay(original + original)


def test_contact_recording_topics_ownership(monkeypatch, tmp_path):
    from px4.ape_sitl.contact import logging_topics

    monkeypatch.chdir(tmp_path)
    path = tmp_path / "build/px4_sitl_default/etc/logging/logger_topics.txt"
    path.parent.parent.mkdir(parents=True)
    with pytest.raises(RuntimeError):
        with logging_topics():
            assert "sensor_accel 0 0" in path.read_text()
            raise RuntimeError("aborted flight")
    assert not path.exists()
    path.write_text("existing config")
    with pytest.raises(FileExistsError):
        with logging_topics():
            pytest.fail("must not replace an existing logger file")
    assert path.read_text() == "existing config"


@pytest.mark.skipif(os.name == "nt", reason="Linux SITL symbolic links")
@pytest.mark.parametrize("gear,angle,count", [
    ("rails", 0, 2), ("toe", .008, 2), ("heel", -.008, 2),
    ("left", 0, 2), ("right", 0, 2), ("pads", 0, 4)])
def test_contact_model_separate_and_instrumented(tmp_path, gear, angle, count):
    import xml.etree.ElementTree as ET
    from px4.ape_sitl.contact import model

    src = tmp_path / "src"
    src.mkdir()
    (src / "model.config").touch()
    (src / "meshes").mkdir()
    (src / "materials").mkdir()
    collisions = "".join(f'<collision name="base_link_collision_{i}"><pose>0 {y} -.2195 0 0 0</pose>'
                         '<geometry><box><size>0.25 0.015 0.015</size></box></geometry></collision>'
                         for i, y in [(3, -.132), (4, .132)])
    original = f'<sdf><model><link name="base_link">{collisions}</link></model></sdf>'
    (src / "model.sdf").write_text(original)
    names = model(src, tmp_path / "overlay", gear)
    assert (src / "model.sdf").read_text() == original
    sdf = ET.parse(tmp_path / "overlay/x500_base/model.sdf")
    assert len(names) == count
    assert set(names) == {s.text for s in sdf.findall(".//sensor/contact/collision")}
    for node in sdf.findall(".//link/collision"):
        assert float(node.findtext("pose").split()[4]) == angle
        if gear in ("left", "right"):
            y, z = map(float, node.findtext("pose").split()[1:3])
            lower = (y > 0) == (gear == "left")
            assert z == pytest.approx(-.2205 if lower else -.2185)
        if gear == "pads":
            assert node.findtext("geometry/sphere/radius") == "0.0075"


def test_first_normal_load_and_body_frame():
    pytest.importorskip("numpy")
    pytest.importorskip("pyulog")
    from tools.analyze_ape_contact import first_contact

    def point(t, y, force):
        return dict(time_us=t, x=1, y=y, part="rail", body1="x500::rail", body2="ground_plane::link",
                    depth=.001, fz=force)

    rows = [point(200, 1, 50), point(105, 1, 0), point(90, -1, 40),
            point(120, 2.125, 3), point(120, 1.875, 1)]
    hit = first_contact(rows, 100, x=2, y=1, yaw=0)
    assert hit["contact_us"] == 120
    assert hit["front"] == hit["rear"] == 1
    assert hit["normal_N"] == 4
    assert hit["center_mm"] == pytest.approx(62.5)
    with pytest.raises(ValueError):
        first_contact(rows, 250, x=0, y=0, yaw=0)


def test_switch_metadata_is_opt_in_and_preserves_edits(tmp_path, monkeypatch):
    from px4.ape_sitl import prepare

    src = tmp_path / prepare.MODULE / "mc_rate_control_params.c"
    src.parent.mkdir(parents=True)
    original = "/* PX4 */\n"
    monkeypatch.setattr(prepare.subprocess, "check_output", lambda *args, **kw: original)
    src.write_text(original)
    prepare.install_mapping(tmp_path)
    prepare.install_mapping(tmp_path)
    code = src.read_text()
    assert code.count("PARAM_DEFINE_INT32(RC_MAP_APE_SW, 0);") == 1
    assert "RC_MAP_AUX1" not in code
    for i in range(1, 19):
        assert f"@value {i} Channel {i}\n" in code
    for i in range(1, 7):
        assert f"@value {18 + i} Joystick AUX {i}\n" in code
    src.write_text(code + "// local changes\n")
    with pytest.raises(ValueError, match="Unrecognized"):
        prepare.install_mapping(tmp_path)
    assert src.read_text().endswith("// local changes\n")


def test_switch_band_rms():
    np = pytest.importorskip("numpy")
    pytest.importorskip("pyulog")
    from px4.ape_sitl.verify_switch import torque_band_rms

    t = np.arange(0, 2_000_000, 4000)
    x = t * 2 * np.pi / 1e6
    torque = .1 + .02 * np.cos(6 * x) + .035 * np.sin(30 * x)
    assert torque_band_rms(t, torque) == pytest.approx(.02 / np.sqrt(2))
