"""Model-to-C++ regression, including edited masks and both disturbance edges."""

import csv
import json
from pathlib import Path
import shutil
import subprocess
import tarfile

import pytest

from loopsym import export_json, load_json, run
from loopsym.ape_codegen import export, generate, sitl_package
from loopsym.motor_study import build, motor_trace
from loopsym.icaect import build as attitude

SITL = Path(__file__).resolve().parents[1] / "px4" / "ape_sitl"


def block(doc, name):
    return next(b for b in doc["blocks"] if b["name"] == name)


def test_research_snapshots_match_reference_builders():
    models = SITL.parents[1] / "research" / "ape"
    for name, model in (("pitch_APE", attitude()), ("ideal", attitude("All")),
                        ("clip", build()), ("priority", build(priority=True))):
        saved = json.loads((models / f"{name}.json").read_text(encoding="utf-8"))
        assert saved == export_json(model), name


def test_controller_independent_of_allocation():
    header = (SITL / "GeneratedApe.hpp").read_text(encoding="utf-8")
    for d in (attitude("All"), build(), build(priority=True)):
        assert generate(d)[0] == header
    assert "motor" not in header and "std::cout" not in header


def test_unsupported_code_and_off_grid_steps_are_rejected():
    doc = export_json(build())
    pitch = block(doc, "Pitch")["inner"]
    step = block(block(pitch, "Disturbance")["inner"], "First change")["params"]
    step["t_on"] = .12345
    with pytest.raises(ValueError, match="grid-aligned"):
        generate(load_json(doc))
    step["t_on"] = .123
    block(block(pitch, "APE")["inner"], "Square")["params"]["expr"] = "u0**2"
    with pytest.raises(ValueError, match="Unsupported"):
        generate(load_json(doc))


@pytest.mark.skipif(not shutil.which("g++"), reason="Requires C++14")
@pytest.mark.parametrize("priority", [False, True])
def test_edited_block_diagram_reaches_cpp_and_sitl(tmp_path, priority):
    doc = export_json(build(priority=priority))
    doc["simulation"]["t_end"] = .14
    for axis in ["Roll", "Pitch", "Yaw"]:
        d = block(doc, axis)["inner"]
        disturbance = block(d, "Disturbance")["inner"]
        block(disturbance, "First change")["params"]["t_on"] = .03
        block(disturbance, "Second change")["params"]["t_on"] = .08
    ctrl = block(block(doc, "Pitch")["inner"], "Controller")["inner"]
    block(ctrl, "Super-Twisting")["params"]["k1"] = 70.
    src, dst = tmp_path/"input.json", tmp_path/"output"
    src.write_text(json.dumps(doc), encoding="utf-8")
    export(src, dst)
    header = (dst / "GeneratedApe.hpp").read_bytes()
    assert header.count(b"T(70.0)") == 1
    assert header != (SITL / "GeneratedApe.hpp").read_bytes()
    sitl_package(dst, SITL)
    with tarfile.open(dst / "ape-sitl.tar.gz") as archive:
        assert archive.extractfile("ape-sitl/GeneratedApe.hpp").read() == header
        assert archive.extractfile("ape-sitl/qgc-ape-switch.patch").read() == (SITL / "qgc-ape-switch.patch").read_bytes()
        assert archive.extractfile("ape-sitl/contact.py").read() == (SITL / "contact.py").read_bytes()
        assert archive.extractfile("ape-sitl/verify_switch.py").read() == (SITL / "verify_switch.py").read_bytes()
    diagram = load_json(src)
    run(diagram)
    expected = motor_trace(diagram)
    subprocess.run(["g++", "-std=c++14", "-ffp-contract=off", "-Wall", "-Wextra",
                    "-Werror", "closed_loop.cpp", "-o", "verify.exe"], cwd=dst, check=True)
    for mode, tol in [([], 1.e-9), (["float"], 3.e-4)]:
        data = subprocess.check_output([str(dst/"verify.exe"), *mode], text=True)
        rows = list(csv.DictReader(data.splitlines()))
        assert len(rows) == len(expected["time_s"]) == 141
        for name in ("time_s", "roll_deg", "pitch_deg", "yaw_deg", "motor_1_N",
                     "motor_2_N", "motor_3_N", "motor_4_N", "U4_real_Nm"):
            assert [float(r[name]) for r in rows] == pytest.approx(expected[name], abs=tol)
