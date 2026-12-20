"""Compile generated loops, compare archived Loopsym traces, optionally link PX4 control libraries."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

from loopsym import load_json, run
from loopsym.ape_codegen import generate
from loopsym.icaect import _save_trace, signals
from loopsym.pitch import _write_csv

ROOT = Path(__file__).resolve().parents[1]
SITL = ROOT / "px4" / "ape_sitl"
AXES = ("roll_deg", "pitch_deg", "yaw_deg")
WINDOWS = ((0, 3000), (3000, 8000), (8000, 8500), (8000, 12000), (0, 12001))


def read(path):
    with path.open(encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        values = {key: [] for key in reader.fieldnames}
        for row in reader:
            for key, column in values.items():
                value = float(row[key])
                if not math.isfinite(value):
                    raise ValueError(f"Non-finite sample in {path} at {reader.line_num}")
                column.append(value)
    if values["time_s"] != [i * .001 for i in range(12001)]:
        raise ValueError(f"Expected the original 1 ms grid from 0 to 12 s in {path}")
    return values


def isolation(model):
    """Leave the exact pitch subsystem in place and zero the other two initial angles and inputs."""
    doc = json.loads(model.read_text(encoding="utf-8"))
    for axis in doc["blocks"]:
        if axis["name"] in ("Roll", "Yaw"):
            for block in axis["inner"]["blocks"]:
                if block["name"] == "Dynamics":
                    block["params"]["theta0_rad"] = 0.
                if block["name"] == "Disturbance":
                    for source in block["inner"]["blocks"]:
                        if source["type"] == "Step":
                            source["params"]["height"] = 0.
    return json.dumps(doc, ensure_ascii=False, indent=1) + "\n"


def metrics(case, mode, ref, out):
    for channel in AXES:
        if channel not in ref:
            continue
        for first, end in WINDOWS:
            a = ref[channel][first:end]
            b = out[channel][first:end]
            err = [x-y for x, y in zip(b, a, strict=True)]
            rms = lambda v: math.sqrt(math.fsum(z*z for z in v)/len(v))
            yield dict(case=case, mode=mode, axis=channel, start_s=first*.001,
                       last_sample_s=(end-1)*.001, samples=len(a),
                       ref_peak_deg=max(map(abs, a)), peak_deg=max(map(abs, b)),
                       ref_rmse_deg=rms(a), rmse_deg=rms(b),
                       max_abs_diff_deg=max(map(abs, err)), rms_diff_deg=rms(err))


def diagnostics(case, mode, trace):
    def first(keys):
        return next((i/1000 for i in range(8000, 12001)
                     if any(abs(trace[k][i]) >= 15 for k in keys)), None)
    active = trace.get("active")
    return dict(case=case, mode=mode, tilt15_after_8_s=first(AXES[:2]),
                yaw15_after_8_s=first(AXES[2:]), max_yaw_3_to_8_deg=max(map(abs, trace["yaw_deg"][3000:8000])),
                running_pct=100*sum(active[:-1])/12000 if active else None,
                max_blend_delta=max(abs(a-b) for a, b in zip(trace["pid"], trace["sent"])) if active else None)


def build(cxx, folder, px4=None):
    args = [cxx, "-std=c++14", "-O2", "-ffp-contract=off", "-Wall", "-Wextra"]
    exe = folder / ("px4_lib.exe" if px4 else "closed_loop.exe")
    if px4:
        lib = px4 / "src/lib"
        att = px4 / "src/modules/mc_att_control/AttitudeControl"
        rate = lib / "rate_control"
        args += ["-I" + str(p) for p in (SITL/"bench", att, rate, lib, lib/"matrix")]
        args += [folder/"host.cpp", att/"AttitudeControl.cpp", rate/"rate_control.cpp"]
    else:
        args += ["-Werror", folder/"closed_loop.cpp"]
    subprocess.run([*args, "-o", exe], check=True)
    return exe


def replay_models(models, refs):
    """Build fresh Loopsym reference traces from the checked-in JSON snapshots."""
    (refs / "icaect").mkdir(parents=True)
    (refs / "motors").mkdir()
    for case in ("pitch_APE", "ideal", "clip", "priority"):
        folder = refs / ("icaect" if case == "pitch_APE" else "motors")
        model = folder / (case + ".json")
        shutil.copyfile(models / model.name, model)
        d = load_json(model)
        run(d)
        pitch = signals(d)
        trace = {"time_s": pitch["time_s"]}
        if case == "pitch_APE":
            trace["angle_deg"] = pitch["angle_deg"]
        else:
            for axis in ("Roll", "Pitch", "Yaw"):
                trace[axis.lower()+"_deg"] = signals(d, axis)["angle_deg"]
        _save_trace(folder / (case + ".csv"), trace)
        print(f"Replayed {case}", flush=True)


def compare(out, refs, px4, cxx, models=None):
    out.mkdir(parents=True, exist_ok=False)
    if models:
        refs = out / "refs"
        replay_models(models, refs)
    rows, checks, files = [], [], {}
    for case in ("ideal", "clip", "priority", "isolated"):
        folder = out / case
        folder.mkdir()
        if case == "isolated":
            (folder / "model.json").write_text(isolation(refs/"motors/ideal.json"), encoding="utf-8", newline="\n")
            reference = read(refs / "icaect/pitch_APE.csv")
            reference["pitch_deg"] = reference["angle_deg"]
        else:
            shutil.copyfile(refs / f"motors/{case}.json", folder / "model.json")
            reference = read(refs / f"motors/{case}.csv")
        diagram = load_json(folder / "model.json")
        header, cpp = generate(diagram)
        if header != (SITL / "GeneratedApe.hpp").read_text(encoding="utf-8"):
            raise ValueError("Generated controller differs from the PX4 header. Regenerate the adapter header first.")
        (folder / "GeneratedApe.hpp").write_text(header, encoding="utf-8", newline="\n")
        (folder / "closed_loop.cpp").write_text(cpp, encoding="utf-8", newline="\n")
        exe = build(cxx, folder)
        runs = [("double", [exe]), ("float", [exe, "float"])]
        if px4 and case != "ideal":
            (folder / "host.cpp").write_text(generate(diagram, bench=True)[1], encoding="utf-8", newline="\n")
            host = build(cxx, folder, px4)
            runs += [(f"{mode}_{stride}ms", [host, mode, str(stride)])
                     for mode in ("pid", "pitch") for stride in (1, 4)]
        for name, command in runs:
            target = folder / (name + ".csv")
            with target.open("wb") as file:
                subprocess.run(command, stdout=file, check=True)
            trace = read(target)
            rows.extend(metrics(case, name, reference, trace))
            checks.append(diagnostics(case, name, trace))
            if "pid" in trace:
                limit = 0. if name.startswith("pid") else .080001
                if checks[-1]["max_blend_delta"] > limit:
                    raise RuntimeError("Unexpected PX4 torque override")
            if case == "isolated" and any(max(map(abs, trace[key])) > 1e-6 for key in ("roll_deg", "yaw_deg")):
                raise RuntimeError("Expected an isolated pitch experiment")
        for f in folder.iterdir():
            if f.suffix in (".json", ".hpp", ".cpp", ".csv"):
                files[f.relative_to(out).as_posix()] = hashlib.sha256(f.read_bytes()).hexdigest()
        print(f"{case} complete", flush=True)
    _write_csv(out / "comparison.csv", rows)
    _write_csv(out / "diagnostics.csv", checks)
    manifest = dict(compiler=subprocess.check_output([cxx, "--version"], text=True).splitlines()[0],
                    flags="-std=c++14 -O2 -ffp-contract=off", px4_host_only=bool(px4), sha256=files)
    if px4:
        paths = ["src/lib/rate_control/rate_control.cpp",
                 "src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp"]
        manifest["px4_sources"] = {p: hashlib.sha256((px4/p).read_bytes()).hexdigest() for p in paths}
    (out/"manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return refs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"results/ape-cpp")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--refs", type=Path, default=ROOT/"results")
    source.add_argument("--models", type=Path, help="Replay the four reference JSON files first")
    parser.add_argument("--px4", type=Path, help="Local PX4 v1.16.0 tree for native library comparison")
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    if args.out.exists():
        parser.error("Choose a new output directory")
    if args.plot and not args.px4:
        parser.error("The comparison plot requires --px4")
    refs = compare(args.out.resolve(), args.refs, args.px4, args.cxx, args.models)
    if args.plot:
        from tools.plot_ape_cpp import plot
        plot(args.out, refs)


if __name__ == "__main__":
    main()
