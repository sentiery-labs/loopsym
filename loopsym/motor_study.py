"""ICAECT Eq. (2) with clipping and achieved-input feedback at every RK stage."""

import argparse
import hashlib
import json
import math
from pathlib import Path

from . import (Constant, Diagram, Inport, PyFunction, Saturation, Scope, Subsystem,
               load_json, render_html, run, save_json)
from .icaect import (AXES, B, D, DT, MASS, GRAVITY, RANGES, _outputs, _save_trace,
                     build as attitude, signals, statistics)
from .pitch import _put, _write_csv
from .webapi import _scope_paths

WEIGHT = MASS * GRAVITY
HOVER = WEIGHT/4


def motor_bank(ratio=2., minimum=0., *, priority=False):
    """Clip thrusts, optionally preserving collective and prioritizing tilt over yaw."""
    if not math.isfinite(minimum) or minimum < 0 or minimum >= HOVER:
        raise ValueError("Minimum thrust must be nonnegative and below hover.")
    if ratio is not None and (not math.isfinite(ratio) or ratio < 1.):
        raise ValueError("Maximum thrust must support level hover.")
    d = Diagram()
    inputs = [_put(d, Inport(i, name=name), 35, 70+i*85)
              for i, name in enumerate(("U2", "U3", "U4"))]
    total = _put(d, Constant("$collective_N", name="Collective"), 35, 340)
    km = _put(d, Constant("$moment_arm_m", name="d / b"), 35, 445)
    req = _put(d, PyFunction(
        "def inverse(u2, u3, u4, total, km):\n"
        "    a = (total - u4/km)/4\n"
        "    b = (total + u4/km)/4\n"
        "    return a+u3/2, b-u2/2, a-u3/2, b+u2/2", name="Eq 2 inverse"),
        240, 150, *inputs, total, km)
    params = {"collective_N": WEIGHT, "moment_arm_m": D/B, "min_N": minimum}
    if ratio is not None:
        params["max_N"] = ratio * HOVER
    demand = req
    if priority:
        if ratio is None:
            raise ValueError("Priority allocation needs a finite upper limit.")
        # The odd and even motor pair sums must fit both force bounds.
        # Scale tilt only if the two feasible intervals for yaw do not intersect.
        lo = _put(d, Constant("$min_N", name="Minimum"), 245, 340)
        hi = _put(d, Constant("$max_N", name="Maximum"), 245, 445)
        demand = _put(d, PyFunction(
            "def priority(u2, u3, u4, total, km, lo, hi):\n"
            "    down = total - 4*lo\n"
            "    up = 4*hi - total\n"
            "    span = max(abs(u2), abs(u3), 1e-15)\n"
            "    both = max(abs(u2)+abs(u3), 1e-15)\n"
            "    scale = min(1, (hi-lo)/span, down/both, up/both)\n"
            "    x = u2*scale\n"
            "    y = u3*scale\n"
            "    left = max(2*abs(x)-down, 2*abs(y)-up)\n"
            "    right = min(down-2*abs(y), up-2*abs(x))\n"
            "    z = max(left, min(right, u4/km))\n"
            "    a = (total - z)/4\n"
            "    b = (total + z)/4\n"
            "    return a+y/2, b-x/2, a-y/2, b+x/2", name="Tilt priority"),
            390, 260, *inputs, total, km, lo, hi)
    motors = []
    for i in range(4):
        if ratio is None:
            block = PyFunction("max(u0,u1)", n_in=2, name=f"Floor {i+1}")
            if i == 0:
                floor = _put(d, Constant("$min_N", name="Minimum"), 260, 475)
            sources = [req[i], floor]
        else:
            block = Saturation(lo="$min_N", hi="$max_N", name=f"Motor {i+1}")
            sources = [demand[i]]
        motors.append(_put(d, block, 620, 55+105*i, *sources))
    actual = _put(d, PyFunction(
        "def forward(f1, f2, f3, f4, km):\n"
        "    u2 = f4-f2\n"
        "    u3 = f1-f3\n"
        "    u4 = km*(-f1+f2-f3+f4)\n"
        "    total = f1+f2+f3+f4\n"
        "    return u2, u3, u4, total", name="Eq 2 forward"), 840, 150, *motors, km)
    _outputs(d, 1140, [("U2_real", actual[0]), ("U3_real", actual[1]), ("U4_real", actual[2])])
    _put(d, Scope(4, [f"request_{i+1}_N" for i in range(4)], name="Requested"),
         390, 595, *[req[i] for i in range(4)])
    _put(d, Scope(4, [f"motor_{i+1}_N" for i in range(4)], name="Achieved"),
         760, 575, *motors)
    _put(d, Scope(4, ["U2_real_N", "U3_real_N", "U4_real_Nm", "total_N"], name="Wrench"),
         1130, 395, *[actual[i] for i in range(4)])
    return Subsystem(d, params=params, name="Motors")


def build(ratio=2., *, minimum=0., priority=False, dt=DT):
    return attitude("All", dt=dt, motor_bank=motor_bank(ratio, minimum, priority=priority))


def motor_trace(d):
    data = {}
    for path, scope in _scope_paths(d):
        if path.startswith("Motors/"):
            data["time_s"] = scope.t
            data.update(zip(scope.labels, scope.data, strict=True))
    for i, axis in enumerate(AXES):
        s = signals(d, axis)
        data[axis.lower()+"_deg"] = s["angle_deg"]
        unit = "Nm" if axis == "Yaw" else "N"
        key = f"U{i+2}"
        data[key+"_req_"+unit] = s["U_"+unit]
        data[key+"_err_"+unit] = [a-b for a, b in zip(s["U_"+unit], data[key+"_real_"+unit])]
    lower, upper = [], []
    params = next(b.mask for b in d.blocks if b.name == "Motors")
    for sample in zip(*(data[f"request_{j}_N"] for j in range(1, 5)), strict=True):
        lower.append(sum(f < params["min_N"] - 1e-12 for f in sample))
        upper.append(sum(f > params.get("max_N", math.inf) + 1e-12 for f in sample))
    data.update(low_count=lower, high_count=upper)
    return data


def window_stats(case, data):
    dt = data["time_s"][1]
    for start, end in RANGES:
        sub = slice(round(start/dt), round(end/dt))
        lows, highs = data["low_count"][sub], data["high_count"][sub]
        total = data["total_N"][sub]
        yield {"case": case, "start_s": start, "stop_exclusive_s": end, "samples": len(lows),
               "infeasible_pct": 100*sum(bool(a or b) for a, b in zip(lows, highs))/len(lows),
               "lower_pct": 100*sum(map(bool, lows))/len(lows),
               "upper_pct": 100*sum(map(bool, highs))/len(highs),
               "min_total_N": min(total), "max_total_N": max(total),
               "max_roll_residual_N": max(map(abs, data["U2_err_N"][sub])),
               "max_pitch_residual_N": max(map(abs, data["U3_err_N"][sub])),
               "max_yaw_residual_Nm": max(map(abs, data["U4_err_Nm"][sub]))}


def first_crossing(t, channels, limit):
    """First stored point beyond the diagnostic threshold after the 8 s step."""
    return next((s for s, *x in zip(t, *channels, strict=True)
                 if s >= 8. and max(map(abs, x)) >= limit), None)


def transient_stats(case, data):
    """Compare the first 500 ms after the strong disturbance, before large excursions."""
    dt = data["time_s"][1]
    for axis in AXES:
        part = data[axis.lower()+"_deg"][round(8/dt):round(8.5/dt)]
        yield {"case": case, "axis": axis, "start_s": 8., "stop_exclusive_s": 8.5,
               "samples": len(part), "peak_abs_deg": max(map(abs, part)),
               "rmse_deg": math.sqrt(math.fsum(x*x for x in part)/len(part))}


def study(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    rows, windows, checks, transients = [], [], [], []
    cases = [("ideal", None, False, DT), ("clip", 2., False, DT),
             ("priority", 2., True, DT), ("floor", None, False, DT),
             ("clip_1p5", 1.5, False, DT), ("clip_3", 3., False, DT),
             ("clip_half_dt", 2., False, DT/2), ("priority_half_dt", 2., True, DT/2)]
    for case, ratio, priority, dt in cases:
        ideal = case == "ideal"
        model = out / f"{case}.json"
        save_json(attitude("All", dt=dt) if ideal else
                  build(ratio, priority=priority, dt=dt), model)
        d = load_json(model)
        run(d)
        axes = {axis: signals(d, axis) for axis in AXES}
        for axis, trace in axes.items():
            rows.extend(statistics(case, axis, trace))
        if ideal:
            data = {"time_s": axes["Roll"]["time_s"]}
            for axis in AXES:
                data[axis.lower()+"_deg"] = axes[axis]["angle_deg"]
        else:
            data = motor_trace(d)
            windows.extend(window_stats(case, data))
        if case in ("clip", "priority"):
            render_html(d, out / f"{case}.html", title=f"APE-DSC | {case}",
                        local_server=False, embed_scopes=True, save_name=f"my_{case}.json")
        _save_trace(out / f"{case}.csv", data)
        transients.extend(transient_stats(case, data))
        tilt = [data["roll_deg"], data["pitch_deg"]]
        check = {"case": case, "dt_s": dt, "max_to_hover": ratio,
                 "first_infeasible_s": None if ideal else next(
                     (s for s, a, b in zip(data["time_s"], data["low_count"], data["high_count"])
                      if s >= 8 and (a or b)), None),
                 "tilt_1deg_s": first_crossing(data["time_s"], tilt, 1),
                 "tilt_15deg_s": first_crossing(data["time_s"], tilt, 15),
                 "yaw_15deg_s": first_crossing(data["time_s"], [data["yaw_deg"]], 15),
                 "sha256": hashlib.sha256(model.read_bytes()).hexdigest()}
        checks.append(check)
        print(case, check["tilt_15deg_s"], check["yaw_15deg_s"], flush=True)
    _write_csv(out / "summary.csv", rows)
    _write_csv(out / "checks.csv", checks)
    _write_csv(out / "transients.csv", transients)
    _write_csv(out / "windows.csv", windows)
    (out / "manifest.json").write_text(json.dumps({
        "solver": "rk4", "collective_N": WEIGHT, "hover_per_rotor_N": HOVER,
        "lower_N_except_ideal": 0, "cases": checks,
        "description": "Thresholds after 8 s. Unwrapped angles beyond small tilt are diagnostic only."
    }, indent=2) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="New output directory")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args(argv)
    if args.out and args.out.exists():
        parser.error(f"Choose a new output directory. {args.out} already exists.")
    out = args.out or Path("results/motors")
    n = 1
    while out.exists():
        n += 1
        out = Path(f"results/motors-{n:02}")
    study(out)
    if args.plot:
        from .motor_plot import plot
        plot(out)
    print(out.resolve())


if __name__ == "__main__":
    main()
