"""ICAECT 2021 APE-DSC attitude experiment, DOI 10.1109/ICAECT49130.2021.9392412.

All dynamics are Loopsym blocks. The only time-dependent inputs are two Step
gates and the cosines from (34)-(35). Time and angles inside the loop use SI.
"""

import argparse
from bisect import bisect_left
import csv
import hashlib
import json
import math
import platform
from pathlib import Path

from . import (Constant, Diagram, Gain, Inport, Integrator, Outport, PyFunction,
               Scope, Step, Subsystem, Sum, __version__, load_json, render_html,
               run, save_json)
from .pitch import _put, _write_csv
from .webapi import _scope_paths

DT = .001
END = 12.
AXES = ("Roll", "Pitch", "Yaw")
IXX, IYY, IZZ, ARM = .0119, .0119, .0223, .23
MASS, GRAVITY, B, D = 1.12, 9.81, 7.73213e-6, 1.27513e-7
H = {"Roll": ARM/IXX, "Pitch": ARM/IYY, "Yaw": 1/IZZ}
RANGES = ((0, 3), (3, 8), (8, 12))


def _inputs(d, names, x=35, y=50, spacing=85):
    return [_put(d, Inport(i, name=name), x, y+i*spacing) for i, name in enumerate(names)]


def _outputs(d, x, pairs, y=60, spacing=85):
    for i, (name, src) in enumerate(pairs):
        _put(d, Outport(i, name=name), x, y+i*spacing, src)


def _disturbance(yaw):
    # Analytic time t at every RK stage. Step gates preserve the left limit at
    # the end of the preceding interval, including off-grid switches.
    d = Diagram()
    a = _put(d, Step(3., name="First change"), 65, 65)
    b = _put(d, Step(8., name="Second change"), 65, 210)
    medium = "5 + 2*cos(pi*t/3)" if yaw else "3 + 2*cos(2*pi*t/3)"
    strong = "7 + 5*cos(4*pi*t/5)" if yaw else "7 + 5*cos(3*pi*t/4)"
    profile = _put(d, PyFunction("def profile(t, a, b):\n"
                                 f"    return (a-b)*({medium}) + b*({strong})",
                                 name="Eqs 34, 35"), 245, 130, a, b)
    _outputs(d, 500, [("xi", profile)], y=145)
    return Subsystem(d, name="Disturbance")


def _ape(yaw):
    """Eq. (13). The observer never receives the imposed perturbation."""
    d = Diagram()
    q, nominal = _inputs(d, ["rate", "g+hU"], y=75, spacing=325)
    estimate = _put(d, Integrator(name="Rate estimate"), 760, 380)
    err = _put(d, Sum("+-", name="Innovation"), 180, 65, q, estimate)
    dx = _put(d, Gain("$alpha", name="Estimator gain"), 330, 60, err)
    xi = _put(d, Integrator(name="Xi estimate"), 530, 60, dx)
    sq = _put(d, PyFunction("u0*u0", name="Square"), 285, 200, err)
    adapt = _put(d, Gain("$beta", name="Adaptation"), 460, 200, sq)
    gamma = _put(d, Integrator(name="Gamma"), 605, 200, adapt)
    correction = _put(d, PyFunction("u0*u1", n_in=2, name="Correction"), 410, 300, err, gamma)
    update = _put(d, Sum("+++", name="Rate model"), 630, 370, nominal, xi, correction)
    d.connect(update, estimate)
    _outputs(d, 920, [("xi_hat", xi), ("d_xi_hat", dx), ("Gamma", gamma)])
    return Subsystem(d, params={"alpha": 2800. if yaw else 4000., "beta": 1e5}, name="APE")


def _twisting(k1, k2):
    """Positive terms in (25), since the paper uses e = desired - actual."""
    d = Diagram()
    sigma, = _inputs(d, ["sigma"], y=138)
    split = _put(d, PyFunction(
        "def switching(sigma):\n"
        "    sign = (sigma > 0) - (sigma < 0)\n"
        "    root = sqrt(abs(sigma))*sign\n"
        "    return root, sign", name="Switching"), 175, 125, sigma)
    root = _put(d, Gain("$k1", name="Root gain"), 535, 65, split[0])
    z = _put(d, Integrator(name="Sign integral"), 410, 210, split[1])
    integral = _put(d, Gain("$k2", name="Integral gain"), 535, 210, z)
    total = _put(d, Sum("++", name="STA"), 710, 140, root, integral)
    _outputs(d, 840, [("STA", total)], y=150)
    return Subsystem(d, params={"k1": k1, "k2": k2},
                     name="Super-Twisting")


def _dsc(yaw, estimated):
    """Eqs. (18)-(25) with zero reference, h constant and v = g + hU.

    Integrating v avoids differentiating the coupled drift g. This is the
    change of variables dv/dt = dg/dt + h*dU/dt in Eq. (33).
    """
    d = Diagram()
    inputs = _inputs(d, ["angle", "rate", "xi_hat", "d_xi_hat"] + ([] if estimated else ["accel"]))
    angle, rate, xi, dxi = inputs[:4]
    v = _put(d, Integrator(name="Virtual input v"), 1010, 335)
    error = _put(d, Gain(-1., name="Error"), 165, 40, angle)
    ei = _put(d, Integrator(name="Error integral"), 315, 40, error)
    acc = (_put(d, Sum("++", name="Estimated accel"), 175, 370, v, xi)
           if estimated else inputs[4])
    gains = [_put(d, Constant("$"+k, name=k), 310, 190+i*92)
             for i, k in enumerate(("Kp", "Ki", "Kd", "Lambda"))]
    surface = _put(d, PyFunction(
        "def manifold(e, ie, q, acc, kp, ki, kd, lam):\n"
        "    s = kp*e + ki*ie - kd*q\n"
        "    sigma = -kp*q + ki*e - kd*acc + lam*s\n"
        "    return s, sigma", name="PID sliding surface"),
        475, 45, error, ei, rate, acc, *gains)
    twist = _put(d, _twisting(55. if yaw else 60., 6. if yaw else 5.), 760, 125, surface[1])
    dv = _put(d, PyFunction(
        "def dynamic(e, q, v, xi, dxi, sta, kp, ki, kd, lam):\n"
        "    a = -(kp + kd*lam)*(v + xi)\n"
        "    b = -(ki + kp*lam)*q + lam*ki*e\n"
        "    return -dxi + (a + b + sta)/kd", name="Dynamic law"),
        725, 275, error, rate, v, xi, dxi, twist, *gains)
    d.connect(dv, v)
    _outputs(d, 1180, [("v", v), ("s", surface[0]), ("sigma", surface[1])], y=140, spacing=110)
    return Subsystem(d, params={"Kp": 5. if yaw else 6., "Ki": .0001, "Kd": .18,
                                "Lambda": 3. if yaw else 3.2}, name="Controller")


def _plant(axis, *, motors=False):
    """Eqs. (4)-(6) and the inverse transformation U = (v - g)/h."""
    d = Diagram()
    v, g, xi = _inputs(d, ["v", "drift", "xi"], spacing=120)
    h = _put(d, Constant("$h", name="Input coefficient"), 185, 195)
    u = _put(d, PyFunction("def invert(v, g, h):\n    return (v-g)/h",
                           name="Physical input"), 320, 55, v, g, h)
    applied = _put(d, Inport(3, name="applied"), 35, 415) if motors else u
    nominal = _put(d, PyFunction("def model(g, h, u):\n    return g+h*u",
                                 name="Nominal accel"), 570, 125, g, h, applied)
    acc = _put(d, Sum("++", name="Acceleration"), 635, 275, nominal, xi)
    rate = _put(d, Integrator(name="Rate"), 790, 275, acc)
    angle = _put(d, Integrator("$theta0_rad", name="Angle"), 915, 275, rate)
    _outputs(d, 1075, [("angle", angle), ("rate", rate), ("accel", acc),
                       ("g+hU", nominal), ("U", u)], y=45, spacing=95)
    return Subsystem(d, params={"h": H[axis], "theta0_rad": math.radians(15 if axis == "Yaw" else 10)},
                     name="Dynamics")


def _axis(axis, coupled, estimated, *, motors=False):
    d = Diagram()
    yaw = axis == "Yaw"
    drift = _put(d, Inport(0, name="drift") if coupled else Constant(0., name="Drift"), 55, 50)
    xi = _put(d, _disturbance(yaw), 285, 40)
    ctrl = _put(d, _dsc(yaw, estimated), 275, 205)
    plant = _put(d, _plant(axis, motors=motors), 580, 185, ctrl[0], drift, xi)
    if motors:
        applied = _put(d, Inport(1, name="applied"), 520, 45)
        d.connect(applied, plant[3])
        _put(d, Outport(1, name="request"), 1015, 520, plant[4])
    ape = _put(d, _ape(yaw), 35, 245, plant[1], plant[3])
    for i, src in enumerate([plant[0], plant[1], ape[0], ape[1]] + ([] if estimated else [plant[2]])):
        d.connect(src, ctrl[i])
    deg = _put(d, Gain(180/math.pi, name="Degrees"), 820, 90, plant[0])
    units = "Nm" if yaw else "N"
    _put(d, Scope(1, ["angle_deg"], name=axis), 1000, 85, deg)
    _put(d, Scope(2, ["xi_rad_s2", "estimate_rad_s2"], name="Estimate"), 70, 445, xi, ape[0])
    _put(d, Scope(1, ["gamma"], name="Adaptation"), 260, 450, ape[2])
    _put(d, Scope(2, ["s", "sigma"], name="Surface"), 455, 440, ctrl[1], ctrl[2])
    _put(d, Scope(1, ["U_"+units], name="Input"), 690, 445, plant[4])
    _put(d, Scope(1, ["rate_rad_s"], name="Rate"), 1000, 265, plant[1])
    if coupled:
        _put(d, Outport(0, name="rate"), 1015, 435, plant[1])
    return d


def build(axis="Pitch", *, estimated=False, dt=DT, motor_bank=None):
    """Single isolated axis, or the coupled attitude subsystem with Omega_r = 0."""
    if axis == "All":
        d = Diagram()
        axes = [_put(d, Subsystem(_axis(name, True, estimated, motors=motor_bank is not None),
                                  name=name), 190, 55+140*i)
                for i, name in enumerate(AXES)]
        drift = _put(d, PyFunction(
            "def coupling(p, q, r, ix, iy, iz):\n"
            "    roll = (iy-iz)/ix*q*r\n"
            "    pitch = (iz-ix)/iy*p*r\n"
            "    yaw = (ix-iy)/iz*p*q\n"
            "    return roll, pitch, yaw", name="Body coupling"),
            620, 160, *axes, *[_put(d, Constant(x, name=n), 425, 310+90*i)
                               for i, (x, n) in enumerate(zip((IXX, IYY, IZZ), ("Ixx", "Iyy", "Izz")))])
        for i, block in enumerate(axes):
            d.connect(drift[i], block)
        if motor_bank is not None:
            _put(d, motor_bank, 900, 200, *[a[1] for a in axes])
            for i, block in enumerate(axes):
                d.connect(motor_bank[i], block[1])
    elif axis in AXES:
        if motor_bank is not None:
            raise ValueError("Motor allocation needs all three axes")
        d = _axis(axis, False, estimated)
    else:
        raise ValueError(f"Unknown axis {axis}")
    d.simulation = {"solver": "rk4", "dt": dt, "t_end": END}
    return d


def signals(d, axis="Pitch"):
    """Flatten one axis' Scope channels into named columns."""
    prefix = axis + "/" if any(b.name == axis and isinstance(b, Subsystem) for b in d.blocks) else ""
    result = {}
    for name, s in _scope_paths(d):
        if name.startswith(prefix):
            result["time_s"] = s.t
            result.update(zip(s.labels, s.data))
    return result


def baseline(kind, dt=DT):
    """Local comparison controllers with declared gains, not reconstructions
    of the three literature curves in Fig. 7. Same isolated pitch dynamics.
    """
    inner = Diagram()
    angle, q = _inputs(inner, ["angle", "rate"], spacing=140)
    if kind == "PID":
        integral = _put(inner, Integrator(name="Angle integral"), 225, 310, angle)
        terms = [_put(inner, Gain("$"+key, name=key), 420, 40+i*125, src)
                 for i, (key, src) in enumerate(zip(("Kp", "Kd", "Ki"), (angle, q, integral)))]
        v = _put(inner, Sum("---", name="PID"), 685, 150, *terms)
        params = {"Kp": 16.64, "Ki": 10.24, "Kd": 7.4}  # (s+3.2)^2 (s+1)
    elif kind in ("SMC", "STSMC"):
        ktheta = _put(inner, Gain("$Lambda", name="Angle term"), 180, 40, angle)
        kq = _put(inner, Gain("$Lambda", name="Rate term"), 405, 275, q)
        s = _put(inner, Sum("--", name="Surface"), 335, 80, ktheta, q)
        params = {"Lambda": 3.2}
        if kind == "SMC":
            switching = _put(inner, PyFunction("def relay(s):\n    return (s > 0) - (s < 0)",
                                                name="Sign"), 470, 75, s)
            reach = _put(inner, Gain("$K", name="Switch gain"), 690, 75, switching)
            params["K"] = 14.
        else:
            reach = _put(inner, _twisting(k1=9., k2=20.), 485, 75, s)
        v = _put(inner, Sum("+-", name="Input"), 830, 130, reach, kq)
    else:
        raise ValueError(kind)
    _outputs(inner, 990, [("v", v)], y=150)
    d = Diagram()
    ctrl = _put(d, Subsystem(inner, params=params, name=kind), 120, 170)
    g = _put(d, Constant(0., name="Drift"), 330, 285)
    xi = _put(d, _disturbance(False), 200, 40)
    plant = _put(d, _plant("Pitch"), 480, 140, ctrl, g, xi)
    d.connect(plant[0], ctrl[0])
    d.connect(plant[1], ctrl[1])
    deg = _put(d, Gain(180/math.pi, name="Degrees"), 735, 80, plant[0])
    _put(d, Scope(1, ["angle_deg"], name="Pitch"), 925, 75, deg)
    _put(d, Scope(1, ["U_N"], name="Input"), 925, 315, plant[4])
    _put(d, Scope(1, ["rate_rad_s"], name="Rate"), 925, 195, plant[1])
    d.simulation = {"solver": "rk4", "dt": dt, "t_end": END}
    return d


def statistics(case, axis, data):
    """Window statistics at stored grid points. Include the final point only
    for the whole-trace export. The total variation excludes window jumps.
    """
    times = data["time_s"]
    u = data["U_Nm" if axis == "Yaw" else "U_N"]
    rows = []
    for t0, t1 in RANGES:
        section = slice(bisect_left(times, t0), bisect_left(times, t1))
        angles, inputs = data["angle_deg"][section], u[section]
        if not angles:
            continue
        row = {"case": case, "axis": axis, "start_s": t0, "stop_exclusive_s": t1,
               "rmse_deg": math.sqrt(math.fsum(x*x for x in angles)/len(angles)),
               "peak_abs_deg": max(map(abs, angles)), "unit_U": "Nm" if axis == "Yaw" else "N",
               "peak_abs_U": max(map(abs, inputs)),
               "TV_U": math.fsum(abs(a-b) for a, b in zip(inputs, inputs[1:])),
               "xi_rmse_rad_s2": "", "gamma_last": ""}
        if "gamma" in data:
            err = [v-w for v, w in zip(data["xi_rad_s2"][section], data["estimate_rad_s2"][section])]
            row.update(xi_rmse_rad_s2=math.sqrt(math.fsum(x*x for x in err)/len(err)),
                       gamma_last=data["gamma"][section.stop-1])
        rows.append(row)
    return rows


def _save_trace(path, data):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(data)
        writer.writerows(zip(*data.values(), strict=True))


def allocate(u1, u2, u3, u4):
    """Invert Eq. (2) to signed requests F_i = b * Omega_i^2 in newtons.

    The last value is the smallest total force allowing all F_i >= 0 at
    these U2-U4. A negative request is infeasible, never a rotor speed.
    """
    yaw_force = u4*B/D
    odd, even = (u1 - yaw_force)/2, (u1 + yaw_force)/2
    lower = max(2*abs(u2) - yaw_force, 2*abs(u3) + yaw_force)
    return ((odd + u3)/2, (even - u2)/2, (odd - u3)/2, (even + u2)/2, lower)


def allocation_check(axes):
    """Postprocess only. Fix U1 to mg without altering the paper simulation."""
    times = axes["Roll"]["time_s"]
    inputs = zip(axes["Roll"]["U_N"], axes["Pitch"]["U_N"], axes["Yaw"]["U_Nm"], strict=True)
    forces = [allocate(MASS*GRAVITY, *u) for u in inputs]
    names = ["F1_N", "F2_N", "F3_N", "F4_N", "U1_min_N"]
    data = {"time_s": times, "U1_N": [MASS*GRAVITY]*len(times),
            **dict(zip(names, zip(*forces), strict=True))}
    data["negative_request"] = [int(min(row[:4]) < -1e-12) for row in forces]
    rows = []
    for a, b in RANGES:
        section = slice(bisect_left(times, a), bisect_left(times, b))
        flags = data["negative_request"][section]
        need = data["U1_min_N"][section]
        i = need.index(max(need))
        rows.append({"start_s": a, "stop_exclusive_s": b, "samples": len(flags),
                     "infeasible": sum(flags), "percent": 100*sum(flags)/len(flags),
                     "U1_N": MASS*GRAVITY, "peak_U1_min_N": need[i], "peak_s": times[section.start+i],
                     "min_motor_N": min(min(row[:4]) for row in forces[section])})
    return data, rows


def _comparison_checks(pitch):
    """The observer error dynamics are independent of v. Validate the block
    diagram against a separate, two-state + gain ODE on a finer time grid.
    """
    # In the original model, e_w' = xi - xi_hat - Gamma*e_w,
    # xi_hat' = alpha*e_w, Gamma' = beta*e_w**2.
    h = DT/4
    state = (0., 0., 0.)
    xi_error = gain_error = 0.
    for k, (xi_hat, gamma) in enumerate(zip(pitch["estimate_rad_s2"], pitch["gamma"])):
        xi_error = max(xi_error, abs(state[1]-xi_hat))
        gain_error = max(gain_error, abs(state[2]-gamma))
        if k == len(pitch["time_s"])-1:
            break
        # All four substeps belong to the same disturbance segment.
        t = k*DT
        if t < 3:
            continue
        offset, amp, omega = (3., 2., 2*math.pi/3) if t < 8 else (7., 5., 3*math.pi/4)

        def f(time, x):
            err, est, gain = x
            return offset+amp*math.cos(omega*time)-est-gain*err, 4000*err, 1e5*err**2

        def shift(slopes, step):
            return tuple(x+step*y for x, y in zip(state, slopes))

        for j in range(4):
            time = t+j*h
            a = f(time, state)
            b = f(time+h/2, shift(a, h/2))
            c = f(time+h/2, shift(b, h/2))
            e = f(time+h, shift(c, h))
            state = tuple(x + h*(k1 + 2*k2 + 2*k3 + k4)/6
                          for x, k1, k2, k3, k4 in zip(state, a, b, c, e))
    return {"max_xi_hat_diff_rad_s2": xi_error, "max_gamma_diff": gain_error,
            "observer_reference_dt_s": h}


def study(out):
    """Produce the nominal replication, local comparisons and grid diagnostics."""
    from . import icaect_report as figures

    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    rows, pitch, axes = [], {}, {}
    for case in ("APE", "Estimated", "PID", "SMC", "STSMC"):
        if case in ("APE", "Estimated"):
            d = build(estimated=case == "Estimated")
        else:
            d = baseline(case)
        run(d)
        save_json(d, out / f"pitch_{case}.json")
        if case == "APE":
            render_html(d, out / "editor.html", title="APE-DSC | Pitch", local_server=False,
                        embed_scopes=True, save_name="my_ape.json")
        pitch[case] = signals(d)
        _save_trace(out / f"pitch_{case}.csv", pitch[case])
        rows.extend(statistics(case, "Pitch", pitch[case]))
    full = build("All")
    run(full)
    save_json(full, out / "attitude.json")
    render_html(full, out / "attitude.html", title="APE-DSC | Attitude", local_server=False,
                embed_scopes=True, save_name="my_attitude.json")
    for name in AXES:
        axes[name] = signals(full, name)
        _save_trace(out / f"attitude_{name}.csv", axes[name])
        rows.extend(statistics("Coupled", name, axes[name]))
    _write_csv(out / "summary.csv", rows)
    allocation, windows = allocation_check(axes)
    _save_trace(out / "allocation.csv", allocation)
    _write_csv(out / "allocation_windows.csv", windows)
    figures.allocation(out, allocation)
    checks = _comparison_checks(pitch["APE"])
    grid = []
    for step in (2*DT, DT/2):
        model = build(dt=step)
        run(model)
        data = signals(model)
        main = pitch["APE"]
        grid.append({"dt_s": step, "reference_dt_s": DT,
                     **{"max_diff_"+key: max(abs(a-b) for a, b in zip(
                         main[key][::2 if step > DT else 1], data[key][::2 if step < DT else 1],
                         strict=True))
                        for key in ("angle_deg", "U_N", "estimate_rad_s2", "sigma")}})
    _write_csv(out / "grid.csv", grid)
    figures.attitude(out, axes)
    figures.comparison(out, pitch)
    package = Path(__file__).parent

    def hashes(paths):
        return {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(paths)}

    manifest = {"doi": "10.1109/ICAECT49130.2021.9392412", "loopsym": __version__,
                "python": platform.python_version(), "matplotlib": figures.mpl.__version__,
                "simulation": full.simulation, "command": "python -m loopsym.icaect",
                "assumptions": ["fixed zero reference", "initial states except angles zero",
                                "continuous controller", "Omega_r=0", "unlimited actuation",
                                "APE uses ideal acceleration for sigma", "local baseline gains"],
                "observer_check": checks,
                "allocation_check": {"method": "Eq. 2, postprocess only, fixed U1 = mg",
                                     "mass_kg": MASS, "gravity_m_s2": GRAVITY, "b": B, "d": D,
                                     "motor_upper_limit": None, "zero_tolerance_N": 1e-12},
                "source_sha256": hashes([*package.glob("*.py"), package / "viewer.html"]),
                "output_sha256": hashes(out.iterdir())}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return rows


def replay(model, out):
    """Use saved timing and arbitrary edits. Don't present edited data as nominal."""
    d = load_json(model)
    run(d)
    out.mkdir(parents=True, exist_ok=False)
    save_json(d, out / "model.json")
    render_html(d, out / "editor.html", title="Edited model", embed_scopes=True, local_server=False)
    channels = {}
    for name, scope in _scope_paths(d):
        channels["time_s"] = scope.t
        for i, ch in enumerate(scope.data):
            channels[f"{name}/{i}_{scope.labels[i]}"] = ch
    _save_trace(out / "trace.csv", channels)


def main(argv=None):
    parser = argparse.ArgumentParser(description="ICAECT 2021 APE-DSC simulation")
    parser.add_argument("--out", type=Path, help="new output directory")
    parser.add_argument("--model", type=Path, help="replay a trusted edited JSON instead of running the suite")
    args = parser.parse_args(argv)
    out = args.out or Path("results/icaect")
    if args.out and out.exists():
        parser.error(f"Choose a new output directory. {out} already exists.")
    n = 1
    while out.exists():
        n += 1
        out = Path(f"results/icaect-{n:02}")
    if args.model:
        replay(args.model, out)
    else:
        for row in study(out):
            if row["start_s"] == 8:
                print(f"{row['case']:10} {row['axis']:5} peak (8-12 s) {row['peak_abs_deg']:.5f} deg")
    print(out.resolve())


if __name__ == "__main__":
    main()
