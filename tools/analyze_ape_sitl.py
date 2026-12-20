"""Compare gz_x500 flights from px4/ape_sitl/flight.py (off, shadow, pitch ULogs).

Windows come from each log's own commands: hover = 10 s before the first DO_REPOSITION,
north = first to second reposition, back = second reposition to NAV_LAND.
Usage: python -m tools.analyze_ape_sitl --out DIR off=a.ulg shadow=b.ulg pitch=c.ulg
"""

import argparse
import csv
from pathlib import Path
import shutil

import numpy as np
from pyulog import ULog

REPOSITION, LAND = 192, 21
SAT = 0.99          # actuator_motors normalized command counted as saturated at or above this
BAND_M = 0.10       # north-step settling band, metres around the 3 m target


def topic(u, name):
    return next(x.data for x in u.data_list if x.name == name)


def pitch_deg(q0, q1, q2, q3):
    return np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))


def load(path):
    u = ULog(str(path))
    att, sp = topic(u, "vehicle_attitude"), topic(u, "vehicle_attitude_setpoint")
    t = att["timestamp"]
    theta = pitch_deg(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
    goal = np.interp(t, sp["timestamp"], pitch_deg(sp["q_d[0]"], sp["q_d[1]"], sp["q_d[2]"], sp["q_d[3]"]))
    av, tq, mot, lp = (topic(u, n) for n in ("vehicle_angular_velocity", "vehicle_torque_setpoint",
                                               "actuator_motors", "vehicle_local_position"))
    cmd = topic(u, "vehicle_command")
    rep = cmd["timestamp"][cmd["command"] == REPOSITION]
    land = cmd["timestamp"][cmd["command"] == LAND]
    if len(rep) < 2 or not len(land):
        raise SystemExit(f"{path}: expected two repositions and a land command")
    motors = np.array([mot[f"control[{i}]"] for i in range(4)])
    out = dict(t=t, theta=theta, err=goal - theta, goal=goal,
               rt=av["timestamp"], rate=np.degrees(av["xyz[1]"]), acc=av["xyz_derivative[1]"],
               tt=tq["timestamp"], torque=tq["xyz[1]"], mt=mot["timestamp"], motors=motors,
               pt=lp["timestamp"], x=lp["x"],
               windows=dict(hover=(rep[0] - 10e6, rep[0]), north=(rep[0], rep[1]), back=(rep[1], land[0])))
    dbg = [x.data for x in u.data_list if x.name == "debug_array"]
    if dbg:
        d = dbg[0]
        out.update(dt_=d["timestamp"], running=d["data[4]"], pid=d["data[0]"], sent=d["data[2]"])
    return out


def within(t, w):
    return (t >= w[0]) & (t < w[1])


def metrics(f, name, w):
    m = within(f["t"], w)
    e = f["err"][m]
    row = dict(window=name, duration_s=(w[1] - w[0]) * 1e-6,
               pitch_err_max_deg=np.abs(e).max(), pitch_err_rmse_deg=np.sqrt(np.mean(e ** 2)),
               pitch_peak_deg=np.abs(f["theta"][m]).max(),
               pitch_rate_rms_dps=np.sqrt(np.mean(f["rate"][within(f["rt"], w)] ** 2)))
    tq = f["torque"][within(f["tt"], w)]
    row.update(torque_rms=np.sqrt(np.mean(tq ** 2)), torque_max=np.abs(tq).max())
    mo = f["motors"][:, within(f["mt"], w)]
    row["motor_sat_pct"] = 100 * np.mean((mo >= SAT).any(axis=0))
    row["motor_max"] = mo.max()
    if "running" in f:
        dm = within(f["dt_"], w)
        row["ape_running_pct"] = 100 * np.mean(f["running"][dm] > 0)
        row["ape_minus_pid_max"] = np.nanmax(np.abs(f["sent"][dm] - f["pid"][dm]))
        row["ape_at_limit_pct"] = 100 * np.mean(np.abs(f["sent"][dm] - f["pid"][dm]) > .0799)
    if name in ("north", "back"):
        pm = within(f["pt"], w)
        x, t = f["x"][pm], (f["pt"][pm] - w[0]) * 1e-6
        target = 3.0 if name == "north" else 0.0
        start = x[0]
        outside = np.nonzero(np.abs(x - target) > BAND_M)[0]
        # First time after which x stays in the band; NaN if it never settles in the window.
        last = outside[-1] + 1 if len(outside) else 0
        row["settle_s"] = t[last] if last < len(t) else np.nan
        row["x_overshoot_m"] = max(0., (x.max() - target) if target > start else (target - x.min()))
        mt = within(f["t"], w)
        row["pitch_overshoot_deg"] = (f["theta"][mt].max() if name == "north" else -f["theta"][mt].min())
    return row


def plot(flights, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for mode, f in flights.items():
        t0 = f["windows"]["hover"][0]
        s = lambda t: (t - t0) * 1e-6
        ax[0].plot(s(f["t"]), f["theta"], label=mode, lw=.8)
        ax[1].plot(s(f["t"]), f["err"], label=mode, lw=.8)
        ax[2].plot(s(f["tt"]), f["torque"], label=mode, lw=.6)
        ax[3].plot(s(f["pt"]), f["x"], label=mode, lw=.8)
    for a, y in zip(ax, ("pitch deg", "pitch error deg", "pitch torque (norm.)", "north x m")):
        a.set_ylabel(y)
        a.grid(alpha=.3)
        for w in (10, 25):
            a.axvline(w, color="k", lw=.5, ls=":")
    ax[0].legend()
    ax[-1].set_xlabel("s from hover window start (repositions at 10 s and 25 s)")
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(out / f"pitch_sitl.{ext}", dpi=120)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("logs", nargs="+", help="mode=path.ulg")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    flights, rows = {}, []
    for item in a.logs:
        mode, path = item.split("=", 1)
        shutil.copy2(path, a.out / f"{mode}.ulg")
        flights[mode] = f = load(path)
        rows += [dict(mode=mode, **metrics(f, n, w)) for n, w in f["windows"].items()]
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with (a.out / "metrics.csv").open("w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
    plot(flights, a.out)
    for r in rows:
        print(" ".join(f"{k}={v:.4g}" if isinstance(v, float) else f"{k}={v}" for k, v in r.items()))


if __name__ == "__main__":
    main()
