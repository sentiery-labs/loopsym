"""Compare gz_x500 flights from px4/ape_sitl/flight.py (off, shadow, pitch ULogs).

Windows come from each log's own commands: hover = 10 s before the first DO_REPOSITION,
north = first to second reposition, back = second reposition to NAV_LAND.
Also report takeoff, landing through log end, and whole-log saturation.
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
    return next(x.data for x in u.data_list if x.name == name and x.multi_id == 0)


def pitch_deg(q0, q1, q2, q3):
    return np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))


def load(path, *, ulog=None):
    u = ULog(str(path)) if ulog is None else ulog
    att, sp = topic(u, "vehicle_attitude"), topic(u, "vehicle_attitude_setpoint")
    t = att["timestamp"]
    theta = pitch_deg(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
    goal = np.interp(t, sp["timestamp"], pitch_deg(sp["q_d[0]"], sp["q_d[1]"], sp["q_d[2]"], sp["q_d[3]"]))
    av, tq, mot, lp = (topic(u, n) for n in ("vehicle_angular_velocity", "vehicle_torque_setpoint",
                                               "actuator_motors", "vehicle_local_position"))
    cmd = topic(u, "vehicle_command")
    rep = cmd["timestamp"][cmd["command"] == REPOSITION]
    land = cmd["timestamp"][cmd["command"] == LAND]
    if len(rep) != 2 or len(land) != 1 or not rep[0] < rep[1] < land[0]:
        raise SystemExit(f"{path}: expected two repositions and a land command")
    state = topic(u, "vehicle_status")
    armed = state["timestamp"][state["arming_state"] == 2]
    if (not len(armed) or armed[-1] < land[0] or state["arming_state"][-1] == 2
            or state["failsafe"].any()):
        raise SystemExit(f"{path}: invalid arming, disarm or failsafe state")
    ack = topic(u, "vehicle_command_ack")
    if np.sum((ack["command"] == REPOSITION) & (ack["result"] == 0)) != 2:
        raise SystemExit(f"{path}: both repositions must be accepted")
    integ = topic(u, "rate_ctrl_status")
    detected = next((x.data for x in u.data_list if x.name == "vehicle_land_detected" and x.multi_id == 0), None)
    motors = np.array([mot[f"control[{i}]"] for i in range(4)])
    start = min(t[0], mot["timestamp"][0], tq["timestamp"][0], u.start_timestamp)
    end = u.last_timestamp + 1
    out = dict(t=t, theta=theta, err=goal - theta, goal=goal, detected=detected,
               land_speed=u.initial_parameters.get("MPC_LAND_SPEED"), dropouts=len(u.dropouts),
               rt=av["timestamp"], rate=np.degrees(av["xyz[1]"]), acc=av["xyz_derivative[1]"],
               tt=tq["timestamp"], torque=tq["xyz[1]"], mt=mot["timestamp"], motors=motors,
               pt=lp["timestamp"], x=lp["x"],
               it=integ["timestamp"], integral=integ["pitchspeed_integ"],
               windows=dict(hover=(rep[0] - 10e6, rep[0]), north=(rep[0], rep[1]), back=(rep[1], land[0]),
                            takeoff=(armed[0], rep[0] - 10e6), landing=(land[0], end), full=(start, end)))
    dbg = [x.data for x in u.data_list if x.name == "debug_array"]
    if dbg:
        d = dbg[0]
        select = d["id"] == 1
        if "name[0]" in d:
            for i, code in enumerate(b"LOOPSYM"):
                select &= d[f"name[{i}]"] == code
        if select.any():
            out["dt_"] = d["timestamp"][select]
            for i, key in enumerate(("pid", "candidate", "sent", "residual", "running", "flying", "valid",
                                     "error", "accel", "dt", "limited", "gamma", "xi", "reason", "allocated",
                                     "age", "scale", "delay", "conversion", "gate", "tuned",
                                     "reset_i", "reset_requested", "touch_weight", "touch_az", "touch_enabled",
                                     "touch_reset", "roll_pid", "roll_sent", "roll_candidate", "roll_running",
                                     "aux1", "switch_requested", "roll_reset")):
                out[key] = d[f"data[{i}]"][select]
    return out


def within(t, w):
    return (t >= w[0]) & (t < w[1])


def spectrum(t, u, w):
    """Hann-windowed, single-sided peak amplitudes on the 4 ms simulation grid."""
    grid = np.arange(*w, 4000)
    x = np.interp(grid, t, u)
    win = np.hanning(len(grid))
    amp = 2 * np.abs(np.fft.rfft((x - x.mean()) * win)) / win.sum()
    return np.fft.rfftfreq(len(x), .004), amp


def landing_peak(f, w):
    """Time the largest absolute torque against APE activity and PX4 land detection."""
    idx = np.flatnonzero(within(f["tt"], w))
    peak = idx[np.abs(f["torque"][idx]).argmax()]
    t = int(f["tt"][peak])
    row = dict(land_speed_mps=f.get("land_speed"), peak_time_s=t * 1e-6,
               peak_torque_signed=f["torque"][peak], peak_accel_rad_s2=np.interp(t, f["rt"], f["acc"]))
    if f.get("detected") is not None:
        ld = f["detected"]
        for flag in ("ground_contact", "maybe_landed", "landed"):
            times = ld["timestamp"][within(ld["timestamp"], w) & (ld[flag] != 0)]
            if len(times):
                row[f"{flag}_after_peak_ms"] = (int(times[0]) - t) / 1000.
    if "dt_" in f:
        # Only attribute a command to a matching rate-loop record. Do not
        # carry a previous APE status across a missing debug sample.
        i = np.searchsorted(f["dt_"], t)
        if i < len(f["dt_"]) and f["dt_"][i] == t:
            row.update(peak_ape_running=int(f["running"][i]), peak_flying=int(f["flying"][i]),
                       peak_pid=f["pid"][i])
            active = f["dt_"][within(f["dt_"], w) & (f["running"] > 0) & (f["dt_"] <= t)]
            if len(active):
                row["since_active_ms"] = (t - int(active[-1])) / 1000.
    return row


def metrics(f, name, w):
    m = within(f["t"], w)
    e = f["err"][m]
    row = dict(window=name, duration_s=(w[1] - w[0]) * 1e-6,
               pitch_err_max_deg=np.abs(e).max(), pitch_err_rmse_deg=np.sqrt(np.mean(e ** 2)),
               pitch_peak_deg=np.abs(f["theta"][m]).max(),
               pitch_rate_rms_dps=np.sqrt(np.mean(f["rate"][within(f["rt"], w)] ** 2)))
    tq = f["torque"][within(f["tt"], w)]
    row.update(torque_rms=np.sqrt(np.mean(tq ** 2)), torque_max=np.abs(tq).max())
    row["pid_integral_mean"] = f["integral"][within(f["it"], w)].mean()
    if name == "landing":
        row.update(landing_peak(f, w))
    if name == "full":
        row["ulog_dropouts"] = f.get("dropouts")
    if name == "hover":
        hz, amp = spectrum(f["tt"], f["torque"], w)
        peak = 1 + amp[1:].argmax()
        row.update(peak_hz=hz[peak], peak_amplitude=amp[peak],
                   peak_5_20=amp[(hz >= 5) & (hz <= 20)].max())
    mo = f["motors"][:, within(f["mt"], w)]
    if not np.isfinite(mo).all():
        raise ValueError("Nonfinite motor command")
    row["motor_sat_pct"] = 100 * np.mean((mo >= SAT).any(axis=0))
    row["motor_max"] = mo.max()
    if "running" in f:
        dm = within(f["dt_"], w)
        row["ape_running_pct"] = 100 * np.mean(f["running"][dm] > 0)
        delta = f["sent"][dm] - f["pid"][dm]
        if not np.isfinite(delta).all():
            raise ValueError("Nonfinite pitch command or PID output")
        # A post-impact PID filter is separate from the APE ±0.08 limiter.
        ape_delta = np.where(f["running"][dm] > 0, delta, 0)
        row["ape_minus_pid_max"] = np.abs(ape_delta).max()
        row["ape_at_limit_pct"] = 100 * np.mean(np.abs(ape_delta) > .0799)
        if "touch_weight" in f:
            row["touch_samples"] = int(np.count_nonzero(f["touch_weight"][dm]))
            row["touch_reset_samples"] = int(np.count_nonzero(f["touch_reset"][dm]))
        row.update(sent_mean=f["sent"][dm].mean(), pid_mean=f["pid"][dm].mean(),
                   sent_minus_pid_mean=delta.mean(), sent_minus_pid_rms=np.sqrt(np.mean(delta**2)))
        if f["scale"][0] > 0:  # earlier logs have zero-filled diagnostic slots
            for key in ("scale", "delay", "conversion", "gate", "tuned", "reset_i"):
                row[key] = f[key][0]
            reason = f["reason"][dm]
            active = (f["running"][dm] > 0)
            age = f["age"][dm][active]
            row["reset_requested_pct"] = 100 * np.mean(f["reset_requested"][dm] > 0)
            row.update(gamma_max=f["gamma"][dm].max(), xi_abs_max=np.abs(f["xi"][dm]).max(),
                       gamma_resets=int((reason == 5).sum()), state_resets=int(np.isin(reason, [4, 5, 6]).sum()),
                       invalid_samples=int(np.isin(reason, [2, 3]).sum()),
                       command_age_ms=1000 * np.nanmedian(age) if np.isfinite(age).any() else np.nan)
            if name == "landing" and active.any():
                # Last active sample to first PID-only sample, independent of contact timing.
                last = np.flatnonzero(active)[-1]
                if last + 1 < len(active):
                    row["handover_step"] = abs(np.diff(f["sent"][dm][last:last+2])[0])
                    row["handover_integral"] = np.interp(f["dt_"][dm][last], f["it"], f["integral"])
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
    plt.close(fig)
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), constrained_layout=True)
    for mode, f in flights.items():
        w = f["windows"]["hover"]
        m = within(f["tt"], w)
        axes[0].plot((f["tt"][m]-w[0])*1e-6, f["torque"][m], label=mode, lw=.7)
        hz, amp = spectrum(f["tt"], f["torque"], w)
        axes[1].semilogy(hz[1:], amp[1:], lw=.9)
        if "gamma" in f and f["scale"][0] > 0:
            axes[2].plot((f["dt_"].astype(float)-w[0])*1e-6, f["gamma"], lw=.9,
                         color=axes[0].lines[-1].get_color())
    axes[0].legend(ncol=3, loc="lower center", bbox_to_anchor=(.5, 1))
    axes[0].set(xlabel="Hover time (s)", ylabel="Pitch torque")
    axes[1].set(xlim=(0, 25), xlabel="Frequency (Hz)", ylabel="Peak amplitude")
    axes[2].set(xlabel="Time from hover start (s)", ylabel="Observer gamma")
    for axis in axes:
        axis.grid(alpha=.3)
    for ext in ("png", "svg"):
        fig.savefig(out / f"hover.{ext}", dpi=140)
    plt.close(fig)
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, constrained_layout=True)
    for mode, f in flights.items():
        peak = landing_peak(f, f["windows"]["landing"])["peak_time_s"]
        for axis, t, value in zip(axes, ("tt", "rt", "t"), ("torque", "acc", "goal")):
            ms = (f[t] * 1e-6 - peak) * 1000
            m = np.abs(ms) <= 160
            axis.plot(ms[m], f[value][m], label=mode, lw=1)
    axes[0].legend(ncol=3, loc="lower center", bbox_to_anchor=(.5, 1))
    for axis, label in zip(axes, ("Pitch torque", "Pitch acceleration (rad/s²)", "Pitch setpoint (deg)")):
        axis.set_ylabel(label)
        axis.axvline(0, color="k", lw=.6, ls=":")
        axis.grid(alpha=.3)
    axes[-1].set_xlabel("Time from each flight's largest absolute pitch torque during landing (ms)")
    for ext in ("png", "svg"):
        fig.savefig(out / f"landing.{ext}", dpi=140)
    plt.close(fig)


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
