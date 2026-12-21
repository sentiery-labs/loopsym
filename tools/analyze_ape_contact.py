"""Time X500 Gazebo skid forces, PX4 pitch feedback and touchdown on one simulation clock."""

import argparse
import csv
from pathlib import Path

import numpy as np
from pyulog import ULog

from tools.analyze_ape_sitl import load, metrics, pitch_deg, topic, within


def previous(t, stamp):
    i = np.searchsorted(t, stamp, side="right") - 1
    if i < 0:
        raise ValueError("Missing pre-contact sample")
    return i


def first_contact(rows, start, x, y, yaw):
    """Project ENU contact points onto body forward using the pre-touch NED pose."""
    points = [r for r in rows if int(r["time_us"]) >= start and float(r["fz"]) > 0]
    if not points:
        raise ValueError("No Gazebo contact forces after NAV_LAND")
    stamp = min(int(r["time_us"]) for r in points)
    hit = [r for r in points if int(r["time_us"]) == stamp]
    if not all(r["body1"].endswith("::" + r["part"]) and r["body2"].startswith("ground_plane::") for r in hit):
        raise ValueError("Unexpected contact body order")
    lever = np.array([(float(r["x"]) - y) * np.sin(yaw) + (float(r["y"]) - x) * np.cos(yaw) for r in hit])
    fz = np.array([float(r["fz"]) for r in hit])
    skids = {r["part"].split("_")[3] for r in hit if r["part"].startswith("base_link_collision_")}
    return dict(contact_us=stamp, skids="+".join(sorted(skids)), points=len(hit), front=int(np.sum(lever > 0)), rear=int(np.sum(lever < 0)),
                normal_N=fz.sum(), center_mm=1000 * np.average(lever, weights=fz),
                penetration_mm=1000 * max(float(r["depth"]) for r in hit))


def analyze(folder, *, axes=None):
    path = folder / "flight.ulg"
    u = ULog(str(path))
    f = load(path, ulog=u)
    if u.dropouts:
        raise ValueError(f"{folder}: log dropout")
    windows = {k: metrics(f, k, w) for k, w in f["windows"].items()}
    h, l, full = (windows[k] for k in ("hover", "landing", "full"))
    land = f["windows"]["landing"][0]
    gt = topic(u, "vehicle_local_position_groundtruth")
    def roll_angle(d):
        w, x, y, z = (d[f"q[{i}]"] for i in range(4))
        return np.degrees(np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)))

    att = topic(u, "vehicle_attitude")
    truth = topic(u, "vehicle_attitude_groundtruth")
    theta_gt = pitch_deg(*(truth[f"q[{i}]"] for i in range(4)))
    with (folder / "contact.csv").open() as fh:
        rows = [r for r in csv.DictReader(fh) if int(r["time_us"]) >= land]
    if not any(float(r["fz"]) > 0 for r in rows):
        raise ValueError(f"{folder}: no recorded landing contacts")
    hit = min(int(r["time_us"]) for r in rows if float(r["fz"]) > 0)
    j = previous(gt["timestamp"], hit - 8000)
    row = first_contact(rows, land, gt["x"][j], gt["y"][j], gt["heading"][j])
    peak = round(l["peak_time_s"] * 1e6)
    sp = topic(u, "vehicle_rates_setpoint")
    v = topic(u, "vehicle_angular_velocity")
    param = u.initial_parameters
    integral = topic(u, "rate_ctrl_status")

    def at(d, key, stamp=peak):
        return float(d[key][previous(d["timestamp"], stamp)])

    def terms(stamp):
        # RateControl::update returns torque before updating the integral.
        # The rates setpoint and gyro can arrive in either order on a tick.
        k = param["MC_PITCHRATE_K"]
        ref = at(sp, "pitch", stamp)
        q = at(v, "xyz[1]", stamp)
        return (k * param["MC_PITCHRATE_P"] * (ref - q),
                at(integral, "pitchspeed_integ", stamp - 1),
                -k * param["MC_PITCHRATE_D"] * at(v, "xyz_derivative[1]", stamp))

    p_term, i_term, d_term = terms(peak)
    expected = p_term + i_term + d_term + param["MC_PITCHRATE_FF"] * at(sp, "pitch")
    ld = topic(u, "vehicle_land_detected")
    contact = ld["timestamp"][(ld["timestamp"] >= land) & (ld["ground_contact"] != 0)]
    local = topic(u, "vehicle_local_position")
    target = topic(u, "vehicle_local_position_setpoint")
    status = topic(u, "vehicle_status")
    armed = status["timestamp"][status["arming_state"] == 2]
    disarm = status["timestamp"][status["timestamp"] > armed[-1]]
    if not len(disarm) or not len(contact) or not land < hit <= contact[0] <= disarm[0]:
        raise ValueError("Missing or out-of-order contact / disarm")
    disarmed = disarm[0]

    def maximum(d, key, w):
        return np.max(np.abs(d[key][within(d["timestamp"], w)]))

    impact = (hit - 4000, hit + 160000)
    tq = topic(u, "vehicle_torque_setpoint")
    raw_roll = tq["xyz[0]"]
    roll_time = tq["timestamp"]
    if "dt_" in f:
        dbg = within(f["dt_"], f["windows"]["landing"])
        touch = f["touch_weight"] > 0
        if np.any(touch & ((f["running"] > 0) | ~dbg | (f["dt_"] < hit))):
            raise ValueError("Touchdown filter active outside PID landing")
        if np.any(f["running"][dbg & (f["dt_"] >= hit)]):
            raise ValueError("APE active after contact")
        if np.any(f["touch_enabled"]) and not touch.any():
            raise ValueError("Touchdown filter requested but never triggered")
        stamps, ctrl, actual = np.intersect1d(f["dt_"][touch], f["tt"], return_indices=True)
        if len(stamps) != touch.sum() or not np.allclose(f["sent"][touch][ctrl], f["torque"][actual]):
            raise ValueError("Missing or mismatched filtered pitch command")
        if np.any(f["touch_enabled"] == 2):
            if not np.allclose(f["roll_sent"][touch][ctrl], tq["xyz[0]"][actual]):
                raise ValueError("Mismatched filtered roll command")
            raw_roll = f["roll_pid"]
            roll_time = f["dt_"]
        raw = np.where(dbg, np.abs(f["pid"]), -1).argmax()
        raw_time = int(f["dt_"][raw])
        raw_pid = f["pid"][raw]
        touch_ms = (int(f["dt_"][touch][0]) - hit) / 1000 if touch.any() else None
        touch_count = int(touch.sum())
        reset_count = int(np.count_nonzero(f["touch_reset"]))
        pid_at_peak = l.get("peak_pid", np.nan)
    else:
        # Uninstrumented PX4 PID (off).
        raw_time, raw_pid = peak, l["peak_torque_signed"]
        touch_ms, touch_count, reset_count = None, 0, 0
        pid_at_peak = raw_pid

    ri = np.where(within(roll_time, f["windows"]["landing"]), np.abs(raw_roll), -1).argmax()
    rt = int(roll_time[ri])
    rk = param["MC_ROLLRATE_K"]
    row.update(raw_roll_pid=raw_roll[ri], raw_roll_ms=(rt-hit)/1000,
               roll_p=rk * param["MC_ROLLRATE_P"] * (at(sp, "roll", rt) - at(v, "xyz[0]", rt)),
               roll_i=at(integral, "rollspeed_integ", rt - 1),
               roll_d=-rk * param["MC_ROLLRATE_D"] * at(v, "xyz_derivative[0]", rt),
               roll_max=np.max(np.abs(roll_angle(att)[within(att["timestamp"], f["windows"]["landing"])])),
               roll_gt_max=np.max(np.abs(roll_angle(truth)[within(truth["timestamp"], f["windows"]["landing"])])),
               pitch_rate_80_160ms=maximum(v, "xyz[1]", (hit + 80000, hit + 160000)),
               roll_rate_peak=maximum(v, "xyz[0]", impact))
    raw_p, raw_i, raw_d = terms(raw_time)
    row.update(raw_pid=raw_pid, raw_ms=(raw_time-hit)/1000, raw_p=raw_p, raw_d=raw_d, raw_i=raw_i,
               raw_sp=at(sp, "pitch", raw_time), raw_rate=at(v, "xyz[1]", raw_time),
               touch_ms=touch_ms, touch_count=touch_count, touch_reset_count=reset_count,
               contact_torque=maximum(tq, "xyz[1]", (hit, hit + 320000)),
               late_torque=maximum(tq, "xyz[1]", (hit + 320000, f["windows"]["landing"][1])),
               roll_torque=maximum(tq, "xyz[0]", f["windows"]["landing"]),
               rate_peak=maximum(v, "xyz[1]", impact),
               after_rate=maximum(v, "xyz[1]", (hit+160000, hit+500000)),
               after_accel=maximum(v, "xyz_derivative[1]", (hit+160000, hit+500000)),
               acc_xy_max=np.max(np.hypot(target["acceleration[0]"], target["acceleration[1]"])[
                   within(target["timestamp"], impact)]),
               dt_ms=np.median(np.diff(f["tt"])) / 1000)
    row.update(label=folder.name, land_speed=param["MPC_LAND_SPEED"], crawl=param["MPC_LAND_CRWL"],
               vz_mps=gt["vz"][j], vz_age_ms=(hit - int(gt["timestamp"][j])) / 1000,
               vz_sp=at(topic(u, "trajectory_setpoint"), "velocity[2]", hit - 8000),
               height_m=-at(local, "z", hit - 8000), ground_ms=(int(contact[0])-hit)/1000,
               disarm_ms=(int(disarmed)-hit)/1000, approach_s=(hit-float(land))/1e6,
               torque=l["torque_max"], signed=l["peak_torque_signed"], peak_ms=(peak-hit)/1000,
               pre_torque=maximum(tq, "xyz[1]", (land, hit)),
               p=p_term, d=d_term, i=i_term, pid_at_peak=pid_at_peak, recon_err=pid_at_peak-expected,
               qdot=at(v, "xyz_derivative[1]"), qdot_max=maximum(v, "xyz_derivative[1]", impact),
               vx_sp_acc_max=maximum(target, "acceleration[0]", impact),
               theta_sp_max=np.max(np.abs(f["goal"][within(f["t"], impact)])),
               theta_gt_max=np.max(np.abs(theta_gt[within(truth["timestamp"], f["windows"]["landing"])])),
               theta_max=l["pitch_peak_deg"], err_max=l["pitch_err_max_deg"], motor_sat=full["motor_sat_pct"],
               motor_max=full["motor_max"], pitch_active=l.get("peak_ape_running"),
               handover=l.get("handover_step"), hover_rmse=h["pitch_err_rmse_deg"],
               hover_rms=h["torque_rms"], hover_limit=h.get("ape_at_limit_pct"),
               active=h.get("ape_running_pct"), resets=full.get("state_resets"),
               north=windows["north"]["pitch_err_max_deg"], back=windows["back"]["pitch_err_max_deg"],
               height_hover=-np.median(gt["z"][within(gt["timestamp"], f["windows"]["hover"])]))
    if axes is not None:
        plot_run(axes, folder.name, hit, rows, f)
    return row


def plot_run(axes, label, hit, rows, flight):
    """Align on measured contact even if the peak is late or the detector lags."""
    def trace(axis, t, v, **kwargs):
        ms = (np.asarray(t, dtype=float) - hit) / 1000
        mask = (ms >= -40) & (ms <= 420)
        return axis.plot(ms[mask], np.asarray(v)[mask], **kwargs)[0]

    forces = {}
    for r in rows:
        t = int(r["time_us"])
        forces[t] = forces.get(t, 0.) + float(r["fz"])
    stamps = sorted(forces)
    line = trace(axes[0], stamps, [forces[t] for t in stamps], label=label, marker=".", ms=3)
    color = line.get_color()
    trace(axes[1], flight["rt"], flight["acc"], color=color)
    if "touch_weight" in flight and np.any(flight["touch_weight"]):
        trace(axes[2], flight["dt_"], flight["pid"], color=color, ls="--", alpha=.6)
    trace(axes[2], flight["tt"], flight["torque"], color=color)
    trace(axes[3], flight["t"], flight["theta"], color=color)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", type=Path, nargs="+")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--plot", type=Path, help="Plot the first 420 ms after physical contact")
    args = ap.parse_args()
    axes = None
    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(4, 1, figsize=(10, 8), sharex=True, constrained_layout=True)
    results = []
    for path in args.runs:
        row = analyze(path, axes=axes)
        results.append(row)
        print(path.name, " ".join(f"{k}={row[k]:.4g}" for k in (
            "vz_mps", "front", "rear", "center_mm", "normal_N", "torque", "peak_ms",
            "roll_torque", "theta_max", "roll_max", "p", "d", "qdot_max", "motor_sat", "height_hover")))
    if args.out:
        with args.out.open("w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(results[0]))
            writer.writeheader()
            writer.writerows(results)
    if args.plot:
        axes[0].legend(ncol=4)
        for ax, label in zip(axes, ("Normal load (N)", "Pitch accel (rad/s²)", "Pitch torque", "Pitch (deg)")):
            ax.set_ylabel(label)
            ax.axvline(0, ls=":", color="0.25")
            ax.grid(alpha=.2)
        axes[2].set_title("Solid = sent command, dashed = PID before impact filtering", fontsize=10)
        axes[-1].set_xlabel("Time from first Gazebo normal load (ms)")
        fig.savefig(args.plot, dpi=150)
        plt.close(fig)


if __name__ == "__main__":
    main()
