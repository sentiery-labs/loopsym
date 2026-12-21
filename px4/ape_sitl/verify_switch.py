"""Check actual RC selection, attitude tracking and dropout recovery from a switch fly ULog."""

import argparse
import csv
from pathlib import Path

import numpy as np
from pyulog import ULog

MODES = {"posctl": 2, "altctl": 1, "stabilized": 15}


def angles(d, field):
    w, x, y, z = (d[f"{field}[{i}]"] for i in range(4))
    roll = np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    pitch = np.arcsin(np.clip(2 * (w*y - z*x), -1, 1))
    return np.degrees([roll, pitch])


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def verify(folder):
    def check(ok, why):
        if not ok:
            raise ValueError(f"{folder.name}: {why}")

    with (folder / "segments.csv").open() as stream:
        segments = list(csv.DictReader(stream))
    log = ULog(str(folder / "flight.ulg"))
    check(not log.dropouts, "ULog dropout")

    def get(name):
        return log.get_dataset(name).data

    state, db = get("vehicle_status"), get("debug_array")
    check(not state["failsafe"].any() and (state["arming_state"] == 2).any()
          and state["arming_state"][-1] != 2, "arming, failsafe or disarm")
    check(log.initial_parameters["RC_MAP_AUX1"] == 6, "wrong RC channel")
    loop = db["id"] == 1
    for i, byte in enumerate(b"LOOPSYM"):
        loop &= db[f"name[{i}]"] == byte
    t = db["timestamp"][loop].astype(np.int64)

    def slot(k):
        return db[f"data[{k}]"][loop]

    on = slot(4) > 0
    check(on.any() and np.array_equal(on, slot(30) > 0), "roll/pitch selection mismatch")
    check(np.all((slot(32)[on] == 1) & (slot(31)[on] > .5)), "unrequested APE selection")
    check(np.all((slot(22)[on] == 1) & (slot(33)[on] == 1)), "missing standby integral reset")
    check(not np.isin(slot(13), [4, 5, 6]).any(), "observer reset")
    pid, sent = np.array([slot(27), slot(0)]), np.array([slot(28), slot(2)])
    check(np.isfinite(sent).all(), "nonfinite output")
    check(np.max(np.abs(sent[:, on] - pid[:, on])) <= .08001, "APE delta out of bounds")
    normal = ~on & (slot(23) == 0)
    check(np.array_equal(sent[:, normal], pid[:, normal]), "PID bypass changed torque")
    check(not np.any((slot(22)[normal] + slot(33)[normal]) * (1 - slot(26)[normal])),
          "unexpected integral reset")
    tq = get("vehicle_torque_setpoint")
    common, di, ti = np.intersect1d(t[on], tq["timestamp"], return_indices=True)
    check(len(common) > .98 * on.sum(), "missing torque records")
    for j in range(2):
        check(np.allclose(sent[j, on][di], tq[f"xyz[{j}]"][ti]), "allocator command mismatch")

    att, sp = get("vehicle_attitude"), get("vehicle_attitude_setpoint")
    at = att["timestamp"]
    response = angles(att, "q")
    ref = np.array([np.interp(at, sp["timestamp"], v) for v in angles(sp, "q_d")])
    inputs = get("input_rc")
    aux = inputs["values[5]"]
    idx = np.flatnonzero(on[1:] != on[:-1]) + 1
    edges = t[idx]
    timing, tracking = [], []

    def window(nav, label):
        rows = [s for s in segments if s["mode"] == nav and s["phase"] == label]
        check(rows, f"missing {nav}/{label}")
        return int(rows[0]["start_ms"]) * 1000, int(rows[-1]["end_ms"]) * 1000

    for nav, number in MODES.items():
        start, end = window(nav, "neutral")[0], window(nav, "return")[1]
        samples = (t >= start) & (t < end)
        states = np.searchsorted(state["timestamp"], t[samples], side="right") - 1
        check(len(states) and states.min() >= 0 and np.all(state["nav_state"][states] == number),
              f"navigation changed in {nav}")
        for phase, high in (("ape_settle", True), ("return", False)):
            a, b = window(nav, phase)
            frame = inputs["timestamp"][(inputs["timestamp"] >= a) & (inputs["timestamp"] < b)
                                        & (aux == (2000 if high else 1000))]
            changes = idx[(edges >= a) & (edges < b)]
            check(len(frame) and len(changes) == 1 and on[changes[0]] == high, f"{nav} {phase} edge")
            i = changes[0]
            latency = (t[i] - int(frame[0])) / 1000
            check(0 <= latency <= 240, f"{nav} {phase} latency")
            timing.append(dict(flight=folder.name, mode=nav, phase=phase, delay_ms=latency,
                               roll_step=abs(sent[0, i] - sent[0, i-1]), pitch_step=abs(sent[1, i] - sent[1, i-1])))

        for controller in ("pid", "ape"):
            for j, axis in enumerate(("roll", "pitch")):
                label = f"{controller}_{axis}"
                a, b = window(nav, label)[0], window(nav, label + "_hold")[1]
                m, dm = (at >= a) & (at < b), (t >= a) & (t < b)
                check(m.any() and dm.any() and np.all(on[dm] == (controller == "ape")),
                      f"{nav} {label} wrong controller")
                sticks = inputs[f"values[{j}]"][(inputs["timestamp"] >= a) & (inputs["timestamp"] < b)]
                check(len(sticks) and sticks.min() <= 1420 and sticks.max() >= 1580, f"{nav} {label} RC pulse")
                delta = np.abs(sent[j, dm] - pid[j, dm])
                if controller == "ape":
                    check(delta.max() > .001, f"{nav} {axis} APE never influenced torque")
                check(np.ptp(ref[j, m]) > .1 and np.ptp(response[j, m]) > .05,
                      f"{nav} {label} missing attitude excitation or response")
                err = ref[j, m] - response[j, m]
                tracking.append(dict(flight=folder.name, mode=nav, controller=controller, axis=axis,
                                     rmse_deg=np.sqrt(np.mean(err**2)), peak_error_deg=np.max(np.abs(err)),
                                     peak_angle_deg=np.max(np.abs(response[j, m])),
                                     torque_rms=np.sqrt(np.mean(sent[j, dm]**2)),
                                     delta_max=delta.max(), limit_pct=100 * np.mean(delta > .0799)))

    a, b = window("posctl", "gap")
    stop = window("posctl", "inhibit")[1]
    lost = idx[(edges >= a) & (edges < b)]
    check(len(lost) == 1 and not on[lost[0]] and not on[(t >= b) & (t < stop)].any(),
          "receiver interruption did not latch PID")
    check(len(idx) == 8, "unexpected switching outside test segments")
    i = lost[0]
    last = int(inputs["timestamp"][inputs["timestamp"] <= t[i]][-1])
    timing.append(dict(flight=folder.name, mode="posctl", phase="signal_gap",
                       delay_ms=(t[i] - last) / 1000, roll_step=abs(sent[0, i] - sent[0, i-1]),
                       pitch_step=abs(sent[1, i] - sent[1, i-1])))
    return tracking, timing


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    tracking, timing = [], []
    for folder in args.folders:
        rows, edges = verify(folder)
        tracking.extend(rows)
        timing.extend(edges)
        print(f"PASS {folder.name} PID/APE across three modes, RC interruption, return to PID")
    args.out.mkdir(exist_ok=True, parents=True)
    write_csv(args.out / "tracking.csv", tracking)
    write_csv(args.out / "switching.csv", timing)


if __name__ == "__main__":
    main()
