"""Linux SITL only. One scripted gz_x500 flight: takeoff, hover, 3 m north and back, land.

Same scenario for every LOOPSYM_APE_MODE so the ULogs compare. Run through run.sh ... <mode> fly.
"""

import csv
import math
import os
from pathlib import Path
import pty
import re
import select
import signal
import shutil
import time

from pymavlink import mavutil

from smoke import stop_gazebo

STEP_M = 3.0   # north reposition, gives a pitch excursion well inside the adapter's 10 deg limit
SPEED = 1.0    # m/s ground speed for the reposition
HOVER_S = 10.0
HOLD_S = 15.0


def shutdown(child, master):
    try:
        os.write(master, b"shutdown\n")
    except OSError:
        pass
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        for _ in range(50):
            if os.waitpid(child, os.WNOHANG)[0]:
                child = 0
                break
            time.sleep(.1)
        if not child:
            break
        try:
            os.killpg(child, sig)
        except ProcessLookupError:
            break
    if child:
        os.waitpid(child, 0)
    os.close(master)
    stop_gazebo()


def main():
    mode = os.environ.get("LOOPSYM_APE_MODE", "off")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    log = Path(f"build/loopsym-flight-{mode}-{stamp}.log")
    monitor = None
    if os.environ.get("LOOPSYM_CONTACT_DIR"):
        from contact import prepare, Recorder
        monitor = prepare()
    exercise = mode == "switch"
    channel = int(os.environ.get("LOOPSYM_RC_CHANNEL", "6")) if exercise else 0
    if exercise and not 5 <= channel <= 24:
        raise SystemExit("Use RC 5..18 or joystick AUX 1..6 (19..24) for the scripted flight")
    joystick = channel > 18
    accelerated = os.environ.get("LOOPSYM_FAST") == "1"
    if accelerated and not monitor:
        raise SystemExit("Fast mode needs the contact test world")
    child, master = pty.fork()
    if child == 0:
        # Full-rate rate loop, actuator and debug_array (LOOPSYM record) topics in the ULog; no GCS link needed.
        os.environ.update(PX4_PARAM_SDLOG_PROFILE="57", PX4_PARAM_NAV_DLL_ACT="0")
        if exercise:
            # Only scripted fly uses synthetic channel assignments. Interactive
            # switch mode uses the operator's normal PX4 mappings.
            os.environ.update(PX4_PARAM_COM_RC_IN_MODE="1" if joystick else "0", PX4_PARAM_RC_CHAN_CNT="18",
                              PX4_PARAM_RC_MAP_ROLL="1", PX4_PARAM_RC_MAP_PITCH="2",
                              PX4_PARAM_RC_MAP_THROTTLE="3", PX4_PARAM_RC_MAP_YAW="4",
                              PX4_PARAM_RC_MAP_FLTMODE="0", PX4_PARAM_RC_MAP_APE_SW=str(channel))
        if accelerated:
            from contact import start_server
            start_server(monitor[0])
        os.execlp("make", "make", "-j2", "px4_sitl", "gz_x500")

    out = ""
    events = []
    mav = None
    recorder = None
    sim_ms = None

    sticks = None
    rc_last = -100
    segments = []

    def pump(seconds):
        nonlocal out, sim_ms, rc_last
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if mav is not None:
                # Fail the run and enter the shutdown handler on loss of attitude control.
                while True:
                    att = mav.recv_match(type=["ATTITUDE", "GLOBAL_POSITION_INT"], blocking=False)
                    if att is None:
                        break
                    if att.get_type() == "GLOBAL_POSITION_INT":
                        if monitor and abs(att.relative_alt) > 6000:
                            raise SystemExit("Aborted SITL flight: outside X500 height envelope")
                        continue
                    sim_ms = att.time_boot_ms
                    if not all(math.isfinite(x) and abs(x) < math.radians(35) for x in (att.pitch, att.roll)):
                        raise SystemExit("Aborted SITL flight: excessive tilt or nonfinite attitude")
                if sticks and sim_ms is not None and sim_ms - rc_last >= 15:
                    roll, pitch, aux = sticks
                    if joystick:
                        # MANUAL_CONTROL uses normalized axes and extension bits 2..7.
                        mav.mav.manual_control_send(mav.target_system, 2*pitch, 2*roll, 500, 0, 0,
                                                    enabled_extensions=1 << (channel - 17),
                                                    **{f"aux{channel-18}": 2*(aux-1500)})
                    else:
                        values = [1500] * 18
                        values[0] += roll
                        values[1] += pitch
                        values[channel - 1] = aux
                        mav.mav.rc_channels_override_send(mav.target_system, mav.target_component, *values)
                    rc_last = sim_ms
            if select.select([master], [], [], .004 if accelerated or exercise else .1)[0]:
                block = os.read(master, 8192)
                if not block:
                    raise SystemExit("PX4 exited")
                f.write(block)
                f.flush()
                out = re.sub(r"\x1b\[[0-9;]*[a-zA-Z]", "", out + block.decode(errors="replace"))[-400000:]

    def hold(seconds):
        if not accelerated:
            return pump(seconds)
        if sim_ms is None:
            raise SystemExit("Missing simulated time")
        target = sim_ms + 1000 * seconds
        end = time.monotonic() + 2 * seconds + 5
        while sim_ms < target:
            if time.monotonic() >= end:
                raise SystemExit("Stopped simulated clock")
            pump(.005)

    def wait(pattern, seconds, after=0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            m = re.search(pattern, out[after:])
            if m:
                return m
            pump(.5)
        raise SystemExit(f"Timeout waiting for {pattern!r}")

    def send(line):
        os.write(master, (line + "\n").encode())
        pump(.4 if accelerated else 1.5)

    def mark(name):
        events.append((name, time.monotonic()))
        print(f"{name} at {time.strftime('%H:%M:%S')}", flush=True)

    def manual_test():
        nonlocal sticks

        def segment(name, seconds, aux, roll=0, pitch=0):
            nonlocal sticks
            sticks = (roll, pitch, aux) if aux else None
            start_ms = sim_ms
            hold(seconds)
            segments.append((nav, name, start_ms, sim_ms, aux, roll, pitch, channel))

        sticks = (0, 0, 1000)
        hold(1)
        for nav in ("posctl", "altctl", "stabilized"):
            mark(nav)
            send("commander mode " + nav)
            segment("neutral", .8, 1000)
            for selection, pwm in (("pid", 1000), ("ape", 2000)):
                segment(selection + "_settle", 1.0, pwm)
                for axis in ("roll", "pitch"):
                    for sign in (1, -1):
                        value = sign * 80
                        segment(selection + "_" + axis, .45, pwm, **{axis: value})
                    segment(selection + "_" + axis + "_hold", .9, pwm)
            segment("return", .8, 1000)
            if nav == "posctl":
                # Release on missing receiver frames without provoking COM_RC_LOSS_T.
                segment("reselect", .45, 2000)
                segment("refresh", .08, 1900)
                segment("gap", .26, 0)
                segment("inhibit", .50, 2000)
                segment("low", .50, 1000)
        send("commander mode posctl")
        hold(2)

    ok = False
    try:
        with log.open("wb") as f:
            wait(r"model: x500_", 180)
            wait(rf"LOOPSYM_APE mode={mode}\b", 60)
            touch = os.environ.get("LOOPSYM_TOUCH_FILTER", "0")
            if touch != "0":
                wait(rf"LOOPSYM_TOUCH_FILTER={touch}\b", 10)
            ulog = wait(r"Opened full log file: \./(log/\S+\.ulg)", 60).group(1)
            wait(r"home set", 60)
            pump(2 if accelerated else 5)
            mav = mavutil.mavlink_connection("udpin:127.0.0.1:14540")
            if mav.wait_heartbeat(timeout=30) is None:
                raise SystemExit("Missing local SITL heartbeat")
            for _ in range(20):
                start = len(out)
                send("commander takeoff")
                pump(.8 if accelerated else 3)
                if re.search(r"Armed by|Takeoff detected", out[start:]):
                    break
            wait(r"Takeoff detected", 30)
            mark("takeoff")
            hold(12)
            mark("hover")
            hold(HOVER_S)
            pos = mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
            if pos is None:
                raise SystemExit("Missing SITL position")
            lat, lon = pos.lat * 1e-7, pos.lon * 1e-7
            for name, dlat in (("north", STEP_M), ("back", 0.0)):
                mav.mav.command_int_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_FRAME_GLOBAL,
                                         mavutil.mavlink.MAV_CMD_DO_REPOSITION, 0, 0, SPEED, 1, 0, math.nan,
                                         int((lat + math.degrees(dlat / 6378137.0)) * 1e7), int(lon * 1e7), math.nan)
                mark(name)
                hold(HOLD_S)
            # Importing Gazebo bindings and subscribing can take >300 ms of
            # simulated time at 4x. Do this before starting the RC stream.
            if monitor:
                recorder = Recorder(*monitor)
            if exercise:
                manual_test()
            start = len(out)
            send("commander land")
            mark("land")
            wait(r"Landing detected", 60, start)
            wait(r"Disarmed", 30, start)
            mark("disarmed")
            hold(2)
            ok = True
    finally:
        try:
            if recorder:
                recorder.close()
        finally:
            shutdown(child, master)
    t0 = events[0][1] if events else 0
    print("events " + " ".join(f"{n}={t - t0:.1f}" for n, t in events))
    if not ok:
        print(out[-2500:])
        raise SystemExit(f"Flight incomplete. Check {log}")
    if exercise:
        events_path = monitor[0] / "segments.csv" if monitor else log.with_suffix(".csv")
        with events_path.open("x", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(["mode", "phase", "start_ms", "end_ms", "aux_pwm", "roll", "pitch", "channel"])
            writer.writerows(segments)
    if monitor:
        folder = monitor[0]
        shutil.copy2(Path("build/px4_sitl_default/rootfs") / ulog, folder / "flight.ulg")
        shutil.copy2(log, folder / "px4.log")
        if not recorder or not recorder.first.is_file():
            raise SystemExit(f"No Gazebo contact samples in {folder}")
        if exercise:
            from verify_switch import verify, write_csv
            tracking, timing = verify(folder)
            write_csv(folder / "tracking.csv", tracking)
            write_csv(folder / "switching.csv", timing)
            print(f"Verified RC selection, tracking and signal gap in {folder}")
    print(f"PASS mode={mode} ulog=build/px4_sitl_default/rootfs/{ulog} console={log}")


if __name__ == "__main__":
    if os.environ.get("LOOPSYM_CONTACT_DIR"):
        from contact import logging_topics
        with logging_topics():
            main()
    else:
        main()
