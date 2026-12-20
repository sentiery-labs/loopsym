"""Linux SITL only. One scripted gz_x500 flight: takeoff, hover, 3 m north and back, land.

Same scenario for every LOOPSYM_APE_MODE so the ULogs compare. Run through run.sh ... <mode> fly.
"""

import math
import os
from pathlib import Path
import pty
import re
import select
import signal
import time

from pymavlink import mavutil

from smoke import stop_gazebo

STEP_M = 3.0   # north reposition, gives a pitch excursion well inside the adapter's 10 deg limit
SPEED = 1.0    # m/s ground speed for the reposition
HOVER_S = 10.0
HOLD_S = 15.0


def main():
    mode = os.environ.get("LOOPSYM_APE_MODE", "off")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    log = Path(f"build/loopsym-flight-{mode}-{stamp}.log")
    child, master = pty.fork()
    if child == 0:
        # Full-rate rate loop, actuator and debug_array (LOOPSYM record) topics in the ULog; no GCS link needed.
        os.environ.update(PX4_PARAM_SDLOG_PROFILE="57", PX4_PARAM_NAV_DLL_ACT="0")
        os.execlp("make", "make", "-j2", "px4_sitl", "gz_x500")

    out = ""
    events = []
    mav = None

    def pump(seconds):
        nonlocal out
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if mav is not None:
                # Fail the run and enter the shutdown handler on loss of attitude control.
                while True:
                    att = mav.recv_match(type="ATTITUDE", blocking=False)
                    if att is None:
                        break
                    if not all(math.isfinite(x) and abs(x) < math.radians(35) for x in (att.pitch, att.roll)):
                        raise SystemExit("Aborted SITL flight: excessive tilt or nonfinite attitude")
            if select.select([master], [], [], .1)[0]:
                block = os.read(master, 8192)
                if not block:
                    raise SystemExit("PX4 exited")
                f.write(block)
                f.flush()
                out = re.sub(r"\x1b\[[0-9;]*[a-zA-Z]", "", out + block.decode(errors="replace"))[-400000:]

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
        pump(1.5)

    def mark(name):
        events.append((name, time.monotonic()))
        print(f"{name} at {time.strftime('%H:%M:%S')}", flush=True)

    ok = False
    try:
        with log.open("wb") as f:
            wait(r"model: x500_", 180)
            wait(rf"LOOPSYM_APE mode={mode}\b", 60)
            ulog = wait(r"Opened full log file: \./(log/\S+\.ulg)", 60).group(1)
            wait(r"home set", 60)
            pump(5)
            mav = mavutil.mavlink_connection("udpin:127.0.0.1:14540")
            if mav.wait_heartbeat(timeout=30) is None:
                raise SystemExit("Missing local SITL heartbeat")
            for _ in range(20):
                start = len(out)
                send("commander takeoff")
                pump(3)
                if re.search(r"Armed by|Takeoff detected", out[start:]):
                    break
            wait(r"Takeoff detected", 30)
            mark("takeoff")
            pump(12)
            mark("hover")
            pump(HOVER_S)
            pos = mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
            if pos is None:
                raise SystemExit("Missing SITL position")
            lat, lon = pos.lat * 1e-7, pos.lon * 1e-7
            for name, dlat in (("north", STEP_M), ("back", 0.0)):
                mav.mav.command_int_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_FRAME_GLOBAL,
                                         mavutil.mavlink.MAV_CMD_DO_REPOSITION, 0, 0, SPEED, 1, 0, math.nan,
                                         int((lat + math.degrees(dlat / 6378137.0)) * 1e7), int(lon * 1e7), math.nan)
                mark(name)
                pump(HOLD_S)
            start = len(out)
            send("commander land")
            mark("land")
            wait(r"Landing detected", 60, start)
            wait(r"Disarmed", 30, start)
            mark("disarmed")
            pump(2)
            ok = True
    finally:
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
    t0 = events[0][1] if events else 0
    print("events " + " ".join(f"{n}={t - t0:.1f}" for n, t in events))
    if not ok:
        print(out[-2500:])
        raise SystemExit(f"Flight incomplete. Check {log}")
    print(f"PASS mode={mode} ulog=build/px4_sitl_default/rootfs/{ulog} console={log}")


if __name__ == "__main__":
    main()
