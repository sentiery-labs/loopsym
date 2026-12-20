"""Linux only. Verify X500, mode and live uORB samples, without arming."""

import os
from pathlib import Path
import pty
import re
import select
import signal
import time


def stop_gazebo():
    """PX4 leaves its gz server running after shutdown. Stop only ours, matched by GZ_PARTITION."""
    tag = f"GZ_PARTITION={os.environ.get('GZ_PARTITION', '')}".encode()
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            if b"gz" in (proc / "cmdline").read_bytes() and tag in (proc / "environ").read_bytes().split(b"\0"):
                os.kill(int(proc.name), signal.SIGTERM)
        except (OSError, ProcessLookupError):
            pass


def main():
    if os.environ.get("LOOPSYM_APE_MODE") != "shadow":
        raise SystemExit("Use run.sh in smoke mode")
    log = Path("build/loopsym-smoke.log")
    child, master = pty.fork()
    if child == 0:
        os.execlp("make", "make", "-j2", "px4_sitl", "gz_x500")

    end = time.monotonic() + 180
    output = ""
    queried = 0
    asked = 0.
    ok = False
    try:
        with log.open("wb") as f:
            while time.monotonic() < end:
                ready = select.select([master], [], [], .5)[0]
                try:
                    block = os.read(master, 8192) if ready else b""
                except OSError:
                    break
                if ready and not block:
                    break
                f.write(block)
                f.flush()
                output += block.decode(errors="replace")
                output = re.sub(r"\x1b\[[0-9;]*[a-zA-Z]", "", output)[-100000:]
                samples = set(re.findall(r"timestamp_sample:\s*([1-9]\d*)", output))
                # v1.16 SITL listener -n 2 never wakes for the second sample, and a running listener
                # may swallow console input and quit early: ask for one sample at a time, retrying.
                if (queried < 10 and time.monotonic() - asked > 1.5 and "pxh>" in output
                        and "LOOPSYM_APE mode=shadow" in output and "LOOPSYM_APE sample_dv=" in output
                        and "model: x500_" in output):
                    os.write(master, b"listener vehicle_attitude -n 1\n")
                    queried += 1
                    asked = time.monotonic()
                if len(samples) >= 2:
                    ok = True
                    break
    finally:
        try:
            os.write(master, b"shutdown\n")
        except OSError:
            pass
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            for _ in range(30):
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
    if not ok:
        print(output[-1800:])
        raise SystemExit(f"Incomplete startup or missing samples. Check {log}")
    print(f"PASS gz_x500, shadow, generated derivative, two distinct attitude samples. No arming. Log in {log}")


if __name__ == "__main__":
    main()
