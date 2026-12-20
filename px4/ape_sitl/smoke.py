"""Linux only. Verify X500, mode and live uORB samples, without arming."""

import os
from pathlib import Path
import pty
import re
import select
import signal
import time


def main():
    if os.environ.get("LOOPSYM_APE_MODE") != "shadow":
        raise SystemExit("Use run.sh in smoke mode")
    log = Path("build/loopsym-smoke.log")
    child, master = pty.fork()
    if child == 0:
        os.execlp("make", "make", "-j2", "px4_sitl", "gz_x500")

    end = time.monotonic() + 180
    output = ""
    queried = False
    ok = False
    try:
        with log.open("wb") as f:
            while time.monotonic() < end:
                if not select.select([master], [], [], 1)[0]:
                    continue
                try:
                    block = os.read(master, 8192)
                except OSError:
                    break
                if not block:
                    break
                f.write(block)
                f.flush()
                output += block.decode(errors="replace")
                output = re.sub(r"\x1b\[[0-9;]*[a-zA-Z]", "", output)[-100000:]
                if (not queried and "pxh>" in output and "LOOPSYM_APE mode=shadow" in output
                        and "LOOPSYM_APE sample_dv=" in output
                        and "model: x500_" in output):
                    os.write(master, b"listener vehicle_attitude -n 2\n")
                    queried = True
                    output = ""
                if queried and len(set(re.findall(r"timestamp_sample:\s*([1-9]\d*)", output))) >= 2:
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
    if not ok:
        print(output[-1800:])
        raise SystemExit(f"Incomplete startup or missing samples. Check {log}")
    print(f"PASS gz_x500, shadow, generated derivative, two distinct attitude samples. No arming. Log in {log}")


if __name__ == "__main__":
    main()
