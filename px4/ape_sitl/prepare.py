"""Build an isolated PX4 v1.16.0 tree with an opt-in gz_x500 pitch experiment."""

import argparse
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
REV = "6ea3539157ca358c70a515878b77077af7d4611d"
MODULE = Path("src/modules/mc_rate_control")
AUTO = Path("src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp")
HEADERS = ("ApeAdapter.hpp", "ApePitch.hpp", "GeneratedApe.hpp")


def git(path, *args):
    return subprocess.check_output(["git", "-C", str(path), *args], text=True).strip()


def insert(text, anchor, code):
    if text.count(anchor) != 1:
        raise ValueError(f"Unexpected PX4 source near {anchor!r}")
    return text.replace(anchor, anchor + "\n#ifdef LOOPSYM_APE_SITL\n" + code + "\n#endif")


def rate_overlay(text, *, legacy=False, pitch_only=False):
    """Update both torques together. Recognize both previous pitch-only hooks on upgrade."""
    args = "torque_setpoint, rates, angular_accel"
    if legacy or pitch_only:
        args = "torque_setpoint(1), rates, angular_accel(1)"
    call = f"""\t\t\ttorque_setpoint(1) = _loopsym.update({args}, now,
\t\t\t\t_vehicle_control_mode.flag_armed && _vehicle_control_mode.flag_control_attitude_enabled
\t\t\t\t&& !_landed && !_maybe_landed && !_param_mc_bat_scale_en.get()
\t\t\t\t&& _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);"""
    if not legacy:
        for axis, index in (("roll", 0), ("pitch", 1)):
            if pitch_only and index == 0:
                continue
            call += f"""
\t\t\tif (_loopsym.reset_{axis}_integral()) {{
\t\t\t\t_rate_control.resetIntegral({index});
\t\t\t}}"""
    s = insert(text, "\t_controller_status_pub.advertise();", "\t_loopsym.init(vtol);")
    s = insert(s, "\t\t\t\t_rate_control.update(rates, _rates_setpoint, angular_accel, dt, _maybe_landed || _landed);", call)
    return s


def landing_overlay(text):
    """Use home-relative altitude on the flat X500 test pad when no ranger exists."""
    anchor = "\tbool range_dist_available = PX4_ISFINITE(_dist_to_bottom);"
    if text.count(anchor) != 1:
        raise ValueError("Unexpected PX4 automatic landing source")
    return text.replace(anchor, anchor + """
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) && defined(__PX4_POSIX)
	const char *profile = getenv("LOOPSYM_LAND");
	const char *model = getenv("PX4_SIM_MODEL");
	if (!range_dist_available && PX4_ISFINITE(_dist_to_ground)
	    && profile && strcmp(profile, "soft") == 0
	    && model && (strcmp(model, "gz_x500") == 0 || strcmp(model, "x500") == 0)) {
		// Approach at the normal rate, taper to the PX4 crawl setpoint before contact.
		const float crawl = math::min(vertical_speed, _param_mpc_land_crwl.get());
		vertical_speed = math::interpolate(_dist_to_ground, .35f, 1.f, crawl, vertical_speed);
	}
#endif""")


def install_landing(tree):
    if git(tree, "rev-parse", "HEAD") != REV or not (tree / MODULE / "ApeAdapter.hpp").is_file():
        raise ValueError("Expected the pinned Loopsym PX4 SITL overlay")
    original = subprocess.check_output(["git", "-C", str(tree), "show", f"HEAD:{AUTO}"], text=True)
    source = tree / AUTO
    current = source.read_text()
    updated = landing_overlay(original)
    if current == updated:
        return
    if current != original:
        raise ValueError("Unrecognized automatic landing edits. Choose a new integration directory.")
    source.write_text(updated, encoding="utf-8", newline="\n")


def install_mapping(tree):
    """Expose a dedicated, unassigned switch in the isolated v1.16 parameter table."""
    rel = MODULE / "mc_rate_control_params.c"
    original = subprocess.check_output(["git", "-C", str(tree), "show", f"HEAD:{rel}"], text=True)
    path = tree / rel
    choices = "\n".join(f" * @value {i} Channel {i}" for i in range(1, 19))
    choices += "".join(f"\n * @value {18 + i} Joystick AUX {i}" for i in range(1, 7))
    updated = original + f"""
/**
 * APE roll / pitch switch
 *
 * Loopsym X500 SITL only. Assign a free calibrated channel before arming.
 * Select low then high to request APE in Stabilized, Altitude or Position.
 *
 * @min 0
 * @max 24
 * @group Radio Switches
 * @value 0 Unassigned
{choices}
 */
PARAM_DEFINE_INT32(RC_MAP_APE_SW, 0);
"""
    current = path.read_text()
    if current == updated:
        return
    if current != original:
        raise ValueError("Unrecognized rate parameter edits. Choose a new integration directory.")
    path.write_text(updated, encoding="utf-8", newline="\n")


def upgrade_overlay(tree):
    """Upgrade the known previous insertion only. Preserve unrelated user edits by refusing a mismatch."""
    if git(tree, "rev-parse", "HEAD") != REV:
        raise ValueError("Expected the pinned PX4 v1.16.0 revision")
    rel = MODULE / "MulticopterRateControl.cpp"
    original = subprocess.check_output(["git", "-C", str(tree), "show", f"HEAD:{rel}"], text=True)
    source = tree / rel
    current = source.read_text()
    updated = rate_overlay(original)
    if current == updated:
        return
    if current not in (rate_overlay(original, legacy=True), rate_overlay(original, pitch_only=True)):
        raise ValueError("Unrecognized rate controller edits. Choose a new integration directory.")
    source.write_text(updated, encoding="utf-8", newline="\n")


def overlay(tree):
    """Only applied to a new checkout. Validate anchors before writing."""
    folder = tree / MODULE
    cmake = folder / "CMakeLists.txt"
    header = folder / "MulticopterRateControl.hpp"
    source = folder / "MulticopterRateControl.cpp"
    c = cmake.read_text()
    if "MODULE modules__mc_rate_control" not in c or "LOOPSYM_APE_SITL" in c:
        raise ValueError("Expected an unmodified mc_rate_control module")
    c += """
if(PX4_CONFIG STREQUAL "px4_sitl_default")
    target_compile_definitions(modules__mc_rate_control PRIVATE LOOPSYM_APE_SITL)
endif()
"""
    h = insert(header.read_text(), "#include <uORB/Subscription.hpp>", '#include "ApeAdapter.hpp"')
    h = insert(h, "private:", "\tloopsym::ApeAdapter _loopsym{};")
    s = rate_overlay(source.read_text())
    for name in HEADERS:
        with (folder / name).open("x", encoding="utf-8", newline="\n") as f:
            f.write((HERE / name).read_text(encoding="utf-8"))
    for path, value in ((cmake, c), (header, h), (source, s)):
        path.write_text(value, encoding="utf-8", newline="\n")


def share_submodules(src, dst):
    """Use cached modules, nested ones included (mavlink/pymavlink), if the pinned revision is available."""
    if not (dst / ".gitmodules").exists():
        return
    # Exit status 1 means no submodule paths.
    entries = subprocess.run(["git", "-C", str(dst), "config", "-f", ".gitmodules", "--get-regexp",
                              r"^submodule\..*\.path$"], capture_output=True, text=True).stdout
    for entry in entries.splitlines():
        _, rel = entry.split(None, 1)
        local = src / rel
        if (local / ".git").exists():
            commit = git(dst, "rev-parse", f"HEAD:{rel}")
            if subprocess.run(["git", "-C", str(local), "cat-file", "-e", commit],
                              stderr=subprocess.DEVNULL).returncode == 0:
                git(dst, "submodule", "init", "--", rel)
                git(dst, "clone", "--shared", "--no-checkout", str(local), str(dst / rel))
                git(dst / rel, "checkout", "--detach", commit)
                share_submodules(local, dst / rel)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Local PX4-Autopilot repository with the v1.16.0 commit")
    parser.add_argument("destination", type=Path, help="New directory on the Ubuntu filesystem")
    parser.add_argument("--upgrade", action="store_true", help="Upgrade an existing v1.16 SITL rate hook only")
    parser.add_argument("--landing", action="store_true", help="Install the optional flat-pad X500 landing hook")
    args = parser.parse_args()
    src, dst = args.source.resolve(), args.destination.resolve()
    if args.upgrade and dst != src and src not in dst.parents:
        upgrade_overlay(dst)
        install_mapping(dst)
        if args.landing:
            install_landing(dst)
        print(f"Checked SITL hook at {dst}. Sync the three Loopsym headers before running.")
        return
    if dst.exists() or src in dst.parents:
        parser.error("Choose a new directory outside the existing PX4 checkout.")
    if git(src, "cat-file", "-t", REV) != "commit":
        parser.error("Missing PX4 v1.16.0 commit")
    # Borrow local objects, leaving the source tree, its index and remotes intact.
    subprocess.run(["git", "clone", "--shared", "--no-checkout", str(src), str(dst)], check=True)
    git(dst, "checkout", "--detach", REV)
    share_submodules(src, dst)
    overlay(dst)
    install_mapping(dst)
    if args.landing:
        install_landing(dst)
    print(f"Prepared {dst} at {REV}. Keep the source checkout available.")


if __name__ == "__main__":
    main()
