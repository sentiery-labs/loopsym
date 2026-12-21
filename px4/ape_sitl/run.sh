#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
src=${1:-"$HOME/PX4-Autopilot"}
dst=${2:-"$HOME/loopsym-px4-116"}
mode=${3:-smoke}
fly=${4:-}
case "$mode" in
    smoke|off|shadow|pitch|switch) ;;
    *) echo 'Choose smoke, off, shadow, pitch or switch.' >&2; exit 2 ;;
esac
if [[ "$mode" == switch ]]; then
    export LOOPSYM_APE_TUNED=1
    if [[ "$fly" == fly ]]; then
        export MAVLINK20=1
    fi
    if [[ "$fly" == fly && -z "${LOOPSYM_CONTACT_DIR:-}" ]]; then
        export LOOPSYM_CONTACT_DIR="$PWD/results/ape-sitl-switch-$(date +%Y%m%d-%H%M%S)-$$"
    fi
fi
if [[ "${LOOPSYM_TOUCH_FILTER:-0}" == 2 ]]; then
    if [[ "${LOOPSYM_LAND:-soft}" != soft ]]; then
        echo 'Two-axis touchdown damping requires LOOPSYM_LAND=soft.' >&2; exit 2
    fi
    export LOOPSYM_LAND=soft
    export PX4_PARAM_MPC_LAND_CRWL=0.10 PX4_PARAM_LNDMC_Z_VEL_MAX=0.08
fi
case "${LOOPSYM_LAND:-stock}" in
    stock|soft) ;;
    *) echo 'LOOPSYM_LAND must be stock or soft.' >&2; exit 2 ;;
esac
if [[ -n "${LOOPSYM_CONTACT_DIR:-}" ]]; then
    export LOOPSYM_CONTACT_DIR="$(realpath -m -- "$LOOPSYM_CONTACT_DIR")"
fi
if [[ "${LOOPSYM_TOUCH_FILTER:-0}" != 0 ]]; then
    if [[ ! "$LOOPSYM_TOUCH_FILTER" =~ ^[12]$ || ! "$mode" =~ ^(pitch|switch)$ || "${LOOPSYM_APE_GATE:-${LOOPSYM_APE_TUNED:-0}}" != 1 ]]; then
        echo 'Touchdown filtering requires pitch or switch mode and the X500 height gate.' >&2; exit 2
    fi
fi

uname -sm
grep '^PRETTY_NAME=' /etc/os-release
df -h "$HOME"
for tool in git python3 g++ make cmake ninja gz; do
    command -v "$tool" || { echo "Missing $tool" >&2; exit 2; }
done
gz sim --versions
git -C "$src" rev-parse --verify '6ea3539157ca358c70a515878b77077af7d4611d^{commit}'
if [[ ! -e "$dst" ]]; then
    python3 "$here/prepare.py" "$src" "$dst" --landing
fi
cd -- "$dst"
[[ $(git rev-parse HEAD) == 6ea3539157ca358c70a515878b77077af7d4611d ]] || exit 2
module=src/modules/mc_rate_control
if [[ "${LOOPSYM_LAND:-stock}" == soft ]] && ! grep -q 'getenv("LOOPSYM_LAND")' src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp; then
    echo "Landing hook missing. Run python3 $here/prepare.py $src $dst --upgrade --landing." >&2
    exit 2
fi
grep -q 'LOOPSYM_APE_SITL' "$module/CMakeLists.txt"
grep -q '_loopsym.update' "$module/MulticopterRateControl.cpp"
if ! grep -q 'PARAM_DEFINE_INT32(RC_MAP_APE_SW, 0)' "$module/mc_rate_control_params.c" || ! grep -q '_loopsym.reset_roll_integral()' "$module/MulticopterRateControl.cpp"; then
    echo "Old SITL hook. Run python3 $here/prepare.py $src $dst --upgrade and sync the three headers." >&2
    exit 2
fi
for file in ApePitch.hpp ApeAdapter.hpp GeneratedApe.hpp; do
    cmp "$here/$file" "$module/$file"
done
mkdir -p build
g++ -std=c++14 -Wall -Wextra -Werror "$here/test_pitch.cpp" -o build/loopsym-test-pitch
./build/loopsym-test-pitch
export HEADLESS=1
export GZ_PARTITION="loopsym-ape-$$"
export PX4_SIM_MODEL=gz_x500
export CMAKE_BUILD_PARALLEL_LEVEL=2
# Ubuntu 22.04 jsoncpp config fails under CMake 4 (e.g. pip cmake) without this; ignored by CMake 3.
export CMAKE_POLICY_VERSION_MINIMUM=3.5
make -j2 px4_sitl_default
# PX4 saves PX4_PARAM_* overrides at shutdown. Keep the scripted radio
# assignments and the two-axis crawl profile local to this integration run.
if [[ ( "$mode" == switch && "$fly" == fly ) || "${LOOPSYM_TOUCH_FILTER:-0}" == 2 ]]; then
    rootfs="$PWD/build/px4_sitl_default/rootfs"
    saved=$(mktemp -d "$PWD/build/loopsym-params.XXXXXXXX")
    for file in parameters.bson parameters_backup.bson; do
        if [[ -f "$rootfs/$file" ]]; then cp -p "$rootfs/$file" "$saved/"; fi
    done
    restore_loopsym_parameters() {
        for file in parameters.bson parameters_backup.bson; do
            if [[ -f "$saved/$file" ]]; then
                mv -f "$saved/$file" "$rootfs/$file"
            else
                rm -f "$rootfs/$file"
            fi
        done
        rmdir "$saved"
    }
    trap restore_loopsym_parameters EXIT
fi
if [[ "$mode" == smoke ]]; then
    export LOOPSYM_APE_MODE=shadow
    python3 "$here/smoke.py"
else
    export LOOPSYM_APE_MODE="$mode"
    if [[ "$fly" == fly ]]; then
        python3 "$here/flight.py"
    else
        make -j2 px4_sitl gz_x500
    fi
fi
