#!/usr/bin/env bash
# Configure an already-copied ARM64 Booster T1 robot checkout. Never transfers project files.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
deps="${T1_DEPS_DIR:-$HOME/.local/share/t1-deploy/$(uname -m)}"
cache="${T1_CACHE_DIR:-$HOME/.cache/t1-deploy/robot-arm64}"
booster_sdk_dir="${BOOSTER_SDK_DIR:-}"
jobs=4
deps_only=0
verify_camera=0
install_system_deps=1
offline=0
usage() {
    cat <<'HELP'
Usage: bash scripts/setup_robot.sh [options]
  --offline               Disable dependency downloads and apt-get
  --cache DIR             Dependency download/offline cache (default: ~/.cache/t1-deploy/robot-arm64)
  --booster-sdk DIR       Path to booster_robotics_sdk (or set BOOSTER_SDK_DIR / install to /usr/local)
  --jobs N                Parallel build jobs (default: 4)
  --deps-only             Prepare and verify dependencies without building controllers
  --verify-camera         Test native C++ depth capture; no robot controller is started
  --install-system-deps   Install missing Ubuntu build packages (default)
  --no-system-deps        Check dependencies without invoking apt-get
  --help                  Show this help
Missing dependencies are downloaded automatically; --offline requires installed
dependencies or an offline cache. Dependencies persist outside the checkout in
~/.local/share/t1-deploy/aarch64 (override with T1_DEPS_DIR).
GitHub dependencies use mirrors with automatic fallback (override with T1_GITHUB_MIRROR).
Online pip installs use Tsinghua PyPI by default (override with T1_PIP_INDEX_URL or PIP_INDEX_URL).
Copy the project yourself before running. No SSH, SCP, rsync,
robot motion, time changes, system glibc replacement, or auto-start is performed.
HELP
}
while (($#)); do
    case "$1" in
        --offline) offline=1; shift ;;
        --cache) [[ $# -ge 2 ]] || { usage; exit 2; }; cache="$2"; shift 2 ;;
        --booster-sdk) [[ $# -ge 2 ]] || { usage; exit 2; }; booster_sdk_dir="$2"; shift 2 ;;
        --jobs) [[ $# -ge 2 && "$2" =~ ^[1-9][0-9]*$ ]] || { usage; exit 2; }; jobs="$2"; shift 2 ;;
        --deps-only) deps_only=1; shift ;;
        --verify-camera) verify_camera=1; shift ;;
        --install-system-deps) install_system_deps=1; shift ;;
        --no-system-deps) install_system_deps=0; shift ;;
        --help|-h) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage; exit 2 ;;
    esac
done
[[ "$(uname -m)" == aarch64 ]] || { echo 'This script targets Linux ARM64/aarch64 onboard computers.' >&2; exit 1; }
if ((offline)); then install_system_deps=0; fi
source "$root/scripts/robot_online_deps.sh"
cache_verified=0
require_cache() {
    if ((cache_verified)); then return; fi
    [[ -f "$cache/SHA256SUMS" ]] || {
        echo "Missing offline cache: $cache. Copy it to prepare missing dependencies; installed dependencies are retained outside the checkout." >&2
        exit 1
    }
    cache="$(cd -- "$cache" && pwd)"
    (cd "$cache" && sha256sum -c SHA256SUMS)
    cache_verified=1
}
if ((install_system_deps)); then
    required=(python3 ffmpeg curl git ca-certificates build-essential cmake libboost-dev libyaml-cpp-dev libopencv-dev libusb-1.0-0-dev libssl-dev pkg-config)
    missing=()
    for package in "${required[@]}"; do
        if ! dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -q 'install ok installed'; then missing+=("$package"); fi
    done
    if ((${#missing[@]})); then
        echo "Installing missing system packages: ${missing[*]}"
        privilege=()
        if ((EUID != 0)); then privilege=(sudo); fi
        "${privilege[@]}" apt-get update
        "${privilege[@]}" apt-get install -y "${missing[@]}"
    else
        echo 'System build packages already installed; skipping apt-get.'
    fi
fi
for tool in python3 gcc g++ cmake make tar dpkg-deb sha256sum; do
    command -v "$tool" >/dev/null || { echo "Missing $tool. Install build tools or rerun with --install-system-deps." >&2; exit 1; }
done
# Do not replace a controller binary while an operator is using it.
python3 - "$root" <<'PY'
import os, pathlib, sys
root = pathlib.Path(sys.argv[1]).resolve()
for process in pathlib.Path('/proc').iterdir():
    if not process.name.isdigit():
        continue
    try:
        executable = pathlib.Path(os.readlink(str(process / 'exe')).removesuffix(' (deleted)') if hasattr(str, 'removesuffix') else os.readlink(str(process / 'exe')).replace(' (deleted)', ''))
    except (OSError, PermissionError):
        continue
    if executable.name in ('t1_dwaq', 't1_parkour', 't1_hybrid') and root in executable.parents:
        raise SystemExit('Controller is running (PID {}). Exit it before setup.'.format(process.name))
PY
mkdir -p "$deps/setup-logs" "$cache"
deps="$(cd -- "$deps" && pwd)"
cache="$(cd -- "$cache" && pwd)"
extract() {
    local archive="$1" destination="$2" sentinel="$3"
    if [[ ! -e "$sentinel" ]]; then
        if [[ -f "$cache/$archive" && -f "$cache/SHA256SUMS" ]]; then
            require_cache
            mkdir -p "$destination"
            tar --warning=no-timestamp -xzf "$cache/$archive" -C "$destination"
        elif ((offline)); then
            echo "Missing offline dependency: $cache/$archive" >&2; exit 1
        else
            online_native "$archive" "$destination"
        fi
    fi
}
extract cpython-arm64.tar.gz "$deps/runtime" "$deps/runtime/python/bin/python3"
extract onnxruntime-1.18.1-arm64.tar.gz "$deps/onnxruntime" "$deps/onnxruntime/lib/libonnxruntime.so"
if [[ -z "$booster_sdk_dir" ]]; then
    for cand in "$root/../booster_robotics_sdk" "$deps/booster-robotics-sdk" /usr/local; do
        if [[ -f "$cand/include/booster/robot/channel/channel_factory.hpp" &&
              ( -f "$cand/lib/aarch64/libbooster_robotics_sdk.a" || -f "$cand/lib/libbooster_robotics_sdk.a" ) ]]; then
            booster_sdk_dir="$cand"
            break
        fi
    done
fi
if [[ -z "$booster_sdk_dir" ]]; then
    extract booster-robotics-sdk-arm64.tar.gz "$deps/booster-robotics-sdk" \
        "$deps/booster-robotics-sdk/include/booster/robot/channel/channel_factory.hpp"
    booster_sdk_dir="$deps/booster-robotics-sdk"
fi
if [[ ! -e "$deps/glibc-2.35/lib/aarch64-linux-gnu/ld-linux-aarch64.so.1" ]]; then
    if [[ -f "$cache/libc6_2.35-0ubuntu3.15_arm64.deb" && -f "$cache/SHA256SUMS" ]]; then
        require_cache
        mkdir -p "$deps/glibc-2.35"
        dpkg-deb -x "$cache/libc6_2.35-0ubuntu3.15_arm64.deb" "$deps/glibc-2.35"
    elif ((offline)); then
        echo 'Missing private glibc in offline cache.' >&2; exit 1
    else
        online_glibc
    fi
fi
if [[ ! -x "$deps/python/bin/python3" ]]; then "$deps/runtime/python/bin/python3" -m venv "$deps/python"; fi
python="$deps/python/bin/python3"
"$python" -c 'import sys; assert sys.version_info[:2] == (3, 10), "Expected project Python 3.10"'
if [[ ! -e "$deps/python/lib/libpython3.10.so.1.0" ]]; then
    ln -s ../../runtime/python/lib/libpython3.10.so.1.0 "$deps/python/lib/libpython3.10.so.1.0"
fi
cp "$root/apps/realsense/python3-realsense.sh" "$deps/python/bin/python3-realsense"
chmod +x "$deps/python/bin/python3-realsense"
if ((offline)); then
    pip_source=(--no-index --find-links="$cache")
else
    pip_source=(--index-url "${T1_PIP_INDEX_URL:-${PIP_INDEX_URL:-https://pypi.tuna.tsinghua.edu.cn/simple}}")
fi
python_packages=('pip==25.0.1' 'setuptools==75.9.1' 'wheel==0.48.0'
    'numpy==1.26.4' 'rich-click==1.9.9' 'opencv-python-headless==4.11.0.86' 'pyrealsense2==2.55.1.6486')
if ! "$python" - "${python_packages[@]}" <<'PYTHON'
import importlib.metadata as metadata
import sys
for requirement in sys.argv[1:]:
    name, version = requirement.split('==')
    try:
        if metadata.version(name) != version:
            sys.exit(1)
    except metadata.PackageNotFoundError:
        sys.exit(1)
PYTHON
then
    if ((offline)); then require_cache; fi
    "$deps/python/bin/python3-realsense" -m pip install "${pip_source[@]}" "${python_packages[@]}"
else
    echo 'Pinned Python packages already installed; skipping pip install.'
fi
if ! "$python" -c 'import booster_robotics_sdk_python' 2>/dev/null; then
    "$python" -m pip install "${pip_source[@]}" booster_robotics_sdk_python \
        > "$deps/setup-logs/booster-sdk-python.log" 2>&1 || {
        tail -n 45 "$deps/setup-logs/booster-sdk-python.log"
        echo 'Warning: booster_robotics_sdk_python installation failed; install it manually before running ./t1 monitor.' >&2
    }
else
    echo 'Booster Python SDK already installed; skipping installation.'
fi
"$deps/python/bin/python3-realsense" -c 'import cv2,pyrealsense2; print("Camera dependencies and private glibc OK")'
"$python" -m pip freeze > "$deps/setup-logs/python-packages.txt"
ensure_native_camera
if ((!deps_only)); then
    cmake -S "$root" -B "$root/build" -DCMAKE_BUILD_TYPE=Release \
        -DT1_REQUIRE_REALSENSE=ON \
        -DT1_DEPS_DIR="$deps" \
        -DCMAKE_PREFIX_PATH="$deps/realsense" \
        -DONNXRUNTIME_ROOT="$deps/onnxruntime" \
        -DBOOSTER_SDK_DIR="$booster_sdk_dir" \
        -DCMAKE_INSTALL_PREFIX="$root/install"
    cmake --build "$root/build" -j"$jobs"
    if [[ -d "$root/install" ]]; then
        mkdir -p "$root/deployment-backups"
        tar -czf "$root/deployment-backups/install-$(date +%Y%m%d-%H%M%S)-$$.tar.gz" -C "$root" install
    fi
    cmake --install "$root/build"
    "$python" - "$root/install" <<'PY'
from pathlib import Path
import sys
for name in ('t1', 'monitor', 'realsense'):
    path = Path(sys.argv[1]) / name
    if not path.is_file():
        continue
    path.write_bytes(path.read_bytes().replace(b'\r\n', b'\n'))
    path.chmod(path.stat().st_mode | 0o111)
PY
fi
if ((verify_camera)); then
    [[ -x "$root/build/t1_camera_check" ]] || { echo 'Build the native camera check before --verify-camera.' >&2; exit 1; }
    "$root/build/t1_camera_check"
fi
printf '\nSetup complete. No controller was started.\n'
printf 'Run: cd "%s/install"\n' "$root"
printf './t1 monitor eth0 0.0.0.0 8765\n./t1 dwaq real eth0\n'
