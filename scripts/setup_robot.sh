#!/usr/bin/env bash
# Configure an already-copied Booster T1 robot checkout (x86_64 motion board or ARM64 perception board).
# Never transfers project files.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
arch="$(uname -m)"
case "$arch" in
    aarch64)
        cache_arch="arm64"
        with_realsense=1
        ;;
    x86_64)
        cache_arch="x86_64"
        with_realsense=0
        ;;
    *)
        echo "Unsupported Linux architecture: $arch (expected x86_64 or aarch64)." >&2
        exit 1
        ;;
esac
deps="${T1_DEPS_DIR:-$HOME/.local/share/t1-deploy/$arch}"
cache="${T1_CACHE_DIR:-$HOME/.cache/t1-deploy/robot-$cache_arch}"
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
  --cache DIR             Dependency download/offline cache (default: ~/.cache/t1-deploy/robot-<arch>)
  --booster-sdk DIR       Path to booster_robotics_sdk (or set BOOSTER_SDK_DIR / install to /usr/local)
  --jobs N                Parallel build jobs (default: 4)
  --deps-only             Prepare and verify dependencies without building controllers
  --with-realsense        Build and require native RealSense SDK (default on aarch64, off on x86_64)
  --no-realsense          Skip RealSense SDK and camera Python dependencies (default on x86_64)
  --verify-camera         Test native C++ depth capture (implies --with-realsense); no controller started
  --install-system-deps   Install missing Ubuntu build packages (default)
  --no-system-deps        Check dependencies without invoking apt-get
  --help                  Show this help

Supports both Booster T1 boards:
  - x86_64 motion control board (master / PREEMPT_RT): lightweight C++ build without RealSense by default
  - aarch64 perception / single board (Jetson Orin): full build including RealSense and camera Python venv

Missing dependencies are downloaded automatically; --offline requires installed
dependencies or an offline cache. Dependencies persist outside the checkout in
~/.local/share/t1-deploy/<arch> (override with T1_DEPS_DIR).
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
        --with-realsense) with_realsense=1; shift ;;
        --no-realsense) with_realsense=0; shift ;;
        --verify-camera) verify_camera=1; with_realsense=1; shift ;;
        --install-system-deps) install_system_deps=1; shift ;;
        --no-system-deps) install_system_deps=0; shift ;;
        --help|-h) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage; exit 2 ;;
    esac
done
if ((offline)); then install_system_deps=0; fi
realsense_label=disabled
if ((with_realsense)); then realsense_label=enabled; fi
echo "Target board architecture: $arch (RealSense: $realsense_label)"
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
    required=(python3 curl git ca-certificates build-essential cmake libboost-dev libyaml-cpp-dev pkg-config)
    if ((with_realsense)); then
        required+=(ffmpeg libopencv-dev libusb-1.0-0-dev libssl-dev)
    fi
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
required_tools=(python3 gcc g++ cmake make tar sha256sum)
if [[ "$arch" == aarch64 ]] && ((with_realsense)); then
    required_tools+=(dpkg-deb)
fi
for tool in "${required_tools[@]}"; do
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
extract "onnxruntime-1.18.1-$cache_arch.tar.gz" "$deps/onnxruntime" "$deps/onnxruntime/lib/libonnxruntime.so"
if [[ -z "$booster_sdk_dir" ]]; then
    for cand in "$root/../booster_robotics_sdk" "$root/../booster_robotics_sdk_main" "$deps/booster-robotics-sdk" /usr/local; do
        if [[ -f "$cand/include/booster/robot/channel/channel_factory.hpp" &&
              ( -f "$cand/lib/$arch/libbooster_robotics_sdk.a" || -f "$cand/lib/libbooster_robotics_sdk.a" ) ]]; then
            booster_sdk_dir="$cand"
            break
        fi
    done
fi
if [[ -z "$booster_sdk_dir" ]]; then
    extract "booster-robotics-sdk-$cache_arch.tar.gz" "$deps/booster-robotics-sdk" \
        "$deps/booster-robotics-sdk/include/booster/robot/channel/channel_factory.hpp"
    booster_sdk_dir="$deps/booster-robotics-sdk"
fi
echo "Using booster_robotics_sdk directory: $booster_sdk_dir"

# Verify FastDDS/FastCDR runtime libraries required by libbooster_robotics_sdk.a.
have_fastrtps=0
have_fastcdr=0
for dir in "$booster_sdk_dir/third_party/lib/$arch" "$booster_sdk_dir/third_party/lib" /usr/local/lib "/usr/lib/$arch-linux-gnu"; do
    if compgen -G "$dir/libfastrtps.so*" >/dev/null 2>&1 || compgen -G "$dir/libfastdds.so*" >/dev/null 2>&1 || [[ -f "$dir/libfastrtps.a" ]]; then
        have_fastrtps=1
    fi
    if compgen -G "$dir/libfastcdr.so*" >/dev/null 2>&1 || [[ -f "$dir/libfastcdr.a" ]]; then
        have_fastcdr=1
    fi
done
if ((!have_fastrtps || !have_fastcdr)); then
    echo "Warning: libfastrtps/libfastcdr not found in $booster_sdk_dir/third_party or /usr/local/lib." >&2
    if [[ -f "$booster_sdk_dir/install.sh" ]]; then
        echo "Hint: if CMake fails to find FastRTPS/FastCDR, run: (cd \"$booster_sdk_dir\" && sudo bash install.sh)" >&2
    fi
fi

python=python3
if [[ "$arch" == aarch64 ]] && ((with_realsense)); then
    extract cpython-arm64.tar.gz "$deps/runtime" "$deps/runtime/python/bin/python3"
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
            echo 'Warning: booster_robotics_sdk_python installation failed; C++ t1_monitor_bridge will be used by ./t1 monitor.' >&2
        }
    else
        echo 'Booster Python SDK already installed; skipping installation.'
    fi
    "$deps/python/bin/python3-realsense" -c 'import cv2,pyrealsense2; print("Camera dependencies and private glibc OK")'
    "$python" -m pip freeze > "$deps/setup-logs/python-packages.txt"
fi

if ((with_realsense)); then
    ensure_native_camera
fi

if ((!deps_only)); then
    # Drop stale build directory if copied from another architecture or source path.
    if [[ -f "$root/build/CMakeCache.txt" ]]; then
        cached_arch="$(sed -n 's/^CMAKE_SYSTEM_PROCESSOR:[^=]*=//p' "$root/build/CMakeCache.txt" | head -n 1)"
        cached_src="$(sed -n 's/^CMAKE_HOME_DIRECTORY:[^=]*=//p' "$root/build/CMakeCache.txt" | head -n 1)"
        if [[ ( -n "$cached_arch" && "$cached_arch" != "$arch" ) || ( -n "$cached_src" && "$cached_src" != "$root" ) ]]; then
            echo "Removing stale build/ (cached arch=${cached_arch:-unknown}, src=${cached_src:-unknown})"
            rm -rf "$root/build"
        fi
    fi

    cmake_args=(
        -S "$root"
        -B "$root/build"
        -DCMAKE_BUILD_TYPE=Release
        -DT1_DEPS_DIR="$deps"
        -DONNXRUNTIME_ROOT="$deps/onnxruntime"
        -DBOOSTER_SDK_DIR="$booster_sdk_dir"
        -DCMAKE_INSTALL_PREFIX="$root/install"
    )
    if ((with_realsense)); then
        cmake_args+=(-DT1_REQUIRE_REALSENSE=ON -DCMAKE_PREFIX_PATH="$deps/realsense")
    else
        cmake_args+=(-DT1_REQUIRE_REALSENSE=OFF)
    fi
    cmake "${cmake_args[@]}"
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
printf '\nSetup complete (%s). No controller was started.\n' "$arch"
printf 'Run: cd "%s/install"\n' "$root"
printf './t1 interfaces\n./t1 dwaq check\n./t1 read-only <ROBOT_IF>\n./t1 dwaq real <ROBOT_IF>\n'
