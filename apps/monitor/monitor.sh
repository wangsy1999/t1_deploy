#!/usr/bin/env bash
# Read-only Booster T1 monitor; works in the source checkout and in the CMake install tree.
set -euo pipefail
if (($# < 1 || $# > 3)); then
    echo "Usage: $0 ROBOT_INTERFACE [HOST=127.0.0.1] [PORT=8765]" >&2
    exit 2
fi
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$script_dir/apps/monitor/joint_monitor.py" ]]; then
    root_dir="$script_dir"
else
    root_dir="$(cd -- "$script_dir/../.." && pwd)"
fi
interface="$1"
[[ -n "$interface" && "$interface" != -* && "$interface" != */* && -d "/sys/class/net/$interface" ]] || {
    echo "Specify an existing network interface." >&2
    exit 2
}
[[ -f "$root_dir/apps/monitor/joint_monitor.py" ]] || { echo "Missing apps/monitor/joint_monitor.py" >&2; exit 1; }
if [[ -z "${BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "$root_dir/fastdds_profile.xml" ]]; then
    export BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE="$root_dir/fastdds_profile.xml"
fi
persistent_deps="${T1_DEPS_DIR:-$HOME/.local/share/t1-deploy/$(uname -m)}"
python="${PYTHON_BIN:-python3}"
for candidate in "$persistent_deps/python/bin/python3" "$root_dir/.deps/python/bin/python3" "$root_dir/../.deps/python/bin/python3"; do
    if [[ -z "${PYTHON_BIN:-}" && -x "$candidate" ]]; then python="$candidate"; break; fi
done
if [[ -d "$root_dir/.python-deps" ]]; then
    export PYTHONPATH="$root_dir/.python-deps${PYTHONPATH:+:$PYTHONPATH}"
fi
domain=0
if [[ "$interface" == lo ]]; then domain=1; fi
exec "$python" -u "$root_dir/apps/monitor/joint_monitor.py" \
    --domain "$domain" --interface "$interface" --host "${2:-127.0.0.1}" --port "${3:-8765}" --rate 50
