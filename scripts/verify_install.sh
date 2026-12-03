#!/usr/bin/env bash
# Check the clone before deployment or verify the completed deployment.
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
. "$ROOT/setup/env.sh"

case ${1:-} in
  ""|--dependencies|--no-static) ;;
  *) printf 'Usage: %s [--dependencies|--no-static]\n' "$0" >&2; exit 2 ;;
esac

fail=0
ok()  { printf '  PASS  %s\n' "$*"; }
bad() { printf '  FAIL  %s\n' "$*" >&2; fail=1; }

echo "== Toolchain and input data"
if [[ ${ROS_DISTRO:-} == humble || ${ROS_DISTRO:-} == jazzy ]]; then
  ok "ROS 2 $ROS_DISTRO"
else
  bad "Install and source ROS 2 Humble or Jazzy (see README.md)"
fi

for tool in git cmake make g++ pkg-config colcon ros2 python3; do
  command -v "$tool" >/dev/null || bad "Missing command: $tool (see README.md)"
done

if command -v pkg-config >/dev/null; then
  for package in pcl_common yaml-cpp libglog gflags libdw; do
    pkg-config --exists "$package" || bad "Missing development package: $package (see README.md)"
  done
fi
if command -v ros2 >/dev/null; then
  for package in ament_cmake_auto pcl_ros pcl_conversions rosbag2_storage_default_plugins; do
    ros2 pkg prefix "$package" >/dev/null 2>&1 || bad "Missing ROS package: $package (see README.md)"
  done
fi

if python3 - <<'PY'
import importlib
import sys

modules = ("rclpy", "numpy", "scipy", "yaml", "pymavlink", "matplotlib",
           "em", "future", "lxml.etree", "pexpect", "serial")
missing = []
for name in modules:
    try:
        importlib.import_module(name)
    except Exception as exc:
        missing.append(f"{name}: {exc}")
if missing:
    sys.exit("\n".join(missing))
PY
then
  ok "Python runtime and build dependencies"
else
  bad "Use the Ubuntu system Python ABI and install the dependencies in README.md"
fi

[[ -s "$MID360_PATTERN" ]] && ok "MID-360 pattern: $MID360_PATTERN" || bad "Missing pattern: $MID360_PATTERN"
[[ -s "$CALIB_FILE" ]] && ok "Calibration: $CALIB_FILE" || bad "Missing calibration: $CALIB_FILE"

if [[ ${1:-} == --dependencies ]]; then
  exit "$fail"
fi

echo "== ArduPilot SITL"
if python3 - "$SIM_ROOT/models/quad_1630g_250mm.json" "$ARDUPILOT_DIR/params/guided_limits_pva_2ms_pos22.parm" <<'PY'
import json
import math
from pathlib import Path
import sys

model = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
params = dict(line.split() for line in Path(sys.argv[2]).read_text(encoding="utf-8").splitlines()
              if line.strip() and not line.lstrip().startswith("#"))
assert model["mass"] == 1.63 and model["diagonal_size"] == 0.25 and model["num_motors"] == 4
assert len(model["moment_inertia"]) == 3 and all(
    math.isfinite(value) and value > 0 for value in model["moment_inertia"])
assert math.isclose(model["hoverThrOut"], float(params["MOT_THST_HOVER"]))
assert math.isclose(model["propExpo"], float(params["MOT_THST_EXPO"]))
PY
then
  ok "Default 1.63 kg X-frame and GUIDED thrust parameters agree"
else
  bad "Model parameters do not match the default firmware profile"
fi

if [[ -e "$ARDUPILOT_ROOT/.git" ]] &&
   [[ $(git -C "$ARDUPILOT_ROOT" rev-parse HEAD 2>/dev/null) == "$DSH_ARDUPILOT_COMMIT" ]]; then
  ok "ArduPilot commit: $DSH_ARDUPILOT_COMMIT"
else
  bad "Missing pinned ArduPilot checkout: bash setup/fetch_ardupilot.sh --build"
fi
binary="$ARDUPILOT_ROOT/build/sitl/bin/arducopter"
[[ -x "$binary" ]] && ok "Upstream SITL binary: $binary" || bad "Missing upstream SITL binary: bash setup/fetch_ardupilot.sh --build"
if bash "$ROOT/setup/patch_ardupilot_tap.sh" --check >/dev/null 2>&1; then
  ok "Native-state SITL binary and patch signature"
else
  bad "Missing or stale native-state SITL binary: bash setup/patch_ardupilot_tap.sh --build"
fi

echo "== ROS workspaces and static checks"
for executable in "$WS_SUPER/install/super_planner/lib/super_planner/fsm_node" \
                  "$LIO_WS/install/super_lio/lib/super_lio/super_lio_node"; do
  [[ -x "$executable" ]] && ok "$executable" || bad "Missing $executable (run make build)"
done

if [[ ${1:-} != --no-static ]]; then
  if (cd "$ROOT" && bash scripts/check_static.sh); then
    ok "Static checks"
  else
    bad "Static checks failed"
  fi
elif ! python3 "$ROOT/scripts/check_frozen.py"; then
  bad "Frozen map check failed"
fi

if [[ $fail == 0 ]]; then
  printf '\nREADY TO FLY — next: make fly WORLD=forest_hex20_dense.yaml TAG=hex\n'
fi
exit "$fail"
