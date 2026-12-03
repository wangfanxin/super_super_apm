#!/usr/bin/env bash
# =============================================================================
#  scripts/verify_install.sh -- one-command environment self-check (no flight).
#
#  Checks, in order:
#    1. this is the right repo (setup/env.sh present)
#    2. ROS 2 Humble is available, and python deps import
#    3. the MID-360 pattern file exists (the simulator refuses to run without it)
#    4. ArduPilot SITL tree exists, is at the pinned commit, has the truth-tap patch and is built
#    5. both colcon workspaces are built and the two executables exist
#    6. calib file + frozen map + static gates
#
#  Exit 0 only when every REQUIRED check passes.  Missing tap/build is reported with the exact
#  command to fix it (see docs/GETTING-STARTED.md and docs/TRUTH-TAP.md).
#
#    bash scripts/verify_install.sh            # full check
#    bash scripts/verify_install.sh --no-static  # skip check_static (faster)
# =============================================================================
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
# shellcheck disable=SC1091
. "$ROOT/setup/env.sh"

SKIP_STATIC=0
[ "${1:-}" = "--no-static" ] && SKIP_STATIC=1

fail=0
ok()   { printf '  \033[32mPASS\033[0m  %s\n' "$*"; }
bad()  { printf '  \033[31mFAIL\033[0m  %s\n' "$*"; fail=1; }
note() { printf '  \033[33mNOTE\033[0m  %s\n' "$*"; }

echo "== 0) repository"
[ -f "$ROOT/setup/env.sh" ] && ok "repo root: $ROOT" || bad "setup/env.sh missing (are you in the repo?)"

echo "== 1) ROS 2 + python deps"
if [[ ${ROS_DISTRO:-} = humble || ${ROS_DISTRO:-} = jazzy ]]; then
  ok "ROS 2 $ROS_DISTRO"
else
  bad "Source a ROS 2 Humble or Jazzy environment."
fi
if python3 - <<'EOF' >/dev/null 2>&1
import numpy, yaml, pymavlink, matplotlib
EOF
then ok "python deps (numpy/PyYAML/pymavlink/matplotlib)"; else bad "pip3 install -r requirements.txt"; fi
command -v colcon >/dev/null 2>&1 && ok "colcon" || bad "install python3-colcon-common-extensions"
command -v git >/dev/null 2>&1 && ok "git" || bad "git missing"

echo "== 2) sensor pattern"
[ -f "$MID360_PATTERN" ] && ok "MID-360 pattern: $MID360_PATTERN" || bad "missing $MID360_PATTERN (see sim/README.md / .gitignore note)"

echo "== 3) ArduPilot SITL"
if python3 - "$SIM_ROOT/models/quad_1630g_250mm.json" "$ARDUPILOT_DIR/params/guided_limits_pva_2ms_pos22.parm" <<'PY'
import json
import math
from pathlib import Path
import sys

model = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
params = dict(line.split() for line in Path(sys.argv[2]).read_text(encoding="utf-8").splitlines()
              if line.strip() and not line.lstrip().startswith("#"))
inertia = model["moment_inertia"]
assert model["mass"] == 1.63 and model["diagonal_size"] == 0.25 and model["num_motors"] == 4
assert len(inertia) == 3 and all(math.isfinite(value) and value > 0 for value in inertia)
assert math.isclose(model["hoverThrOut"], float(params["MOT_THST_HOVER"]))
assert math.isclose(model["propExpo"], float(params["MOT_THST_EXPO"]))
PY
then
  ok "default SITL X-frame: 1.63 kg / 250 mm; model and firmware thrust settings agree"
else
  bad "check sim/models/quad_1630g_250mm.json and guided_limits_pva_2ms_pos22.parm"
fi
if [ -d "$ARDUPILOT_ROOT/.git" ]; then
  ok "ArduPilot tree: $ARDUPILOT_ROOT"
  want="$(grep -E 'ARDUPILOT_COMMIT|commit' -m1 "$ROOT/PINS.env" 2>/dev/null | grep -oE '[0-9a-f]{7,40}' | head -1)"
  have="$(git -C "$ARDUPILOT_ROOT" rev-parse HEAD 2>/dev/null)"
  if [ -n "$want" ]; then
    case "$have" in "$want"*) ok "ArduPilot commit matches PINS.env (${have:0:7})";; *) note "ArduPilot HEAD ${have:0:7} != PINS.env ${want:0:7} (may still work; flights were measured on the pinned one)";; esac
  fi
  [ -f "$ROOT/sim/src/sim_state_recv.py" ] && ok "default truth source: SIM_STATE client (sim/src/sim_state_recv.py writes tap.csv)" || bad "missing sim/src/sim_state_recv.py"
  if grep -q truth_tap_update "$ARDUPILOT_ROOT/libraries/SITL/SIM_Aircraft.cpp" 2>/dev/null; then
    note "legacy UDP truth-tap patch is applied in the source tree (optional; only needed for TRUTH_SRC=tap)"
  else
    note "legacy UDP truth-tap patch not applied -- that is FINE for the default SIM_STATE truth (no action needed)"
  fi
  [ -x "$ARDUPILOT_ROOT/build/sitl/bin/arducopter" ] && ok "SITL binary built" || bad "SITL not built: cd \"$ARDUPILOT_ROOT\" && ./waf configure --board sitl && ./waf copter"
else
  bad "ArduPilot not found at $ARDUPILOT_ROOT.  Fix: bash setup/fetch_ardupilot.sh --build   (and bash setup/patch_ardupilot_tap.sh --build)"
fi

echo "== 4) colcon workspaces"
[ -f "$WS_SUPER/install/setup.bash" ] && ok "ws_super built: $WS_SUPER" || bad "ws_super missing: bash setup/build.sh"
[ -f "$LIO_WS/install/setup.bash" ] && ok "lio_ws built: $LIO_WS" || bad "lio_ws missing: bash setup/build.sh"
FSM="$WS_SUPER/install/super_planner/lib/super_planner/fsm_node"
LION="$LIO_WS/install/super_lio/lib/super_lio/super_lio_node"
[ -x "$FSM" ] && ok "fsm_node present" || bad "fsm_node missing ($FSM)"
[ -x "$LION" ] && ok "super_lio_node present" || bad "super_lio_node missing ($LION)"

echo "== 5) calibration + frozen map + static gates"
[ -f "$CALIB_FILE" ] && ok "calib: $CALIB_FILE" || bad "missing calibration $CALIB_FILE"
( cd "$ROOT" && python3 scripts/check_frozen.py >/dev/null 2>&1 ) && ok "frozen map check" || bad "frozen map check FAILED: python3 scripts/check_frozen.py"
if [ "$SKIP_STATIC" = "0" ]; then
  ( cd "$ROOT" && bash scripts/check_static.sh >/dev/null 2>&1 ) && ok "static gates (scripts/check_static.sh)" || bad "static gates FAILED: bash scripts/check_static.sh"
fi

echo
if [ "$fail" = "0" ]; then
  printf '\033[32mREADY TO FLY\033[0m — next: make fly WORLD=corridor8x100.yaml\n'
  exit 0
else
  printf '\033[31mNOT READY\033[0m — fix the FAIL lines above; docs/GETTING-STARTED.md and docs/TROUBLESHOOTING.md have the exact commands.\n'
  exit 1
fi
