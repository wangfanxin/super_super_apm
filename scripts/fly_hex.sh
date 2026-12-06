#!/usr/bin/env bash
# Run a SUPER mission on an arbitrary simulation world.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
. "$root/setup/env.sh"

export WORLD_NAME=${WORLD_NAME:-forest_hex20_dense.yaml}
export SUPER_CONFIG=${SUPER_CONFIG:-super_planner_sitl_4ms.yaml}
export LAPS=${LAPS:-1} TOUR=${TOUR:-world} HOLD_S=${HOLD_S:-0}
export ARRIVE_M=${ARRIVE_M:-0.36} SETTLE_SPEED=${SETTLE_SPEED:-0.30} SETTLE_S=${SETTLE_S:-0.6}
export PASS_BY_M=${PASS_BY_M:-0.34} PASS_BY_LONG_M=${PASS_BY_LONG_M:-0.55}
export WORLD_FENCE=1
export ALT_MODE=${ALT_MODE:-lio}
export BRIDGE_FIELDS=${BRIDGE_FIELDS:-posvelacc}
export TAKEOFF_M=${TAKEOFF_M:-mission}
export FIRST_HOLD_S=${FIRST_HOLD_S:-0}
export FAST_STARTUP=${FAST_STARTUP:-1}
export SITL_MODEL="${SITL_MODEL:-x:$SIM_ROOT/models/quad_1630g_250mm.json}"
export NAV_LEAD_S=${NAV_LEAD_S:-0}
profile_parms=guided_limits_pva_2ms_pos22.parm
if [[ ${SUPER_CONFIG##*/} == super_planner_sitl_4ms.yaml ]]; then
    profile_parms=guided_limits_pva_4ms_pos26_yaw150.parm
fi
export EXTRA_PARMS=${EXTRA_PARMS:-"$ARDUPILOT_DIR/params/$profile_parms"}
export LIDAR_POINTS=${LIDAR_POINTS:-20000}
export TRUTH_SRC=${TRUTH_SRC:-tap}
export TAP_FANOUT_DECIMATE=${TAP_FANOUT_DECIMATE:-2}
export SUPER_SITL_TILT_LEAD_S=${SUPER_SITL_TILT_LEAD_S:-0.060}

if [[ $TRUTH_SRC = tap ]] && ! bash "$root/setup/patch_ardupilot_tap.sh" --check; then
    bash "$root/setup/patch_ardupilot_tap.sh" --build
fi

exec bash "$root/scripts/run_until_healthy.sh" "${1:-sitl}" super lio "${2:-1}"
