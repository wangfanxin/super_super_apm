#!/usr/bin/env bash
# Generic two-sortie session runner for the 1.35 framework baseline / arms.
#   TAG_PREFIX=xx SORTIES=2 [SUPER_CONFIG=...] [EXTRA_PARMS=...] [BRIDGE_ARGS="..."] \
#   [REF_BLEND_S=..] [REF_BLEND_DP=..] [REF_BLEND_DV=..] [REF_GOV_KP=..] \
#   bash scripts/arms/run_session.sh
# Hygiene baked in (owner requirement 2026-12-01): NO warmup, HEAVY_REC=0, native WSL filesystem for the
# recordings, clean_harness before the session, and the caller is expected to keep the Windows host quiet
# during the ~5 min flight window (a 1-2 s VM preemption invalidates H6).
set -u
cd "$(dirname "$0")/../.." || exit 1
TAG_PREFIX=${TAG_PREFIX:-arm}
# ONE-RULE SPEED MODE (owner 2026-12-01): TARGET_V=<m/s> derives the whole envelope by similarity scaling
# (scripts/derive_envelope.py): planner config, corner speed and bridge ff bounds.  DRY_RUN=1 only prints.
if [ -n "${TARGET_V:-}" ]; then
  eval "$(python3 scripts/derive_envelope.py --v "$TARGET_V" --shell)"
fi
# PVA MODE (owner 2026-12-01): send position + velocity + acceleration through GUIDED (type_mask 0x0C00).
# PVA=1 appends --fields posvelacc and switches to the PVA parm (WPNAV shaping limits raised to their max).
if [ "${PVA:-0}" = "1" ]; then
  BRIDGE_ARGS="${BRIDGE_ARGS:-} --fields posvelacc"
  EXTRA_PARMS=${PVA_PARMS:-$PWD/fcu_interface/params/guided_limits_pva_2ms.parm}
  export BRIDGE_ARGS EXTRA_PARMS
fi
if [ "${DRY_RUN:-0}" = "1" ]; then
  echo "DRY_RUN: TARGET_V=${TARGET_V:-} SUPER_CONFIG=${SUPER_CONFIG:-} CORNER_SPEED=${CORNER_SPEED:-} REF_MAX_MPS=${REF_MAX_MPS:-} EXTRA_PARMS=${EXTRA_PARMS:-} BRIDGE_ARGS=${BRIDGE_ARGS:-}"
  exit 0
fi
export LIO_LOGS=${LIO_LOGS:-/home/fanxin/whitf_runs}
bash scripts/clean_harness.sh >/dev/null 2>&1
rm -f /tmp/lio_avoid_sortie_super.lock
WORLD_NAME=${WORLD_NAME:-forest_hex12.yaml} WARMUP=0 HEAVY_REC=0 SORTIES=${SORTIES:-2} LAPS=${LAPS:-1} CORNER_SPEED=${CORNER_SPEED:-0.45} \
REF_BLEND_S=${REF_BLEND_S:-0.30} REF_BLEND_DP=${REF_BLEND_DP:-0.15} REF_BLEND_DV=${REF_BLEND_DV:-0.08} \
REF_GOV_KP=${REF_GOV_KP:-12.0} \
REF_SHAPE=${REF_SHAPE:-0} REF_SHAPE_A_MAX=${REF_SHAPE_A_MAX:-6.0} REF_SHAPE_JERK_MAX=${REF_SHAPE_JERK_MAX:-130.0} \
REF_SHAPE_KP=${REF_SHAPE_KP:-25.0} REF_SHAPE_KV=${REF_SHAPE_KV:-10.0} \
BRIDGE_INTERP=${BRIDGE_INTERP:-1} BRIDGE_VSTEP=${BRIDGE_VSTEP:-1} \
BRIDGE_GOV=${BRIDGE_GOV:-0} BRIDGE_GOV_E_HI=${BRIDGE_GOV_E_HI:-0.25} BRIDGE_GOV_E_LO=${BRIDGE_GOV_E_LO:-0.12} \
BRIDGE_GOV_S_MIN=${BRIDGE_GOV_S_MIN:-0.25} BRIDGE_GOV_TAU_DN=${BRIDGE_GOV_TAU_DN:-0.6} BRIDGE_GOV_TAU_UP=${BRIDGE_GOV_TAU_UP:-2.0} \
BRIDGE_CAP=${BRIDGE_CAP:-0} BRIDGE_CAP_VMAX=${BRIDGE_CAP_VMAX:-1.5} BRIDGE_CAP_VFLOOR=${BRIDGE_CAP_VFLOOR:-1.2} \
BRIDGE_CAP_E_LO=${BRIDGE_CAP_E_LO:-0.10} BRIDGE_CAP_GAIN=${BRIDGE_CAP_GAIN:-3.0} \
BRIDGE_CAP_ALPHA=${BRIDGE_CAP_ALPHA:-0.35} BRIDGE_CAP_HZ=${BRIDGE_CAP_HZ:-10.0} \
BRIDGE_LEAD_S=${BRIDGE_LEAD_S:-0.0} BRIDGE_PVA_CONSISTENT=${BRIDGE_PVA_CONSISTENT:-0} \
BRIDGE_ARGS=${BRIDGE_ARGS:---ff-acc-max 6.0 --ff-vel-max 1.35 --ff-acc-slew 130} \
SITL_MODEL=${SITL_MODEL:-x:sim/models/quad_1kg_250mm.json} \
EXTRA_PARMS=${EXTRA_PARMS:-$PWD/fcu_interface/params/guided_limits_bench5_vert_agile.parm} \
SUPER_CONFIG=${SUPER_CONFIG:-super_planner_hex_hs_cache_c30b.yaml} \
NAV_LEAD_S=${NAV_LEAD_S:-0.06} PASS_BY_M=${PASS_BY_M:-0.6} PASS_BY_LONG_M=${PASS_BY_LONG_M:-1.0} \
TOUR=${TOUR:-square} GEOFENCE_M=${GEOFENCE_M:-13.0} \
TARGET_MODE=${TARGET_MODE:-corner} TARGET_LOOK_M=${TARGET_LOOK_M:-3.0} TARGET_STEP_M=${TARGET_STEP_M:-0.8} TARGET_VREF=${TARGET_VREF:-0.0} \
REF_WASHOUT_TAU=2.0 REF_WASHOUT_VMAX=0.15 GOAL_PVA=1 CORNER_MODE=bisector \
ARRIVE_M=0.3 PRE_GOAL_M=0.8 REF_NO_RETRACT=1 REF_MAX_MPS=${REF_MAX_MPS:-1.35} \
CLR_GOV_MARGIN=${CLR_GOV_MARGIN:-0} CLR_GOV_LOOK_M=${CLR_GOV_LOOK_M:-0.40} \
REF_Z_OFFSET_M=0.118 REF_Z_HOLD=2.0 REF_Z_TOL=0.005 REF_Z_LATCH_M=1.2 \
NAV_GATE_MPS=15 NAV_SKIP_MAX=40 BAG=0 BAG_SPLIT=1 \
bash scripts/fly_hex2.sh "$TAG_PREFIX" "$SORTIES" > _scratch/fly_${TAG_PREFIX}.log 2>&1
echo "== session $TAG_PREFIX exit=$?"
