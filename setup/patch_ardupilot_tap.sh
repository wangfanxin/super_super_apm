#!/usr/bin/env bash
# =============================================================================
#  setup/patch_ardupilot_tap.sh -- LEGACY/OPTIONAL: apply this repo's UDP truth-tap patch to the pinned
#  ArduPilot SITL and (optionally) rebuild it.  The DEFAULT truth source is SITL SIM_STATE
#  (sim/src/sim_state_recv.py writes tap.csv, TRUTH_SRC=simstate), so a normal deployment does NOT need
#  this script; it is only for TRUTH_SRC=tap / LEGACY_TAP=1 historical verification.
#
#    bash setup/patch_ardupilot_tap.sh              # apply patch only
#    bash setup/patch_ardupilot_tap.sh --build      # apply + ./waf configure/copter
#    bash setup/patch_ardupilot_tap.sh --check      # report only (exit 0 if already applied)
#
#  The patch itself: hku_super/patches/apm-0001-sitl-truth-tap.patch
#  Background:      docs/TRUTH-TAP.md
# =============================================================================
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
. "$HERE/env.sh"
ROOT="$(cd "$HERE/.." && pwd)"
PATCH="$ROOT/hku_super/patches/apm-0001-sitl-truth-tap.patch"

DO_BUILD=0
CHECK_ONLY=0
for a in "$@"; do
  case "$a" in
    --build) DO_BUILD=1 ;;
    --check) CHECK_ONLY=1 ;;
    *) echo "unknown argument: $a" >&2; exit 2 ;;
  esac
done

if [ ! -d "$ARDUPILOT_ROOT/.git" ]; then
  echo "ERROR: ArduPilot tree not found at $ARDUPILOT_ROOT" >&2
  echo "       fix: bash setup/fetch_ardupilot.sh --build" >&2
  exit 1
fi
if [ ! -f "$PATCH" ]; then
  echo "ERROR: patch not found: $PATCH" >&2
  exit 1
fi

MARK="$ARDUPILOT_ROOT/libraries/SITL/SIM_Aircraft.cpp"
applied=0
grep -q truth_tap_update "$MARK" 2>/dev/null && applied=1

echo "== truth-tap patch"
echo "  ardupilot : $ARDUPILOT_ROOT"
echo "  commit    : $(git -C "$ARDUPILOT_ROOT" rev-parse --short HEAD 2>/dev/null)"
echo "  applied   : $applied"
if [ "$CHECK_ONLY" = "1" ]; then
  [ "$applied" = "1" ] && exit 0 || exit 1
fi

if [ "$applied" = "0" ]; then
  echo "== applying $PATCH"
  if git -C "$ARDUPILOT_ROOT" apply --check "$PATCH" 2>/dev/null; then
    git -C "$ARDUPILOT_ROOT" apply "$PATCH" || { echo "ERROR: git apply failed" >&2; exit 1; }
    grep -q truth_tap_update "$MARK" || { echo "ERROR: marker missing after apply" >&2; exit 1; }
    echo "   applied OK"
  elif patch -p1 -d "$ARDUPILOT_ROOT" --dry-run < "$PATCH" >/dev/null 2>&1; then
    patch -p1 -d "$ARDUPILOT_ROOT" < "$PATCH" || { echo "ERROR: patch(1) failed" >&2; exit 1; }
    echo "   applied OK (patch -p1)"
  else
    echo "ERROR: the patch does not apply to this tree (commit mismatch?)" >&2
    echo "       expected commit: $(grep -oE 'dbe792162d06cab66c3475fd5556bf7a120f119e' "$ROOT/PINS.env" | head -1)" >&2
    exit 1
  fi
fi

if [ "$DO_BUILD" = "1" ]; then
  echo "== rebuilding SITL (copter)"
  ( cd "$ARDUPILOT_ROOT" && ./waf configure --board sitl >/tmp/ap_tap_configure.log 2>&1 && ./waf copter >/tmp/ap_tap_build.log 2>&1 )
  rc=$?
  if [ "$rc" != "0" ]; then
    echo "ERROR: SITL build failed; see /tmp/ap_tap_configure.log and /tmp/ap_tap_build.log" >&2
    exit 1
  fi
  ls -l "$ARDUPILOT_ROOT/build/sitl/bin/arducopter" || { echo "ERROR: binary missing after build" >&2; exit 1; }
fi

echo "OK: truth-tap ready"
