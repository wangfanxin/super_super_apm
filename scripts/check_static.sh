#!/usr/bin/env bash
# --- release-tree path bootstrap (git clone anywhere) -----------------------
if [ -z "${DSH_ROOT:-}" ]; then
  _dsh="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  while [ "$_dsh" != "/" ] && [ ! -f "$_dsh/setup/env.sh" ]; do _dsh="$(dirname "$_dsh")"; done
  [ -f "$_dsh/setup/env.sh" ] && . "$_dsh/setup/env.sh"
fi
# -----------------------------------------------------------------------------
# Validate the release maps and the planner source patches.
set -u
cd "$(dirname "$0")/.." || exit 1

python3 tests/test_validation_worlds.py || exit 1
echo "===== the patches that remain in the BUILT source (10/15/17/20/22 + 9/18)"
rc_patch=0
PATCHES=hku_super/patches
for p in patch_super_replan_time_limit patch_super_pva_tail patch_super_general_bc patch_super_adaptive_tail patch_super_keep_old_goal_guide; do
  out=$(python3 "$PATCHES/$p.py" --check 2>&1)
  case "$out" in
    *"is APPLIED"*) echo "  $(printf '%-34s' "$p") APPLIED" ;;
    *) echo "  $(printf '%-34s' "$p") NOT APPLIED -- the flight binary would not have it"; rc_patch=1 ;;
  esac
done
echo "patch rc=$rc_patch"


echo
if [ "${rc_patch:-1}" -eq 0 ]; then
  echo "STATIC GATE: PASS (clear to fly)"
  exit 0
fi
echo "STATIC GATE: FAIL (do not fly)"
exit 1
