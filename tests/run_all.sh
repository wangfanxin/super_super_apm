#!/usr/bin/env bash
# The no-flight gate.  Everything here must pass before a commit that touches the chain.
#   bash tests/run_all.sh [--only-syntax]
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$R" || exit 1
. "$R/setup/env.sh"
ONLY_SYNTAX=0
[ "${1:-}" = "--only-syntax" ] && ONLY_SYNTAX=1
fail=0
step() { echo; echo "===== $*"; }
note_fail() { echo "   FAILED: $*" >&2; fail=1; }

step "bash -n (every .sh)"
n=0
while IFS= read -r f; do
  n=$((n + 1)); bash -n "$f" || note_fail "bash -n $f"
done < <(find . -name '*.sh' -not -path './.git/*' -not -path './.build/*' -not -path './.runs/*' -not -path './hku_super/*' -not -path './slam/*')
echo "   $n file(s)"

step "py_compile (every .py)"
m=0
while IFS= read -r f; do
  m=$((m + 1)); python3 -m py_compile "$f" || note_fail "py_compile $f"
done < <(find . -name '*.py' -not -path './.git/*' -not -path './.build/*' -not -path './.runs/*' -not -path './hku_super/*' -not -path './slam/*')
echo "   $m file(s)"

if [ "$ONLY_SYNTAX" -eq 1 ]; then
  [ "$fail" -eq 0 ] && { echo; echo "SYNTAX: PASS"; exit 0; }
  echo; echo "SYNTAX: FAIL"; exit 1
fi

step "static gate"
bash scripts/check_static.sh || note_fail "check_static.sh"

step "sensor ray pattern (sim/pattern/mid360_pattern.csv)"
bash scripts/check_pattern.sh || note_fail "check_pattern.sh (see README.md)"

step "unit tests"
python3 scripts/archive/harness/test-stall-gate.py || note_fail "test-stall-gate.py"
python3 scripts/check_thin_args.py || note_fail "check_thin_args.py"
python3 tests/test_metrics.py || note_fail "test_metrics.py (S2 multi-scale / no-padding regression)"
python3 tests/test_mission_pacer.py || note_fail "test_mission_pacer.py"
python3 tests/test_validation_worlds.py || note_fail "test_validation_worlds.py"
python3 tests/test_score_sitl.py || note_fail "test_score_sitl.py"
python3 tests/test_segmented_raycast.py || note_fail "test_segmented_raycast.py"

step "0-flight handover audit (per-leg pass-by; SKIP without runs)"
if [ -d .runs/missionA-phase180b-01-01 ]; then
  if python3 scripts/check_handover_via.py --tag phase180b-01-01 > /tmp/gate_handover_via.txt 2>&1; then
    tail -1 /tmp/gate_handover_via.txt
  else
    tail -20 /tmp/gate_handover_via.txt
    note_fail "check_handover_via.py on phase180b-01-01 (a pacer corner is not passed)"
  fi
else
  echo "   SKIP (no phase180b-01-01 run in .runs)"
fi

step "Phase 2 recording base: rosbag2 -> CSV derivation (synthetic, no flight)"
# KNOWN FLAKE (2026-11-28): the rosbag2 playback probe intermittently loses its ROS graph when the host is
# loaded (round45-50: ~1 in 5 gate runs with no code change).  One immediate retry keeps the gate honest
# without hiding a real derivation regression: a genuine break fails both attempts.
# BUILD-DEPENDENT PROBE (deployability 2026-12-02): the bag check needs the built ROS workspaces and a
# live DDS graph, so it cannot pass on a fresh clone before `setup/build.sh`.  Skip it with a loud note
# instead of failing a gate that a new user runs first; it runs normally once the workspaces exist.
if [ ! -f "$WS_SUPER/install/setup.bash" ] || [ ! -f "$LIO_WS/install/setup.bash" ]; then
  echo "   SKIPPED: rosbag2 pipeline probe needs the built workspaces -- run bash setup/build.sh first, then re-run the gate"
else
  if ! python3 tests/check_bag_pipeline.py; then
    echo "   (bag pipeline probe failed once -- retrying with a clean harness)"
    bash scripts/clean_harness.sh >/dev/null 2>&1 || true
    sleep 2
    python3 tests/check_bag_pipeline.py || note_fail "check_bag_pipeline.py (rosbag2 -> CSV derivation, 2 attempts)"
  fi
fi
python3 tests/check_timebase.py || note_fail "check_timebase.py (D4 truth time base: t_sim_us + manifest mapping)"
python3 tests/check_nav_gates.py || note_fail "check_nav_gates.py (Phase 3: explicit extnav refusal table)"
python3 tests/check_pva_wire.py || note_fail "check_pva_wire.py (PVA MAVLink and extnav packets)"
python3 tests/check_traj_error.py || note_fail "check_traj_error.py (Phase 5 extras: APE/RPE + manifest completeness)"
python3 tests/check_criteria_v2.py || note_fail "check_criteria_v2.py (P0 v2 switch is opt-in; default v1 unchanged)"
# ON-DEMAND, NOT IN THE GATE: `tests/check_rviz_replay.sh` is a visualisation smoke test (bag playback +
# /viz topics + the world_w->lio_world TF).  MEASURED 2026-11-25: in a full gate run the ROS graph probes
# intermittently lose the (heavy, 3x bag playback) graph while the replay itself is healthy -- a flaky test
# is worse than no test because it hides real regressions.  The replay entry point is still verified by
# hand and recorded in docs/PIPELINE.md §Phase 4; run the test when touching the rviz/TF adapter:
#     bash tests/check_rviz_replay.sh            # SKIPs when there is no bag
# (it is kept out of the gate deliberately; do not add it back without making the probes deterministic.)

step "Phase 3 merged MAVLink client (SITL, no flight): 84/331 rates, frame conversion, extnav age gate"
# Same known flake as the bag probe: this SITL+Super-LIO smoke test can lose /lio/robo/odom when the host is
# loaded (round 50: failed once, passed immediately after clean_harness with no code change).  One retry,
# both attempts must fail to fail the gate.
if ! bash tests/check_fcu_client.sh; then
  echo "   (fcu_client probe failed once -- retrying with a clean harness)"
  bash scripts/clean_harness.sh >/dev/null 2>&1 || true
  sleep 2
  bash tests/check_fcu_client.sh || note_fail "check_fcu_client.sh (merged fcu_client transport, 2 attempts)"
fi
bash tests/check_launch_matrix.sh || note_fail "check_launch_matrix.sh (one FCU implementation: merged | legacy rollback)"
bash tests/check_super_velocity_wiring.sh || note_fail "check_super_velocity_wiring.sh (LIO velocity -> rog_map -> SUPER hot_start)"

step "path policy"
bash tests/no_abs_paths.sh || note_fail "no_abs_paths.sh"

step "release documents and local links"
bash scripts/check_evidence_links.sh || note_fail "check_evidence_links.sh"

step "tool smoke: every python tool IMPORTS cleanly (a broken import is the real failure here)"
# Not every historical tool has a CLI (`--help` legitimately exits 2 for positional-only tools), so the
# check is: the interpreter must not die with a traceback on import/startup.  A tool that prints its usage
# and exits 2 is fine; a tool that raises ImportError/NameError is not.
k=0
guard() {   # md5 of every SPEC-frozen input; a tool must never change them
  find config params worlds calib -type f 2>/dev/null | sort | xargs md5sum 2>/dev/null | md5sum | cut -d' ' -f1
}
before_g=$(guard)
skipped=0
for f in scripts/*.py; do
  case "$(basename "$f")" in
    _paths.py) continue ;;
  esac
  # positional-only tools (no argparse) cannot answer --help; running them with it makes them read
  # "--help" as a filename, which looks like a crash and tells us nothing.  Skip them by construction.
  if ! grep -q "argparse.ArgumentParser" "$f"; then skipped=$((skipped + 1)); continue; fi
  out=$(timeout 20 python3 "$f" --help 2>&1)
  if printf '%s' "$out" | grep -q -e "Traceback (most recent call last)" -e "ModuleNotFoundError" -e "ImportError"; then
    echo "   broken on startup: $f"
    printf '%s\n' "$out" | grep -e "Error" | head -1 | sed 's/^/        /'
    k=$((k + 1))
  fi
  if [ "$(guard)" != "$before_g" ]; then
    echo "   !! $f MODIFIED a SPEC-frozen input (config/params/worlds/calib) -- restoring"
    git checkout -- config params worlds calib 2>/dev/null || true
    before_g=$(guard)
    k=$((k + 1))
  fi
done
echo "   $k tool(s) broken, $skipped skipped (no argparse)"
[ "$k" -gt 0 ] && note_fail "$k tool(s) fail to start (or write to a frozen input)"

echo
if [ "$fail" -eq 0 ]; then echo "GATE: PASS"; exit 0; fi
echo "GATE: FAIL"; exit 1
