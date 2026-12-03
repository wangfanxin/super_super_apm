#!/usr/bin/env bash
# check_fcu_client.sh -- no-flight acceptance for the PHASE 3 merged MAVLink client.
#
#   SITL (unpatched, no flight)  <-- ONE MAVLink link -->  bridge_nodes/mavlink/fcu_client.py --bench
#                                                                    ^
#                                        tests/fake_fcu_inputs.py (lio/truth/plan + trigger)
#
# PASS means: ODOMETRY #331 at ~nav-hz over the REAL connection, SET_POSITION_TARGET_LOCAL_NED #84 at
# >=40 Hz once the trigger arrives, the production CSV headers/rows are written, and the extnav AGE GATE
# stops #331 when the LIO stream stops.  No arming, no lidar, no planner: this test is about the merged
# client's transport, frames and gates.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$R" || exit 1
. setup/env.sh
set +u
. "$LIO_WS/install/setup.bash" 2>/dev/null
. "$WS_SUPER/install/setup.bash" 2>/dev/null
set -u
BIN=$ARDUPILOT_ROOT/build/sitl/bin/arducopter
if [ ! -x "$BIN" ]; then
    echo "fcu client bench: SKIP (no SITL binary at $BIN)"
    exit 0
fi
D=$(mktemp -d)
SITL="" ; FAKE=""
cleanup() {
    for p in "$FAKE" "$SITL"; do [ -n "$p" ] && kill "$p" 2>/dev/null; done
    return 0
}
trap cleanup EXIT
(cd "$D" && exec "$BIN" --model x --speedup 1 -I0 --home -35.363261,149.165230,584,0 \
    --serial0 tcp:5890 --serial1 tcp:5891 --serial2 tcp:5892 --serial3 tcp:5893 \
    > "$D/sitl.log" 2>&1) &
SITL=$!
for _ in $(seq 1 300); do grep -q "bind port 5890" "$D/sitl.log" 2>/dev/null && break; sleep 0.1; done
python3 tests/fake_fcu_inputs.py --seconds 13 --lio-stop-after 6 > "$D/fake.log" 2>&1 &
FAKE=$!
sleep 1
python3 bridge_nodes/mavlink/fcu_client.py --bench --bench-seconds 10 \
    --mav tcp:127.0.0.1:5890 \
    --nav-max-age-s 0.25 --fields posvelacc \
    --calib-file "$R/calib/calib.json" \
    --setpoint-log "$D/setpoints.csv" --wire-log "$D/wire.csv" --nav-log "$D/nav.csv" \
    --phase-log "$D/phase.csv" \
    > "$D/fcu.log" 2>&1
RC=$?
python3 - "$D" <<'INNER'
import csv, os, sys
path = sys.argv[1] + "/nav.csv"
rows = list(csv.DictReader(open(path))) if os.path.isfile(path) else []
if rows:
    sent = [r for r in rows if int(r["t_feed_us"])]
    feeds = [int(r["t_feed_us"]) for r in sent]
    mono = len(feeds) > 10 and all(b > a for a, b in zip(feeds, feeds[1:]))
    source_stamp = all(r["t_feed_us"] == r["t_us"] for r in sent)
    print("nav.csv: %d transmitted samples, monotonic=%s, matches LIO stamp=%s"
          % (len(sent), mono, source_stamp))
    if not (mono and source_stamp):
        raise SystemExit(1)
    # PHASE 3 closeout gates: quality/reset_counter are now FIELDS, and the age gate must refuse (reason 2)
    # after tests/fake_fcu_inputs.py stops the LIO stream at t=6 s (bench runs ~10 s).
    if "quality" not in rows[0] or "reset_counter" not in rows[0]:
        print("nav.csv: FAIL -- quality/reset_counter columns missing (Phase 3 gates not wired)")
        raise SystemExit(1)
    quals = sorted({int(r["quality"]) for r in rows})
    resets = sorted({int(r["reset_counter"]) for r in rows})
    reasons = sorted({int(r["refused"]) for r in rows})
    print("nav.csv: quality=%s reset_counter=%s refused=%s"
          % (quals, resets, reasons))
    if quals != [100] or resets != [0] or reasons != [0, 2]:
        print("nav.csv: FAIL -- expected healthy packets followed by age refusals")
        raise SystemExit(1)
else:
    print("nav.csv: MISSING")
    raise SystemExit(1)
INNER
CSV_RC=$?
tail -3 "$D/fcu.log"

echo "logs: $D (fcu.log, setpoints.csv, wire.csv)"
if [ "$RC" -ne 0 ]; then
    exit "$RC"
fi
exit "$CSV_RC"
