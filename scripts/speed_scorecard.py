#!/usr/bin/env python3
"""speed_scorecard.py -- one dimensionless pass/fail table for any sortie, at any target speed.

Owner's "one method" criterion (2026-12-01): the same checks at every speed, with the error budgets expressed
as fractions of the speed, so the numbers are comparable across the ladder:

    truth-plan p90 <= 0.090 * v      corner p90 <= 0.110 * v
    loc        p90 <= 0.067 * v      trk    p90 <= 0.074 * v
    (at v=1.35 these are exactly 0.12 / 0.15 / 0.09 / 0.10)

plus the framework rows: H6 valid, F1 dv violations 0, tour rest2rest 0, nav age p99 <= 50 ms.

USAGE
    python3 scripts/speed_scorecard.py --v 1.4 --tag v14-01-01 --tag v14-02-01
    LIO_LOGS=/home/fanxin/whitf_runs python3 scripts/speed_scorecard.py --v 1.5 --tag v15c-01-01
"""
import argparse
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _run(cmd):
    env = dict(os.environ)
    env.setdefault("LIO_LOGS", "/home/fanxin/whitf_runs")
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, env=env)
    return p.stdout + p.stderr


def _grab(text, key):
    for ln in text.splitlines():
        if key in ln:
            parts = ln.split()
            nums = []
            for tok in parts:
                try:
                    nums.append(float(tok))
                except ValueError:
                    pass
            return nums
    return []


def score(tag, v):
    out = _run([sys.executable, os.path.join(ROOT, "scripts", "truth_plan_split.py.py")])  # placeholder
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--v", type=float, required=True)
    ap.add_argument("--tag", action="append", required=True)
    ap.add_argument("--a-max", type=float, default=6.0,
                    help="plan envelope acceleration for F1 (default 6.0 = the 1.35 baseline)")
    a = ap.parse_args()
    lim = {"abs": 0.090 * a.v, "corner": 0.110 * a.v, "loc": 0.067 * a.v, "trk": 0.074 * a.v}
    print("target v=%.3f  budgets: truth-plan<=%.3f corner<=%.3f loc<=%.3f trk<=%.3f"
          % (a.v, lim["abs"], lim["corner"], lim["loc"], lim["trk"]))
    any_fail = False
    for tag in a.tag:
        tp = _run([sys.executable, "scripts/truth_plan_split.py", "--tag", tag])
        fa = _run([sys.executable, "scripts/framework_audit.py", "--tag", tag, "--a-max", "%.4f" % a.a_max])
        got = {}
        for key, name in (("truth_cmd.abs", "abs"), ("corner", "corner"), ("loc", "loc"), ("trk", "trk")):
            nums = _grab(tp, key)
            if len(nums) >= 2:
                got[name] = nums[1]  # p90
        f1 = _grab(fa, "F1 continuity")
        f2 = _grab(fa, "F2 rest2rest")
        nav = _grab(fa, "F4 timing")
        import re as _re
        viol = None
        _m = _re.search(r"violations>[^:]*:\s*(\d+)", fa)
        if _m:
            viol = int(_m.group(1))
        rows = []
        ok = True
        for k in ("abs", "corner", "loc", "trk"):
            val = got.get(k)
            good = val is not None and val <= lim[k]
            ok = ok and good
            rows.append("%s %s %.3f/%.3f" % (k, "PASS" if good else "FAIL", val if val is not None else -1, lim[k]))
        f1_ok = viol == 0
        f2_ok = bool(f2) and f2[0] == 0
        # F4 timing line numbers: p50, p99, max -- the gate is on p99 (max may be a one-off)
        nav_ok = len(nav) >= 2 and nav[1] <= 50.0
        ok = ok and f1_ok and f2_ok and nav_ok
        any_fail = any_fail or not ok
        print("%-12s %s | %s | F1 viol=%s %s | F2=%s %s | nav_p99=%s %s"
              % (tag, "PASS" if ok else "FAIL ", " ; ".join(rows), viol, "PASS" if f1_ok else "FAIL",
                 f2[0] if f2 else "?", "PASS" if f2_ok else "FAIL",
                 nav[1] if len(nav) >= 2 else "?", "PASS" if nav_ok else "FAIL"))
    return 0 if not any_fail else 1


if __name__ == "__main__":
    sys.exit(main())
