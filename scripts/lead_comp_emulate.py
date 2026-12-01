#!/usr/bin/env python3
"""lead_comp_emulate.py -- predict the effect of command lead compensation from an existing flight.

The bridge's BRIDGE_LEAD_S advances the forwarded position along its own velocity by lead_s*v.  This script
replays a recorded sortie and computes, for a range of lead times, the resulting tracking error
|(cmd + lead*v_cmd) - EKF| so the lead can be chosen and its stability risk bounded before flying.

USAGE
    LIO_LOGS=/home/fanxin/whitf_runs python3 scripts/lead_comp_emulate.py --tag ctl35-01-01
"""
import argparse
import csv
import os

import numpy as np

RUNDIR = os.environ.get("LIO_LOGS", "/home/fanxin/whitf_runs")


def load(tag):
    d = os.path.join(RUNDIR, "missionA-" + tag)
    sp = list(csv.DictReader(open(os.path.join(d, "setpoints.csv"))))
    tw = np.array([float(r["t_wall"]) for r in sp])
    C = np.column_stack([[float(r["cmd_x"]) for r in sp], [float(r["cmd_y"]) for r in sp]])
    F = np.column_stack([[float(r["fcu_x"]) for r in sp], [float(r["fcu_y"]) for r in sp]])
    o = np.argsort(tw)
    tw, C, F = tw[o], C[o], F[o]
    g = np.concatenate([[True], np.diff(tw) > 1e-4])
    tw, C, F = tw[g], C[g], F[g]
    grid = np.arange(tw[2], tw[-2], 0.01)
    Cg = np.column_stack([np.interp(grid, tw, C[:, i]) for i in range(2)])
    Fg = np.column_stack([np.interp(grid, tw, F[:, i]) for i in range(2)])
    return Cg, Fg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", action="append", required=True)
    a = ap.parse_args()
    leads = np.arange(0.0, 0.51, 0.05)
    for tag in a.tag:
        C, F = load(tag)
        V = np.gradient(C, 0.01, axis=0)
        base = np.percentile(np.hypot(*(C - F).T), 90)
        best = (1e9, 0.0)
        print("== %s  (lead=0 trk p90 %.3f)" % (tag, base))
        for L in leads:
            P = C + L * V
            e = np.hypot(*(P - F).T)
            p90 = float(np.percentile(e, 90))
            flag = ""
            if p90 < best[0] - 1e-9:
                best = (p90, L)
                flag = "  <-- best so far"
            print("   lead %.2f s -> trk p90 %.3f%s" % (L, p90, flag))
        print("   BEST lead %.2f s -> p90 %.3f (%.0f%% better)" % (best[1], best[0], 100 * (1 - best[0] / base)))


if __name__ == "__main__":
    main()
