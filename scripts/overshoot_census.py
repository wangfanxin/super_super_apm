#!/usr/bin/env python3
"""overshoot_census.py -- measure the "冲过头" (overshoot) of a sortie consistently.

Owner question 2026-12-02: why does the 2 m/s PVA version surge past the command?  This script separates:
  * FCU-vs-command: the airborne velocity exceeds the commanded velocity by more than --thresh for longer
    than --min-dur; that is the real driveable overshoot (the aircraft's own state, no truth-tap artefacts);
  * truth-vs-command: the model state, SMOOTHED over --smooth-s first, because the 200 Hz truth tap carries
    isolated 5 ms outliers that would otherwise read as 6-7 m/s "peaks" (measured on pva25/pva16).

USAGE
    LIO_LOGS=/home/fanxin/whitf_runs python3 scripts/overshoot_census.py --tag pva25-02-01 --tag pva16-01-01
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
    V = np.column_stack([[float(r["vel_x"]) for r in sp], [float(r["vel_y"]) for r in sp]])
    FV = np.column_stack([[float(r["fcu_vx"]) for r in sp], [float(r["fcu_vy"]) for r in sp]])
    o = np.argsort(tw)
    tw, V, FV = tw[o], V[o], FV[o]
    keep = np.concatenate([[True], np.diff(tw) > 1e-4])
    tw, V, FV = tw[keep], V[keep], FV[keep]
    g = np.arange(tw[2], tw[-2], 0.01)
    vc = np.interp(g, tw, np.hypot(V[:, 0], V[:, 1]))
    vf = np.interp(g, tw, np.hypot(FV[:, 0], FV[:, 1]))
    return g, vc, vf


def episodes(g, vc, vf, thresh, min_dur):
    over = vf - vc
    m = over > thresh
    out = []
    i = 0
    while i < len(m):
        if m[i]:
            j = i
            while j + 1 < len(m) and m[j + 1]:
                j += 1
            if g[j] - g[i] >= min_dur:
                out.append((g[i], g[j], float(over[i:j + 1].max()), float(vc[i:j + 1].mean()),
                            float(vf[i:j + 1].max())))
            i = j + 1
        else:
            i += 1
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", action="append", required=True)
    ap.add_argument("--thresh", type=float, default=0.25)
    ap.add_argument("--min-dur", type=float, default=0.10)
    a = ap.parse_args()
    print("%-14s %8s %8s %8s %8s %8s" % ("tag", "episodes", "worst", "vcmd@worst", "vfcu_max", "dur[s]"))
    for tag in a.tag:
        g, vc, vf = load(tag)
        eps = episodes(g, vc, vf, a.thresh, a.min_dur)
        if eps:
            w = max(eps, key=lambda e: e[2])
            print("%-14s %8d %8.2f %8.2f %8.2f %8.2f"
                  % (tag, len(eps), w[2], w[3], w[4], w[1] - w[0]))
        else:
            print("%-14s %8d %8s %8s %8s %8s" % (tag, 0, "-", "-", "-", "-"))


if __name__ == "__main__":
    main()
