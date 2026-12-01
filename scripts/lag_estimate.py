#!/usr/bin/env python3
"""lag_estimate.py -- estimate the closed-loop tracking lag from a sortie's logs.

The speed frontier is governed by the repository's measured law deep(v) = 0.154*v - 0.014 (deepest lateral
reference-tracking deviation grows linearly with speed).  The physical meaning of the slope is a LAG: on a
straight segment the trajectory-following controller sees the command tau seconds late, so the velocity error
along the acceleration direction is ~ tau*|a|.  This script estimates tau (and reports deep p90) from the
recorded setpoints so the cost of a controller change can be predicted before flying.

USAGE
    LIO_LOGS=/home/fanxin/whitf_runs python3 scripts/lag_estimate.py --tag ctl35-01-01 --tag v15c-02-01
"""
import argparse
import csv
import os
import sys

import numpy as np

RUNDIR = os.environ.get("LIO_LOGS", "/home/fanxin/whitf_runs")


def load(tag):
    d = os.path.join(RUNDIR, "missionA-" + tag)
    sp = list(csv.DictReader(open(os.path.join(d, "setpoints.csv"))))
    tw = np.array([float(r["t_wall"]) for r in sp])
    cols = {}
    for name, keys in (("C", ("cmd_x", "cmd_y")), ("F", ("fcu_x", "fcu_y")),
                       ("VC", ("vel_x", "vel_y")), ("VF", ("fcu_vx", "fcu_vy"))):
        cols[name] = np.column_stack([[float(r[k]) for r in sp] for k in keys])
    o = np.argsort(tw)
    tw = tw[o]
    for k in cols:
        cols[k] = cols[k][o]
    keep = np.concatenate([[True], np.diff(tw) > 1e-4])
    tw = tw[keep]
    for k in cols:
        cols[k] = cols[k][keep]
    g = np.arange(tw[2], tw[-2], 0.01)
    out = {}
    for k in cols:
        out[k] = np.column_stack([np.interp(g, tw, cols[k][:, i]) for i in range(2)])
    out["t"] = g
    return out


def estimate(tag):
    d = load(tag)
    dt = 0.01
    X, Y = d["C"][:, 0], d["C"][:, 1]
    FX, FY = d["F"][:, 0], d["F"][:, 1]
    VX, VY = d["VC"][:, 0], d["VC"][:, 1]
    FVX, FVY = d["VF"][:, 0], d["VF"][:, 1]
    AX, AY = np.gradient(VX, dt), np.gradient(VY, dt)
    dX, dY = np.gradient(X, dt), np.gradient(Y, dt)
    ddX, ddY = np.gradient(dX, dt), np.gradient(dY, dt)
    curv = np.abs(dX * ddY - dY * ddX) / np.maximum((dX * dX + dY * dY) ** 1.5, 1e-9)
    speed = np.hypot(VX, VY)
    ev = np.hypot(VX - FVX, VY - FVY)
    an = np.hypot(AX, AY)
    m = (speed > 0.8) & (curv < 0.2) & (an > 0.15)
    tau = float(np.median((ev * an)[m] / (an[m] ** 2))) if m.sum() > 50 else float("nan")
    deep = float(np.percentile(np.hypot(X - FX, Y - FY), 90))
    vt = float(np.percentile(speed, 90))
    return dict(tag=tag, v=vt, tau=tau, deep=deep, law=0.154 * vt - 0.014, n=int(m.sum()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", action="append", required=True)
    a = ap.parse_args()
    print("%-14s %5s %8s %8s %8s %6s" % ("tag", "v90", "tau[s]", "deep_p90", "law", "n"))
    for t in a.tag:
        r = estimate(t)
        print("%-14s %5.2f %8.3f %8.3f %8.3f %6d" % (r["tag"], r["v"], r["tau"], r["deep"], r["law"], r["n"]))


if __name__ == "__main__":
    main()
