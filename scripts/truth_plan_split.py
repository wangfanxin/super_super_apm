#!/usr/bin/env python3
"""truth_plan_split.py -- truth (tap) vs plan (published /plan/cmd) error decomposition.

The owner's key metric: how far the FLOWN truth is from the PLANNED/COMMANDED path, split into
  * time-aligned magnitude            |truth - cmd|            (includes along-track phase)
  * geometric distance                 truth -> cmd path       (lateral/shape, no phase)
  * along-track (signed, -=lagging)    on the cmd velocity direction
  * cross-track (signed)               perpendicular to it
  * corner band vs straight legs, low vs high speed
  * subsystem: loc = truth - EKF, trk = EKF - cmd
Frame: tap pe/pn = East/North; setpoints cmd_* = W (East/North/Up), vel_* = cmd velocity.
Usage: python3 scripts/truth_plan_split.py --tag g1a-01-01 [--json out.json]
"""
import argparse, csv, json, os
import numpy as np

HEX = np.array([[10., 0.], [5., 8.660254], [-5., 8.660254], [-10., 0.], [-5., -8.660254], [5., -8.660254]])


def run_dir(tag):
    for root in (".runs", os.path.expanduser("~/whitf_runs")):
        if root and os.path.isdir(root):
            for name in sorted(os.listdir(root)):
                if name == f"missionA-{tag}" or name.endswith(f"-{tag}"):
                    p = os.path.join(root, name)
                    if os.path.isdir(p):
                        return p
    raise SystemExit(f"run dir for {tag} not found")


def rows(p):
    with open(p) as fh:
        return list(csv.DictReader(fh))


def dec(mask, vec, u):
    a = vec[mask] @ np.eye(2)
    along = float(np.nanpercentile(vec[mask][:, 0] * u[mask, 0] + vec[mask][:, 1] * u[mask, 1], 50)) if mask.any() else float("nan")
    return along


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    d = run_dir(a.tag)
    tap = rows(os.path.join(d, "tap.csv"))
    tap_tcol = "t_sim_us" if "t_sim_us" in (tap[0] if tap else {}) else "t_us"
    sp = rows(os.path.join(d, "setpoints.csv"))
    t = np.array([float(r[tap_tcol]) * 1e-6 for r in tap])
    tE = np.array([float(r["pe"]) for r in tap]); tN = np.array([float(r["pn"]) for r in tap]); tU = -np.array([float(r["pd"]) for r in tap])
    ts = np.array([float(r["t_sim_us"]) * 1e-6 for r in sp])
    cE = np.array([float(r["cmd_x"]) for r in sp]); cN = np.array([float(r["cmd_y"]) for r in sp])
    vE = np.array([float(r["vel_x"]) for r in sp]); vN = np.array([float(r["vel_y"]) for r in sp])
    fE = np.array([float(r["fcu_x"]) for r in sp]); fN = np.array([float(r["fcu_y"]) for r in sp])
    ok = (t > 35) & (t < t[-1] - 12) & (np.abs(tU - 2.0) < 0.9) & (t >= ts[0]) & (t <= ts[-1])
    tt = t[ok]
    cEi = np.interp(tt, ts, cE); cNi = np.interp(tt, ts, cN)
    vEi = np.interp(tt, ts, vE); vNi = np.interp(tt, ts, vN)
    fEi = np.interp(tt, ts, fE); fNi = np.interp(tt, ts, fN)
    e = np.column_stack([tE[ok] - cEi, tN[ok] - cNi])
    loc = np.column_stack([tE[ok] - fEi, tN[ok] - fNi])
    trk = np.column_stack([fEi - cEi, fNi - cNi])
    spd = np.hypot(vEi, vNi); u = np.zeros_like(e)
    m = spd > 0.25
    u[m, 0] = vEi[m] / spd[m]; u[m, 1] = vNi[m] / spd[m]
    along = np.where(m, e[:, 0] * u[:, 0] + e[:, 1] * u[:, 1], np.nan)
    cross = np.where(m, u[:, 0] * e[:, 1] - u[:, 1] * e[:, 0], np.nan)
    corner = np.min(np.linalg.norm(np.column_stack([cEi, cNi])[:, None, :] - HEX[None, :, :], axis=2), axis=1) < 2.0
    low = spd < 0.6
    P = np.column_stack([cEi, cNi])
    ref = P[:: max(1, len(P) // 4000)]
    try:
        from scipy.spatial import cKDTree
        geo, _ = cKDTree(ref).query(np.column_stack([tE[ok], tN[ok]]))
    except Exception:  # noqa: BLE001
        geo = np.full(len(tt), np.nan)

    def st(v, prefix=""):
        return {"p50": round(float(np.nanpercentile(v, 50)), 4), "p90": round(float(np.nanpercentile(v, 90)), 4),
                "p99": round(float(np.nanpercentile(v, 99)), 4), "max": round(float(np.nanmax(v)), 4)}

    out = {"tag": a.tag, "run": d,
           "truth_cmd": {"abs": st(np.hypot(e[:, 0], e[:, 1])), "along": st(np.abs(along)), "cross": st(np.abs(cross))},
           "geo": st(geo), "corner": st(np.hypot(e[:, 0], e[:, 1])[corner]),
           "leg": st(np.hypot(e[:, 0], e[:, 1])[~corner]),
           "low": st(np.hypot(e[:, 0], e[:, 1])[low]), "high": st(np.hypot(e[:, 0], e[:, 1])[~low]),
           "loc": st(np.hypot(loc[:, 0], loc[:, 1])), "trk": st(np.hypot(trk[:, 0], trk[:, 1]))}
    print("== %s truth-vs-plan" % a.tag)
    for k in ("truth_cmd.abs", "truth_cmd.along", "truth_cmd.cross", "geo", "corner", "leg", "low", "high", "loc", "trk"):
        o = out
        for kk in k.split("."):
            o = o[kk]
        print("  %-16s p50 %.3f  p90 %.3f  p99 %.3f  max %.3f" % (k, o["p50"], o["p90"], o["p99"], o["max"]))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
        print("json:", a.json)


if __name__ == "__main__":
    main()
