#!/usr/bin/env python3
"""framework_audit.py -- one-shot audit of the six framework issues for a sortie.

Prints a compact table so every report can state F1..F6 status with numbers:
  F1 reference continuity : |dv| per 10 ms, violations (|dv| > a_max*dt), jerk p99/max
  F2 rest2rest            : count of near-stop events (reference speed < 0.10 m/s, separated by motion)
  F3 plan-localisation    : cmd body-edge margin p10/min/%<0  (needs the world pillars)
  F4 timing/links         : nav age p50/p90/p99/max, LIO t_us max gap (frozen feed detection), H6 detail
  F5 feed-forward         : setpoint mode / BRIDGE_FIELDS from manifest, PSC FF parms if present
  F6 scaling rule         : current speed-level parameters (informational)

Usage: python3 scripts/framework_audit.py --tag t7a-01-01 [--world sim/worlds/forest_hex12.yaml]
"""
import argparse, csv, json, os, sys
import numpy as np

HEX = np.array([[10., 0.], [5., 8.660254], [-5., 8.660254], [-10., 0.], [-5., -8.660254], [5., -8.660254]])


def run_dir(tag):
    for name in sorted(os.listdir(".runs")):
        if name == f"missionA-{tag}" or name.endswith(f"-{tag}"):
            return os.path.join(".runs", name)
    raise SystemExit("run dir not found: " + tag)


def rows(p):
    with open(p) as fh:
        return list(csv.DictReader(fh))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--world", default="sim/worlds/forest_hex12.yaml")
    ap.add_argument("--a-max", type=float, default=6.0)
    ap.add_argument("--jerk-max", type=float, default=130.0)
    a = ap.parse_args()
    d = run_dir(a.tag)
    print("== framework audit: %s" % a.tag)
    # ---------- F1 / F2 ----------
    sp = rows(os.path.join(d, "setpoints.csv"))
    ts = np.array([float(r["t_sim_us"]) * 1e-6 for r in sp])
    v = np.column_stack([[float(r["vel_x"]) for r in sp], [float(r["vel_y"]) for r in sp]])
    acc = np.column_stack([[float(r["acc_x"]) for r in sp], [float(r["acc_y"]) for r in sp]])
    dt = np.diff(ts)
    good = (dt > 0.002) & (dt < 0.05)
    dv = np.linalg.norm(np.diff(v, axis=0), axis=1)[good] / dt[good]
    viol = int((np.abs(dv) > a.a_max).sum())
    da = np.linalg.norm(np.diff(acc, axis=0), axis=1)[good] / dt[good]
    jerk = da
    # handover-level audit (rest2rest definition lives in handover_audit.py)
    ho_txt = "n/a"
    rest = None
    try:
        sys.path.insert(0, "scripts")
        import handover_audit
        o = handover_audit.audited(d, a.tag)
        h = o.get("handovers") or []
        rest = sum(1 for x in h if x.get("rest_old") or x.get("rest_new"))
        if h:
            rate = np.array([x["dv_rate"] for x in h]); dvh = np.array([x["dv"] for x in h])
            hard = sum(1 for x in h if x["dv"] > 0.2 or x["angle"] > 20.0 or x["dp"] > 0.05)
            ho_txt = "handovers %d, |dv|/dt p50 %.1f p90 %.1f max %.1f m/s2, rest2rest %d, hard %d" % (
                len(h), np.percentile(rate, 50), np.percentile(rate, 90), rate.max(), rest, hard)
    except Exception as exc:  # noqa: BLE001
        ho_txt = "handover audit n/a (%s)" % exc
    print("  F1 continuity : tick dv p99 %.1f max %.1f m/s2 | violations>|%.1f|: %d | tick jerk p99 %.0f max %.0f"
          % (np.percentile(dv, 99), dv.max(), a.a_max, viol, np.percentile(jerk, 99), jerk.max()))
    print("  F1 handovers  : %s" % ho_txt)
    stops = rest if rest is not None else -1
    print("  F2 rest2rest  : %s (rest handovers from handover_audit; -1 = audit n/a)" % stops)
    # ---------- F3 ----------
    try:
        sys.path.insert(0, "scripts")
        import _plot_obstacles as OBS
        import yaml
        w = yaml.safe_load(open(a.world, encoding="utf-8"))
        pil = w["pillars"]
        zs = float((w.get("pillar_geometry") or {}).get("z_split", 2.1))
        tap = rows(os.path.join(d, "tap.csv"))
        t = np.array([float(r["t_sim_us"]) * 1e-6 for r in tap])
        u = -np.array([float(r["pd"]) for r in tap])
        fly = (u >= 1.0) & (u <= 4.0)
        cE = np.array([float(r["cmd_x"]) for r in sp]); cN = np.array([float(r["cmd_y"]) for r in sp])
        cU = np.array([float(r["cmd_z"]) for r in sp])
        ti = np.array([float(r["t_sim_us"]) * 1e-6 for r in tap])
        fly &= (ti >= ts.min()) & (ti <= ts.max())
        C = np.column_stack([np.interp(ti[fly], ts, cE), np.interp(ti[fly], ts, cN)])
        bm = OBS.body_margin(C, pil, np.interp(ti[fly], ts, cU), 0.10, zs)
        print("  F3 clearance  : cmd body-edge margin p10 %.3f min %.3f  <0: %.2f%%"
              % (np.percentile(bm, 10), bm.min(), 100 * np.mean(bm < 0)))
    except Exception as exc:  # noqa: BLE001
        print("  F3 clearance  : n/a (%s)" % exc)
    # ---------- F4 ----------
    try:
        nav = rows(os.path.join(d, "nav.csv"))
        ag = np.array([float(r["age_s"]) for r in nav]) * 1e3
        print("  F4 timing     : nav age p50 %.1f p99 %.1f max %.0f ms" % (np.percentile(ag, 50), np.percentile(ag, 99), ag.max()))
    except Exception:
        print("  F4 timing     : nav n/a")
    try:
        lio = rows(os.path.join(d, "lio.csv"))
        tl = np.array([float(r["t_us"]) * 1e-6 for r in lio])
        print("  F4 lio gaps   : max dt %.1f ms (frozen feed if > 100 ms)" % ((np.max(np.diff(tl)) * 1e3) if len(tl) > 1 else -1))
    except Exception:
        print("  F4 lio gaps   : n/a")
    try:
        ac = json.load(open(os.path.join(d, "accept.json")))
        r = {x["id"]: x for x in ac["rows"]}
        print("  F4 H6         : %s | fails: %s" % (r["H6"].get("ok"),
              ",".join(k for k, x in r.items() if x.get("ok") is False) or "none"))
    except Exception:
        print("  F4 H6         : n/a")
    # ---------- F5 / F6 ----------
    try:
        man = json.load(open(os.path.join(d, "manifest.json")))
        argv = " ".join(man.get("argv") or []) if isinstance(man.get("argv"), list) else str(man.get("argv"))
        mode = "posvelacc" if "posvelacc" in argv else ("posvel" if "posvel" in argv else "pos")
        extra = str(man.get("extra") or "")
        ff = "on" if ("FF" in extra and "posvelacc" in mode) else "off"
        print("  F5 FF         : setpoint mode %s, ref-accel feedforward %s" % (mode, ff))
        print("  F6 scaling    : speed level params in manifest: %s" % (str(man.get("planner"))[:110]))
    except Exception:
        print("  F5/F6         : manifest n/a")


if __name__ == "__main__":
    main()
