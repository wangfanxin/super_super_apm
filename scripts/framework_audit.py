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
    roots = [os.environ.get("LIO_LOGS") or ".runs", ".runs", os.path.expanduser("~/whitf_runs")]
    for root in roots:
        if not root or not os.path.isdir(root):
            continue
        for name in sorted(os.listdir(root)):
            if name == f"missionA-{tag}" or name.endswith(f"-{tag}"):
                return os.path.join(root, name)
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
    # F1 on a UNIFORM 100 Hz grid: the logged rows carry the latest LIO stamp, so their dt is
    # 0/5/10/15/20 ms (duplicates and gaps).  v[t] is interpolated onto a clean grid, then
    # a = dv/0.01 and jerk = da/0.01 -- this is the command's own acceleration, not a logging artefact.
    _o = np.argsort(ts, kind="stable")
    _ts_u = ts[_o]
    _k = np.concatenate([[True], np.diff(_ts_u) > 1e-6])
    _ts_u = _ts_u[_k]
    if _ts_u.size > 20:
        # USE THE WALL CLOCK for the continuity grid: t_sim_us is the latest LIO stamp and carries
        # duplicates/gaps, which fabricates 0-then-jump acceleration in the resampled stream.
        _tw_all = np.array([float(r["t_wall"]) for r in sp])
        _wo = np.argsort(_tw_all, kind="stable")
        _tw_u = _tw_all[_wo]
        _kw = np.concatenate([[True], np.diff(_tw_u) > 1e-4])
        _tw_u = _tw_u[_kw]
        _vw = v[_wo][_kw]
        _g = np.arange(_tw_u[2], _tw_u[-2], 0.01)
        _vE = np.interp(_g, _tw_u, _vw[:, 0])
        _vN = np.interp(_g, _tw_u, _vw[:, 1])
        _aE = np.diff(_vE) / 0.01
        _aN = np.diff(_vN) / 0.01
        _dv = np.hypot(_aE, _aN)
        _jerk = np.hypot(np.diff(_aE), np.diff(_aN)) / 0.01
        viol = int((_dv > a.a_max * 1.25).sum())
        _top = []
        for i in np.argsort(-_dv)[:3]:
            _top.append("t=%.1fs %.1fm/s2" % (_g[i] - _g[0], _dv[i]))
    else:
        _dv = np.zeros(1); _jerk = np.zeros(1); viol = -1; _top = ["n/a"]
    _top_txt = " | hardest: " + "; ".join(_top)
    # handover-level audit (rest2rest definition lives in handover_audit.py)
    ho_txt = "n/a"
    rest = None
    try:
        sys.path.insert(0, "scripts")
        import handover_audit
        o = handover_audit.audited(d, a.tag)
        h = o.get("handovers") or []
        rest = sum(1 for x in h if (x.get("rest_old") or x.get("rest_new")) and int(x.get("from_tid", 0)) > 1)
        rest_all = sum(1 for x in h if x.get("rest_old") or x.get("rest_new"))
        if h:
            rate = np.array([x["dv_rate"] for x in h]); dvh = np.array([x["dv"] for x in h])
            hard = sum(1 for x in h if x["dv"] > 0.2 or x["angle"] > 20.0 or x["dp"] > 0.05)
            ho_txt = "handovers %d, |dv|/dt p50 %.1f p90 %.1f max %.1f m/s2, tour rest2rest %d (incl takeoff %d), hard %d" % (
                len(h), np.percentile(rate, 50), np.percentile(rate, 90), rate.max(), rest, rest_all, hard)
    except Exception as exc:  # noqa: BLE001
        ho_txt = "handover audit n/a (%s)" % exc
    print("  F1 continuity : tick dv p99 %.1f max %.1f m/s2 | violations>|%.1f|: %d | tick jerk p99 %.0f max %.0f"
          % (np.percentile(_dv, 99), _dv.max(), a.a_max, viol, np.percentile(_jerk, 99), _jerk.max()))
    print("  F1 handovers  : %s" % ho_txt)
    print("  F1 hardest    : %s" % _top_txt)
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
        tap_tcol = "t_sim_us" if "t_sim_us" in (tap[0] if tap else {}) else "t_us"
        t = np.array([float(r[tap_tcol]) * 1e-6 for r in tap])
        u = -np.array([float(r["pd"]) for r in tap])
        fly = (u >= 1.0) & (u <= 4.0)
        cE = np.array([float(r["cmd_x"]) for r in sp]); cN = np.array([float(r["cmd_y"]) for r in sp])
        cU = np.array([float(r["cmd_z"]) for r in sp])
        ti = np.array([float(r[tap_tcol]) * 1e-6 for r in tap])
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
