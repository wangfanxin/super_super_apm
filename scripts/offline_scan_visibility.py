#!/usr/bin/env python3
"""offline_scan_visibility.py -- would the LiDAR have seen a given pillar before the plan crossed it?

The recorded bags carry only /lio/robo/odom (no cloud), so the raw LiDAR returns cannot be replayed.  This tool
re-simulates the scan with the SAME analytic raycaster, pattern, mount and (truth) poses the simulator used, and
reports, per scan: how many rays hit the target pillar, the closest hit, and whether a 0.05 m occupancy grid built
from the hits so far would carry the pillar (so the planner's inflated map could block a path through it).

USAGE: python3 scripts/offline_scan_visibility.py --tag phase188a-01-01 --x 7.75 --y 3.54 --t0 40 --t1 56
"""
import argparse, csv, os, sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sim", "src"))
sys.path.insert(0, os.path.join(ROOT, "bridge_nodes"))
import raycast
from common import frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="phase188a-01-01")
    ap.add_argument("--world", default=os.path.join(ROOT, "sim", "worlds", "forest_hex12.yaml"))
    ap.add_argument("--x", type=float, default=7.75)
    ap.add_argument("--y", type=float, default=3.54)
    ap.add_argument("--t0", type=float, default=40.0)
    ap.add_argument("--t1", type=float, default=56.0)
    ap.add_argument("--cell", type=float, default=0.05)
    a = ap.parse_args()
    d = os.path.join(ROOT, ".runs", "missionA-%s" % a.tag)
    if not os.path.isdir(d):
        d = os.path.join(ROOT, ".runs", "_invalid", "missionA-%s" % a.tag)
    world = raycast.World.load(a.world)
    rays, times, _ = raycast.load_pattern(raycast.default_pattern_path(), n=10000)
    R_BS = frames.R_body_sensor(mount_pitch_deg=45.0)
    tap = list(csv.DictReader(open(os.path.join(d, "tap.csv"))))
    T = np.array([float(r["t_sim_us"]) * 1e-6 for r in tap])
    pn = np.array([float(r["pn"]) for r in tap]); pe = np.array([float(r["pe"]) for r in tap])
    pd = np.array([float(r["pd"]) for r in tap])
    qw = np.array([float(r["qw"]) for r in tap]); qx = np.array([float(r["qx"]) for r in tap])
    qy = np.array([float(r["qy"]) for r in tap]); qz = np.array([float(r["qz"]) for r in tap])
    target = np.array([a.x, a.y])
    occ = {}
    out = []
    for ts in np.arange(a.t0, a.t1, 0.1):
        i = int(np.argmin(np.abs(T - ts)))
        p_w, v_w, q_w = frames.wire_to_world(np.array([pn[i], pe[i], pd[i]]), np.zeros(3),
                                             np.array([qw[i], qx[i], qy[i], qz[i]]))
        R_w_b = frames.R_from_q(q_w)
        R_w_s = R_w_b @ R_BS
        n = len(rays)
        pts, rng, idx = raycast.cast(np.tile(p_w, (n, 1)), R_w_s[None, :, :].repeat(n, 0), rays, world,
                                     rmin=0.1, rmax=40.0, return_index=True)
        # hits near the target pillar (surface +- 0.25 m)
        dd = np.hypot(pts[:, 0] - target[0], pts[:, 1] - target[1])
        near = dd[(dd < 0.30) & (np.abs(pts[:, 2] - 2.0) < 0.6)]
        for p in pts[(dd < 0.30)]:
            key = (int(np.floor(p[0] / a.cell)), int(np.floor(p[1] / a.cell)))
            occ[key] = occ.get(key, 0) + 1
        # would the occupancy grid contain the pillar centre cell and its 0.2 m inflation now?
        # approximate: count occupied cells within 0.25 m of the target
        cnt = 0
        c0 = (int(np.floor(target[0] / a.cell)), int(np.floor(target[1] / a.cell)))
        rad = int(np.ceil(0.25 / a.cell))
        for dx in range(-rad, rad + 1):
            for dy in range(-rad, rad + 1):
                if (c0[0] + dx, c0[1] + dy) in occ:
                    cnt += 1
        out.append((ts, len(near), float(near.min()) if len(near) else float("nan"), cnt,
                    float(np.hypot(p_w[0] - target[0], p_w[1] - target[1]))))
    print("== offline scan visibility: target (%.2f, %.2f), tag %s" % (a.x, a.y, a.tag))
    print("   t(s)  hits<0.30m  min_dist  occupied_cells_in_0.25m  robot_range")
    first_occ = None
    for ts, nh, md, cnt, rng_ in out:
        if cnt >= 3 and first_occ is None:
            first_occ = ts
        print("  %5.1f      %3d      %5.2f          %3d              %5.2f" % (ts, nh, md, cnt, rng_))
    print("first t with >=3 occupied cells in 0.25 m of the pillar: %s" % first_occ)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
