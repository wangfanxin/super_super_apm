#!/usr/bin/env python3
"""make_world_yaw.py -- M1 feature world: the frozen hex12 map with a random yaw per square pillar.

OWNER REQUEST (2026-11-29): the frozen map's 522 trunks are identical, axis-aligned squares (below
z_split=2.1) on a regular grid, i.e. a 90-degree-symmetric, translation-repeating geometry.  That is the
worst case for yaw observability and a plausible source of the measured yaw bias (yaw p95 0.74 deg ->
0.13 m at r=10 m).  This generator keeps EVERYTHING else bit-identical (pillar centres, spacing, keepout
cells, mission corners, arena walls) and only assigns each pillar a random yaw in [0,90) from a seed.

The section stays a 0.2 m square, so its inradius is still 0.10 m and the clearance envelope is unchanged;
only the orientation is diversified ("每根柱子都不太一样").  Diagnostic map: check_frozen.py still only
pins forest_hex12.yaml, so this file must NOT be used for official acceptance until the owner approves a
new frozen SPEC.
"""
import argparse
import hashlib
import io
import os

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in", dest="src", default=os.path.join(ROOT, "sim", "worlds", "forest_hex12.yaml"))
    ap.add_argument("--out", default=os.path.join(ROOT, "sim", "worlds", "forest_hex12_yaw.yaml"))
    ap.add_argument("--seed", type=int, default=20261129)
    ap.add_argument("--min-deg", type=float, default=0.0)
    ap.add_argument("--max-deg", type=float, default=90.0)
    a = ap.parse_args()
    raw = io.open(a.src, encoding="utf-8").read()
    w = yaml.safe_load(raw)
    pil = w["pillars"]
    rng = np.random.default_rng(a.seed)
    yaws = rng.uniform(a.min_deg, a.max_deg, size=len(pil))
    for p, y in zip(pil, yaws):
        p["yaw_deg"] = round(float(y), 3)
    geo = dict(w.get("pillar_geometry") or {})
    feats = dict(geo.get("features") or {})
    feats.update({"mode": "random_yaw_square", "seed": int(a.seed),
                  "yaw_range_deg": [float(a.min_deg), float(a.max_deg)],
                  "inradius_m": float(geo.get("box_half_side_m", 0.1)),
                  "note": "M1 diagnostic world: same centres/spacing/mission; only the square section yaw differs"})
    geo["features"] = feats
    w["pillar_geometry"] = geo
    header = ("# DIAGNOSTIC map (M1, 2026-11-29): frozen forest_hex12 with a seed-random yaw per square pillar.\n"
              "# Not a frozen SPEC map; use only for the M1 localization A/B until the owner approves a new SPEC.\n"
              "# source sha256=%s seed=%d\n" % (hashlib.sha256(raw.encode()).hexdigest(), a.seed))
    io.open(a.out, "w", encoding="utf-8", newline="\n").write(
        header + yaml.safe_dump(w, sort_keys=False, allow_unicode=True))
    # invariants
    back = yaml.safe_load(io.open(a.out, encoding="utf-8"))
    assert len(back["pillars"]) == len(pil)
    assert all(abs(float(back["pillars"][i]["x"]) - float(pil[i]["x"])) < 1e-12 for i in range(len(pil)))
    assert back.get("mission") == w.get("mission")
    print("written:", a.out)
    print("  pillars:", len(back["pillars"]), " seed:", a.seed,
          " yaw range: %.1f..%.1f deg" % (a.min_deg, a.max_deg))
    print("  min/max yaw: %.2f/%.2f deg" % (yaws.min(), yaws.max()))


if __name__ == "__main__":
    raise SystemExit(main())
