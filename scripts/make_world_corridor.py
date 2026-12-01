#!/usr/bin/env python3
"""make_world_corridor.py -- build the owner's final straight-corridor test world (for review, not flying yet).

Spec from the owner (2026-12-02, revised): the big straight corridor is 5 m wide and 50 m long; the pillars
must be generated **the same way as the hexagon world** — i.e. NOT on a lattice: one candidate per 1 m cell,
its centre drawn UNIFORMLY AT RANDOM inside that cell, random yaw, cell(s) of the waypoints kept empty, pad
kept clear, no overlapping pillars.  Mission has only two waypoints (one at each end) and the four box walls
keep the LiDAR fed so the LIO never loses geometry.

Writes:  sim/worlds/corridor5x50.yaml
        docs/evidence/final/world-corridor5x50-preview.png
Use:     WORLD_NAME=corridor5x50.yaml TOUR=world LAPS=1 GEOFENCE_M=60 bash scripts/arms/run_session.sh
This is a DIAGNOSTIC world; the frozen SPEC world (forest_hex12.yaml) is untouched.
"""
import io
import math
import os
import random

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEMPLATE = os.path.join(ROOT, "sim", "worlds", "forest_hex12.yaml")
OUT = os.path.join(ROOT, "sim", "worlds", "corridor5x50.yaml")
PREVIEW = os.path.join(ROOT, "docs", "evidence", "final", "world-corridor5x50-preview.png")

# ---- geometry of the test corridor ---------------------------------------------------------------
HALF_W = 2.5          # corridor half width  (x in [-2.5, 2.5]  -> walls at +-2.5)
HALF_L = 25.0         # corridor HALF length used for pillar rows around the y range below
PAD = (0.0, 0.0)      # SITL always spawns at the world origin (measured: truth starts at 0,0 even when
                      # world.spawn says otherwise), so the pad IS the origin and the corridor starts here.
WP_S = (0.0, 2.0)     # start waypoint (2 m from the pad)
WP_N = (0.0, 48.0)    # end waypoint (this is the 50 m run)
PITCH = 1.0           # SPEC S2 cell size (same as the hex world)
PAD_CLEAR = 0.35      # same as the hex world
KEEPOUT_NEIGH = 1     # empty 3x3 block around a waypoint cell (owner's round-87 revision)
PILLAR_R = 0.10       # SPEC S2: 0.2 m square below z_split
OVERLAP_M = 0.02      # same minimum surface gap as the hex world
JITTER_FRAC = 0.95    # centre uniform inside this fraction of its cell (hex generator draws the full cell)
Z0, Z1 = 0.0, 4.2
SEED = 20261202


def cells_xy():
    """cell (i,j) centres; the corridor is 5 cells wide and 49 cells long at 1 m pitch."""
    xs = [-HALF_W + 0.5 + k * PITCH for k in range(int((2 * HALF_W) / PITCH))]     # -2..+2
    ys = [3.0 + k * PITCH for k in range(44)]                                        # y = 3..46
    return [(x, y) for x in xs for y in ys]


def cell_of(x, y):
    # column index k: x = -HALF_W + 0.5 + k*PITCH  -> k = (x + HALF_W - 0.5)/PITCH
    i = int(math.floor((x + HALF_W) / PITCH))
    j = int(math.floor((y + HALF_L) / PITCH))
    return (i, j)


def main():
    tpl = yaml.safe_load(io.open(TEMPLATE, encoding="utf-8"))
    w = dict(tpl)
    rng = np.random.default_rng(SEED)

    w["spawn"] = {"x": PAD[0], "y": PAD[1], "z": 0.205, "yaw_deg": 0.0}
    w["pad"] = {"x": PAD[0], "y": PAD[1], "radius": 0.35, "height": 0.205}
    w["arena"] = {"floor_z": 0.0, "ceiling_z": 4.5,
                  "walls": {"x": [-HALF_W, HALF_W], "y": [-1.0, 51.0]}}
    w["mission"] = {
        "takeoff_alt": 2.0,
        "hold_s": 3.0,
        "laps": 1,
        "corners": [[WP_S[0], WP_S[1], 2.0], [WP_N[0], WP_N[1], 2.0]],
    }
    w.pop("mission_b", None)

    # ---- keep-out cells: what the hex generator calls the waypoint/pad keep-out block ----
    wp_keep = {cell_of(WP_S[0], WP_S[1]), cell_of(WP_N[0], WP_N[1]), cell_of(PAD[0], PAD[1])}
    keep = set()
    for (ci, cj) in wp_keep:
        for di in range(-KEEPOUT_NEIGH, KEEPOUT_NEIGH + 1):
            for dj in range(-KEEPOUT_NEIGH, KEEPOUT_NEIGH + 1):
                keep.add((ci + di, cj + dj))

    # ---- placement: ONE candidate per cell, uniform INSIDE the cell (hex-world rule) ----
    # A candidate is re-drawn (bounded number of tries) until it (a) stays inside the corridor,
    # (b) keeps PAD_CLEAR from the pad, (c) does not overlap another pillar (same OVERLAP_M as the hex world).
    placed = []
    cell_centres = cells_xy()
    cells = [c for c in cell_centres if cell_of(c[0], c[1]) not in keep]
    for (cx, cy) in cells:
        lo_x = cx - 0.5 * PITCH * JITTER_FRAC
        lo_y = cy - 0.5 * PITCH * JITTER_FRAC
        for _ in range(100):
            x = lo_x + rng.random() * PITCH * JITTER_FRAC
            y = lo_y + rng.random() * PITCH * JITTER_FRAC
            if abs(x) > HALF_W - PILLAR_R - 0.02 or abs(y) > HALF_L - PILLAR_R - 0.02:
                continue
            if math.hypot(x - PAD[0], y - PAD[1]) < PAD_CLEAR + 0.5:
                continue
            ok = True
            for p in placed:
                # square-vs-square surface gap: use half side PILLAR_R for both
                if abs(p["x"] - x) < 2 * PILLAR_R + OVERLAP_M and \
                   abs(p["y"] - y) < 2 * PILLAR_R + OVERLAP_M:
                    ok = False
                    break
            if not ok:
                continue
            placed.append({"x": round(float(x), 4), "y": round(float(y), 4), "r": PILLAR_R,
                           "z0": Z0, "z1": Z1, "yaw_deg": round(float(rng.uniform(0.0, 90.0)), 1)})
            break
    w["pillars"] = placed
    w["v2"] = {
        "mode": "random-nolane-wp-cell-keepout",
        "seed": SEED,
        "pitch": PITCH,
        "cols": int(2 * HALF_W / PITCH),
        "pad_clear": PAD_CLEAR,
        "overlap_m": OVERLAP_M,
        "hex_radius_m": None,
        "laps": 1,
        "waypoint_cells_empty": [list(cell_of(*WP_S)), list(cell_of(*WP_N))],
        "keepout_neigh": KEEPOUT_NEIGH,
        "jitter_frac": JITTER_FRAC,
        "placement": "one candidate per 1 m cell, centre uniform inside the cell (same rule as the hex world)",
        "corridor": {"half_width_m": HALF_W, "length_m": 50.0, "y_range": [0.0, 50.0],
                     "pad": list(PAD), "waypoints": [list(WP_S), list(WP_N)],
                     "spec": "owner final straight-line avoidance test, 5x50 m"},
    }

    header = ("# GENERATED by scripts/make_world_corridor.py (owner final straight-line test, 2026-12-02 rev2)\n"
              "# 5 m x 50 m corridor, walls at x=+-2.5 and y=+-25, 1 m cells, pillar 0.2 m box below z=2.1,\n"
              "# RANDOM centre inside each cell + random yaw (same placement rule as the hex world),\n"
              "# waypoint/pad keep-out cells, pad clear. Mission has exactly 2 waypoints (one per end).\n"
              "# DIAGNOSTIC world: the frozen SPEC world forest_hex12.yaml is NOT modified.\n")
    io.open(OUT, "w", encoding="utf-8", newline="\n").write(
        header + yaml.safe_dump(w, sort_keys=False, allow_unicode=True, width=200))
    print("wrote", OUT, "with", len(placed), "pillars")

    # ---- preview ----
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon
    fig, ax = plt.subplots(figsize=(7, 16))
    ax.add_patch(Rectangle((-HALF_W, -1.0), 2 * HALF_W, 52.0, fill=False, lw=2.0))
    for p in placed:
        th = math.radians(p["yaw_deg"])
        c, s = math.cos(th), math.sin(th)
        pts = [(p["x"] + c * dx - s * dy, p["y"] + s * dx + c * dy)
               for dx, dy in ((-p["r"], -p["r"]), (p["r"], -p["r"]), (p["r"], p["r"]), (-p["r"], p["r"]))]
        ax.add_patch(Polygon(pts, closed=True, fc="0.35", ec="none"))
    ax.plot([WP_S[0], WP_N[0]], [WP_S[1], WP_N[1]], "--", color="tab:blue", lw=1.2, label="mission (2 WP)")
    ax.plot(WP_S[0], WP_S[1], "o", color="tab:green", ms=9, label="start WP")
    ax.plot(WP_N[0], WP_N[1], "o", color="tab:red", ms=9, label="end WP")
    ax.plot(PAD[0], PAD[1], "^", color="orange", ms=9, label="takeoff pad")
    ax.set_xlim(-HALF_W - 1.5, HALF_W + 1.5)
    ax.set_ylim(-3, 53)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("corridor5x50 rev2: %d pillars, random-in-cell placement, 5 m x 50 m, 2 WP" % len(placed))
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    os.makedirs(os.path.dirname(PREVIEW), exist_ok=True)
    fig.savefig(PREVIEW, dpi=130)
    print("wrote", PREVIEW)


if __name__ == "__main__":
    main()
