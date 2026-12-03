#!/usr/bin/env python3
"""spec_check.py -- 逐条对照 docs/PIPELINE.md 自检，打印 PASS/FAIL 与实测数字。

规矩（docs/PIPELINE.md）要求"每一轮工作结束前必须对照本文件逐条自检，不许用大概/应该/接近"。
这个脚本就是那个自检：S0/S1 的任务几何 + S2 的柱林由世界文件静态审计；S1 的过点与 S3 的速度需要
飞行记录（没有就明确打印 NOT MEASURED）。

第 81 轮起：**不再有"安全半径 0.2 m"这一条**；柱子是"下方（0.2 m 边长）上圆（0.2 m 直径）"，
任务高度 2.0 m 落在方段，所以距离一律按方盒算；唯一允许的空格是"含航点的格子"。

    python3 scripts/spec_check.py                        # 默认 worlds/forest_v2_hex.yaml
    python3 scripts/spec_check.py --flight <tag>         # 有飞行记录时再逐条量 S1/S3
"""
import argparse
import io
import math
import os
import sys

import yaml


def row(ok, name, detail):
    print("%-6s %-40s %s" % ("PASS" if ok else "FAIL", name, detail))
    return bool(ok)


def box_surface_dist(dx, dy, r):
    """点到方柱表面的距离（外为正，内为 0）；与 bridge_nodes/common/obstacles.py 同一口径。"""
    ox = abs(dx) - r
    oy = abs(dy) - r
    if ox <= 0.0 and oy <= 0.0:
        return max(ox, oy)
    return math.hypot(max(ox, 0.0), max(oy, 0.0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="sim/worlds/forest_hex12.yaml")
    ap.add_argument("--pitch", type=float, default=None, help="cell size (default: read from v2.pitch)")
    ap.add_argument("--half", type=float, default=12.0)
    ap.add_argument("--radius", type=float, default=None, help="S0 corner-to-pad distance")
    ap.add_argument("--z", type=float, default=None, help="mission altitude (default: mission.takeoff_alt)")
    ap.add_argument("--r", type=float, default=0.10)
    ap.add_argument("--pad-clear", type=float, default=0.35)
    ap.add_argument("--cfg", default="hku_super/config/super_planner_hex.yaml",
                    help="the planner config, for the S4 numbers (robot_r, inflation_step)")
    ap.add_argument("--flight", default="", help="a missionA-<tag> log directory: also check S1/S3")
    args = ap.parse_args()

    w = yaml.safe_load(open(args.world, encoding="utf-8"))
    pil = w["pillars"]
    mis = w.get("mission", {}) or {}
    v2 = w.get("v2", {}) or {}
    geo = w.get("pillar_geometry", {}) or {}
    pitch = args.pitch if args.pitch is not None else float(v2.get("pitch", 1.0))
    radius = args.radius if args.radius is not None else float(mis.get("radius_m", 10.0))
    z = args.z if args.z is not None else float(mis.get("takeoff_alt", 2.0))
    z_split = float(geo.get("z_split", 2.1))
    ok_all = True

    print("== SPEC self-check: %s (%d pillars)" % (args.world, len(pil)))
    print("   SPEC.md S0/S1/S2 are the binding rules; a change needs the user's consent and a record row.")
    print()

    # ---------------- S0 ----------------
    print("-- S0 航点：正六边形、每个角点到中心起点 %.3f m" % radius)
    corners_all = [(float(c[0]), float(c[1])) for c in (mis.get("corners") or [])]
    laps = int(mis.get("laps", 0) or v2.get("laps", 0) or 0)
    corners = []
    for c in corners_all:
        if not any(math.hypot(c[0] - q[0], c[1] - q[1]) < 1e-6 for q in corners):
            corners.append(c)
    if not corners:
        ok_all &= row(False, "S0 六边形角点", "world 文件里没有 mission.corners")
    else:
        d = [math.hypot(x, y) for x, y in corners]
        sides = [math.dist(corners[i], corners[(i + 1) % 6]) for i in range(6)]
        ang = [math.degrees(math.atan2(y, x)) % 360.0 for x, y in corners]
        ok_all &= row(len(corners) == 6, "S0 角点个数 = 6",
                      "%d 个不同角点（航点 %d 个 = %d 圈 × 6）" % (len(corners), len(corners_all), laps))
        ok_all &= row(max(abs(x - radius) for x in d) < 1e-3,
                      "S0 每个角点距 (0,0) = %.3f m" % radius,
                      "六个距离 %s m，最大误差 %.6f m"
                      % (["%.5f" % x for x in d], max(abs(x - radius) for x in d)))
        ok_all &= row(max(sides) - min(sides) < 1e-3, "S0 正六边形（六边等长）",
                      "边长 %.5f … %.5f m" % (min(sides), max(sides)))
        ok_all &= row(abs(sum(sides) / 6 - radius) < 1e-3, "S0 边长 = 外接半径",
                      "边长均值 %.5f m vs 半径 %.3f m" % (sum(sides) / 6, radius))
        ok_all &= row(laps > 0 and len(corners_all) == 6 * laps, "S0 圈数 × 6 = 航点数",
                      "%d 圈 × 6 = %d 个航点（world 里 %d 个）" % (laps, 6 * laps, len(corners_all)))
        ok_all &= row(abs(z - float(mis.get("takeoff_alt", z))) < 1e-9, "S0 任务高度",
                      "%.2f m（柱子 z_split %.1f ⇒ 飞在方段）" % (z, z_split))

    # ---------------- S1 (the part that is in the world file) ----------------
    print()
    print("-- S1 过点：到达判据 = 球、不驻停、PVA 目标（几何部分）")
    arr = mis.get("arrive_sphere_m")
    ok_all &= row(arr is not None and abs(float(arr) - 0.5) < 1e-9, "S1 到达判据 = 0.5 m 球",
                  "mission.arrive_sphere_m = %s" % arr)

    # ---------------- S2 ----------------
    print()
    print("-- S2 柱林：%.1f m 格、柱 0.2 m（下方上圆，z_split %.1f）、柱心格内随机、零车道、"
          "每个航点周围 %dx%d 格留空、覆盖 [-%.0f,%.0f]^2"
          % (pitch, z_split, 2 * int(v2.get("keepout_neigh", 0) or 0) + 1,
             2 * int(v2.get("keepout_neigh", 0) or 0) + 1, args.half, args.half))
    n_side = int(round(2 * args.half / pitch))
    ok_all &= row(n_side * pitch == 2 * args.half, "S2 格子尺寸",
                  "%.1f m 格 × %d×%d = 覆盖 [-%.1f, %.1f]^2" % (pitch, n_side, n_side, args.half, args.half))
    ok_all &= row(abs(float(geo.get("box_half_side_m", -1)) - args.r) < 1e-9
                  and abs(float(geo.get("cylinder_radius_m", -1)) - args.r) < 1e-9,
                  "S2 柱截面 0.2 m：下方 0.2 m / 上圆直径 0.2 m",
                  "pillar_geometry = %s" % {k: geo.get(k) for k in ("type", "box_half_side_m",
                                                                    "cylinder_radius_m", "z_split")})
    ok_all &= row(abs(z_split - 2.1) < 1e-9, "S2 方/圆分界 z_split = 2.1 m", "%.2f m" % z_split)

    # every pillar in its cell, one per cell, and ONLY the waypoint cells empty
    cells = {}
    offs = []
    on_centre = 0
    outside = 0
    for q in pil:
        x, y = float(q["x"]), float(q["y"])
        if not (abs(x) < args.half and abs(y) < args.half):
            outside += 1
        i = int(math.floor(x / pitch))
        j = int(math.floor(y / pitch))
        cells.setdefault((i, j), []).append(q)
        cx, cy = (i + 0.5) * pitch, (j + 0.5) * pitch
        offs.append(math.hypot(x - cx, y - cy))
        if math.hypot(x - cx, y - cy) < 1e-6:
            on_centre += 1
    all_cells = {(i, j) for i in range(-n_side // 2, n_side // 2) for j in range(-n_side // 2, n_side // 2)}
    holes = sorted(all_cells - set(cells))
    wp_cells = sorted({(int(math.floor(cx / pitch)), int(math.floor(cy / pitch))) for cx, cy in corners})
    # ROUND 88: the keep-out is the (2N+1)^2 block around each waypoint cell (N = v2.keepout_neigh; 1
    # means the owner's "航点附近 9 个格子"), not the single waypoint cell the old map used.
    _n = int(v2.get("keepout_neigh", 0) or 0)
    keep_cells = sorted({(i + di, j + dj) for (i, j) in wp_cells
                         for di in range(-_n, _n + 1) for dj in range(-_n, _n + 1)}) if _n else wp_cells
    ok_all &= row(not outside, "S2 柱子都在 [-%.0f,%.0f]^2 内" % (args.half, args.half),
                  "%d/%d 根在域内%s" % (len(pil) - outside, len(pil),
                                       "" if not outside else "，%d 根越界" % outside))
    ok_all &= row(holes == keep_cells, "S2 空格 = 航点周围 %dx%d 格" % (2 * _n + 1, 2 * _n + 1),
                  "空格 %d 个 = 航点格 %d 个 × %d 格/航点 = %d 个；其余 %d 格各一根"
                  % (len(holes), len(wp_cells), (2 * _n + 1) ** 2, len(keep_cells), len(cells)))
    dup = {k: v for k, v in cells.items() if len(v) > 1}
    ok_all &= row(not dup, "S2 每格至多一根", "0 个格子两根" if not dup else "%d 个格子两根以上" % len(dup))
    ok_all &= row(on_centre == 0, "S2 柱心格内随机（没有一根在格心）",
                  "格心命中 %d 根；偏移 p50 %.3f / max %.3f m（格半宽 %.3f）"
                  % (on_centre, sorted(offs)[len(offs) // 2], max(offs), pitch / 2))
    bad = [q for q in pil if abs(float(q.get("r", -1)) - args.r) > 1e-9]
    ok_all &= row(not bad, "S2 每根柱 r = %.2f m" % args.r, "%d 根不合" % len(bad) if bad else "全部一致")
    ok_all &= row("safety" not in yaml.safe_dump(w) and "safety_radius" not in w,
                  "S2 没有“安全半径”这号东西", "world 文件里搜不到 safety*")

    # the two physical constraints
    #   box-to-box: separation along each axis is |dx| - 2r (both boxes are 2r wide), so the gap is
    #   hypot(max(|dx|-2r, 0), max(|dy|-2r, 0)) -- NOT the centre distance minus one radius.
    mind, argmin = float("inf"), None
    for a_ in range(len(pil)):
        for b_ in range(a_ + 1, len(pil)):
            gx = box_surface_dist(float(pil[a_]["x"]) - float(pil[b_]["x"]),
                                  float(pil[a_]["y"]) - float(pil[b_]["y"]), 2.0 * args.r)
            if gx < mind:
                mind, argmin = gx, (a_, b_)
    ok_all &= row(mind >= 0.0, "约束① 柱与柱不重叠（按方盒口径）",
                  "最近的一对方盒表面净距 %.4f m（pair %s）" % (mind, argmin))
    pad_d = min(math.hypot(float(q["x"]), float(q["y"])) for q in pil)
    ok_all &= row(pad_d >= args.pad_clear, "约束② 柱不压停机坪",
                  "最近的柱心距 (0,0) %.3f m ≥ %.2f m" % (pad_d, args.pad_clear))

    # ---------------- S4: the two numbers the owner set ----------------
    print()
    print("-- S4 机体与规划器几何（robot_r 0.10 m 第 85 轮；inflation_step 2 第 88 轮）")
    if not os.path.isfile(args.cfg):
        ok_all &= row(False, "S4 规划配置", "找不到 %s" % args.cfg)
    else:
        import re
        txt = open(args.cfg, encoding="utf-8").read()

        def cval(key, default=None):
            m = re.search(r"^[ \t]*%s:[ \t]*([0-9.eE+-]+)" % key, txt, re.M)
            return float(m.group(1)) if m else default

        rr = cval("robot_r")
        istep = cval("inflation_step")
        ires = cval("inflation_resolution")
        ok_all &= row(rr is not None and abs(rr - 0.10) < 1e-9, "S4 robot_r = 0.10 m",
                      "配置里 robot_r = %s（方向：CIRI 走廊 + 种子线邻域 ceil(robot_r/res) = %s 体素）"
                      % (rr, None if rr is None else int(math.ceil(rr / 0.05))))
        ok_all &= row(istep is not None and abs(istep - 2.0) < 1e-9, "S4 inflation_step = 2",
                      "配置里 inflation_step = %s ⇒ 地图膨胀 %.2f m（A* 因此自己保持这个净空；"
                      "第 88 轮用户从 1 改成 2，因为两趟达标飞行的规划净空只有 0.014/0.100 m，"
                      "小于跟踪残差 p90 0.34 m）"
                      % (istep, (istep or 0) * (ires or 0.1)))
        amax = cval("max_acc")
        # 记录过的 max_acc 档位（每一档在 SPEC 修改记录里都有一行）
        ACC_DOCUMENTED = {8.0: "第 86 轮", 9.0: "第 88 轮补", 6.0: "第 88 轮补 8（当前）"}
        _ahit = None
        for _v in ACC_DOCUMENTED:
            if amax is not None and abs(amax - _v) < 1e-9:
                _ahit = _v
        _ceil = (9.81 * 1.026) ** 0.5 if amax is None else (amax * 1.026) ** 0.5
        ok_all &= row(amax is not None and _ahit is not None,
                      "S1 max_acc = %.1f m/s^2（%s）" % (_ahit, ACC_DOCUMENTED[_ahit])
                      if _ahit is not None else
                      "S1 max_acc = %s —— **不在 SPEC 记录过的档位里**（%s）"
                      % (amax, sorted(ACC_DOCUMENTED)),
                      "配置里 traj_opt.boundary.max_acc = %s；最紧角点 R_free = 1.026 m ⇒ "
                      "角点速度上限 sqrt(max_acc·R) = %.2f m/s（巡航 %.1f m/s 必须低于它）"
                      % (amax, _ceil, 1.5))
        vmax = cval("max_vel")
        jmax = cval("max_jerk")
        ok_all &= row(all(x is not None and x > 0.0 for x in (vmax, amax, jmax)),
                      "S1 规划器 PVA 动力学边界",
                      "max_vel=%s max_acc=%s max_jerk=%s" % (vmax, amax, jmax))
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                        "bridge_nodes"))
        from thin.planner_source_super import world_tour
        for requested in range(1, laps + 1):
            selected, _ = world_tour(args.world, requested, verbose=False)
            ok_all &= row(len(selected) == requested * 6, "S0 任务圈数",
                          "%d 圈 → %d 个世界航点" % (requested, len(selected)))
        infl = (istep or 0) * (ires or 0.1)
        # 第 83 轮：用户把 inflation_step 定成 1（0.1 m），比 robot_r 0.15 小 —— 于是 CIRI **没有**余量。
        # 实测依据（§57.11）：失败的种子线净空停在 0.178 m，CIRI 要 ≥ robot_r。这一行因此打印数字而不是
        # 当闸门（闸门会把用户自己的选择判成 FAIL）。预计后果：CIRI 重新失败，量到的数字写进 §58。
        print("%-6s %-40s %s" % ("INFO", "S4 CIRI 余量（地图膨胀 − robot_r）",
                                 "%.2f − %.2f = **%+.3f m**（用户选择；负值意味着 CIRI 无余量，§57.11 预测它会失败）"
                                 % (infl, rr or 0, infl - (rr or 0))))

    # ---------------- S1/S3 from a flight ----------------
    print()
    print("-- S1 过点方式 / S3 平均速度")
    if not args.flight:
        print("NOTMEASURED   S1/S3 要靠飞行记录（0.5 m 球到达次数、航点处参考/真值速度、停车次数、"
              "全程平均地速）。本脚本不读飞行记录；量它们用 "
              "`python3 scripts/spec_flight.py --run <sortie dir> --exit-speed 2.0`"
              "（第 84 轮的 d85-01-02：S1a 12/18、S1b 76 段停车、S3 0.60 m/s，见 §59.11）。")
    else:
        need = ["setpoints.csv", "tap.csv"]
        miss = [n for n in need if not os.path.isfile(os.path.join(args.flight, n))]
        if miss:
            ok_all &= row(False, "S1/S3 飞行记录", "%s 里缺 %s" % (args.flight, miss))
        else:
            print("           有记录 %s：由 scripts/speed_audit.py 与 scripts/accept.py 逐条量"
                  "（本脚本只做静态检查）" % args.flight)

    print()
    print("== %s" % ("ALL STATIC CHECKS PASS (S0/S1-geometry/S2/S4); S1-flight/S3 await a flight"
                     if ok_all else "SOME STATIC CHECK FAILED -- do not fly"))
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
