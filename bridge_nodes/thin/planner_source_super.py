#!/usr/bin/env python3
"""`planner_source_super.py` —— 把 SUPER 接进 lio_avoid 的 `/plan/cmd` 契约（薄层）。

位置
----
它**不替代**前工程的任何基础设施：SITL、truth tap、LiDAR 仿真、Super-LIO、bridge、supervisor、
录像、指标全部照旧。它只替换"plan box"那一层：

    run-mission.sh 的 PLANNER=<这个文件>
        ├─ 订阅 /lio/robo/odom (L, 200 Hz 位姿) + /lio/odom (L, twist)   ← 与前工程一致
        ├─ 起 super_planner/fsm_node（SUPER 原生 FSM：ROG-Map→A*→CIRI→GCOPTER）
        │     它的输入就是上面两路：rog_map 直接吃 /lio/robo/odom + /lio/cloud_world
        ├─ 航点推进：用前工程的 `cmd_stream.TourPacer`（进盒即切、dwell、超时、完成）
        │     每换一个航点 → 一次 `/planning/click_goal`（W→L，显式用 calib）
        └─ 输出：SUPER 的 `/planning/pos_cmd`(mars) → 转成 `quadrotor_msgs/PositionCommand`
                → `/plan/cmd`，自带 100 Hz 时钟，`trajectory_id` 每航点一次、
                `trajectory_flag` 1 飞行中 / 3 完成（完成后**继续发**，与前工程一致）

为什么是"薄"的
--------------
复用（不重写）：
  · `common.frames.Calib`            L↔W 的唯一换算（`_stage/calib.json`，实测值）
  · `planner.cmd_stream.TourPacer`   到达/悬停/推进/超时的全部判定
  · 前工程的 QoS 习惯（RELIABLE+TRANSIENT_LOCAL 的 5 深度 latched 出口；
    BEST_EFFORT depth 200 的 odom 入口）
新写的只有三件：
  ① 把 SUPER 的参考接进这条流（含"SUPER 还没出参考/断流时发 hold"）
  ② 把航点盒在 W→L 之后发给 SUPER 的 goal 话题
  ③ fsm_node 的起停

★ 帧 ★：**航点在 W 定义，`/plan/cmd` 与 LIO 在 L**。两者只经 `calib` 互转，
**不做任何"拟合到对得上"**（`metrics.py` 的 A1 就是拟合出来的，已确认不能当帧正确性的证据）。

用法（由 run-mission.sh 以 PLANNER= 调用，或手工）：
  python3 planner_source_super.py --calib-file _stage/calib.json \
      --square-m 15 --laps 3 --z 2.0 --arrive-m 1.0 \
      --super-config forest_lio_15m.yaml \
      --super-odom /lio/robo/odom --super-cloud /lio/cloud_world
  python3 planner_source_super.py --selftest        # 离线自测（不需要 ROS）
"""
from __future__ import annotations

# --- release-tree path bootstrap (git clone anywhere) ------------------------
import os as _os


def _dsh_root():
    d = _os.path.dirname(_os.path.abspath(__file__))
    while d != _os.path.dirname(d):
        if _os.path.isdir(_os.path.join(d, "harness")) and _os.path.isdir(_os.path.join(d, "third_party")):
            return d
        d = _os.path.dirname(d)
    return _os.environ.get("DSH_ROOT", "")


_DSH = _os.environ.get("DSH_ROOT") or _dsh_root()
# -----------------------------------------------------------------------------

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

# ★ 本文件自己的目录必须在 sys.path 里：spec_check.py 用 importlib 按路径导入本模块，
#   那种导入方式不会把本目录放进 sys.path（见 docs/PIPELINE §9）。
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

#: 前工程根目录（只为复用它的 common/planner 两个包；本文件不属于它）
LIO_ROOT_DEFAULT = _DSH + "/bridge_nodes"

#: SUPER 的 mars 消息与 bridge 要的 quadrotor 消息是**两个不同的包**，必须显式转。
MARS_PKG = "mars_quadrotor_msgs"


def add_lio_path(root):
    # root is bridge_nodes/ itself in the round-22 layout; keep the old root/src form working too
    if root not in sys.path:
        sys.path.insert(0, root)
    src = os.path.join(root, "src")
    if src not in sys.path:
        sys.path.insert(0, src)


# --------------------------------------------------------------------------------------- 航点几何
def world_tour(world_path, laps, z, verbose=True):
    """世界文件里的 `mission.corners` × `laps` 圈，**W 系**。

    ★ 第 87 轮的 bug，和它为什么在这里 ★
      这个函数原来只有一种行为：把世界文件的 `mission.corners` **全部**返回。第 87 轮把飞行臂的
      `LAPS` 从 3 改成 2（用户："飞完两圈"），臂把 `--laps 2` 老老实实传了进来，可这一层**根本没读它**
      —— 它照旧发 18 个角点 + 停机坪 = **19 个目标**，`accept.py` 的 H4 也就一直报 "19 goals issued"。
      最刺眼的是那行打印：它自己算 `len(_cs) // laps` 当"每圈角点数"来显示，于是打出
      "18 waypoints (6 per lap × 2 laps)" —— 一句话里同时写着 6×2=12 和 18。
      所以第 87 轮那些"两圈"的趟，其实一直是三圈。

      现在按世界文件自己声明的圈数截断：世界文件里有 `mission.laps = 3`（那是**冻结的地图**，
      SPEC S5 不许改），`mission.corners` 是 3 圈 × 6；飞行臂要 2 圈就取前 2 × 6 = 12 个，
      再加停机坪竖直腿 = 13 个目标。**地图不动，圈数在臂这边。**

      世界文件没声明 `mission.laps` 时保持旧行为（全部角点）——老的世界文件不受影响。

    返回 (corners_w: (N,3) float, info: dict)。
    """
    import yaml as _yaml
    _wd = _yaml.safe_load(open(world_path, encoding="utf-8"))
    _mis = _wd.get("mission") or {}
    _cs = _mis.get("corners") or []
    if not _cs:
        raise ValueError("%s has no mission.corners" % world_path)
    declared = int(_mis.get("laps", 0) or 0)
    n_all = len(_cs)
    n_want = n_all
    info = {"declared_laps": declared, "corners_in_world": n_all, "corners_per_lap": 0,
            "laps_requested": int(laps), "corners_flown": n_all, "truncated": False}
    if declared > 0 and n_all % declared == 0:
        per = n_all // declared
        info["corners_per_lap"] = per
        if int(laps) < declared:
            n_want = per * max(1, int(laps))
            info["truncated"] = True
        elif int(laps) > declared:
            if verbose:
                print("   WARNING: --laps %d > the world's %d laps; flying the %d corners the "
                      "world file declares (a lap cannot be invented)" % (int(laps), declared, n_all),
                      flush=True)
    elif declared > 0 and verbose:
        print("   WARNING: mission.corners has %d entries, not a multiple of the declared %d laps; "
              "flying all of them" % (n_all, declared), flush=True)
    corners_w = np.array([[float(c[0]), float(c[1]), float(z)] for c in _cs[:n_want]], dtype=float)
    info["corners_flown"] = len(corners_w)
    if verbose:
        if info["truncated"]:
            print("   TOUR TRUNCATED: world declares %d laps (%d corners, %d per lap); flying "
                  "%d laps = %d corners (+ the pad vertical leg)"
                  % (declared, n_all, info["corners_per_lap"], int(laps), len(corners_w)), flush=True)
        else:
            print("   tour from the world file: %d corners%s"
                  % (len(corners_w), "" if declared <= 0 else " (%d laps)" % declared), flush=True)
    return corners_w, info


def square_tour(side_m, laps, z, cx=0.0, cy=0.0, first_hold_s=3.0, vertical_first_m=None):
    """15 m 正方形 × laps 圈的 12 个角点，**W 系**（x=E, y=N, z=U，原点=起飞点）。

    ★ `vertical_first_m` 不是可选项，是这个 harness 的起飞机制 ★
      `run-mission.sh` 的 banner 会检查 planner 的 argv 里有没有"竖直腿"：
          NO vertical leg in custom's argv: the first setpoint is the planner's own first target
      supervisor 的说明也写着 "the go goes out on airborne=True and **the plan's first target is a
      vertical leg**"。也就是说：第一条指令必须是**停机坪正上方**的一个点，飞机爬上去 → truth 离地 →
      supervisor 才发 `/plan/trigger` → bridge 才开始发定点 → 才有闭环。
      我第一版没给这一段，结果 `setpoints.csv` 一行数据都没有，supervisor 报
      "ABORT: never left the ground (truth 0.100 m after 12.0 s)"。
    给了之后：targets = [正上方 (0,0,vertical_first_m)] + 12 个角点。
    """
    h = side_m / 2.0
    ring = np.array([[cx - h, cy - h], [cx + h, cy - h], [cx + h, cy + h], [cx - h, cy + h]])
    pts = [ring for _ in range(max(1, laps))]
    corners = np.vstack(pts)
    corners = np.hstack([corners, np.full((len(corners), 1), float(z))])
    if vertical_first_m is not None:
        pad_above = np.array([[cx, cy, float(vertical_first_m)]])
        corners = np.vstack([pad_above, corners])
    return corners, first_hold_s


# --------------------------------------------------------------------------------------- 离线自测
def selftest() -> int:
    bad = []
    print("== 1) 航点生成 ==")
    c, hold0 = square_tour(15.0, 3, 2.0)
    print("   corners %d, 前 4 个：\n%s" % (len(c), np.round(c[:4], 3)))
    if len(c) != 12:
        bad.append("15 m × 3 圈应是 12 个角点，得到 %d" % len(c))
    if abs(np.linalg.norm(c[0][:2] - c[2][:2]) - 15.0 * math.sqrt(2)) > 1e-9:
        bad.append("对角点距离不是 15√2")
    for i in range(1, len(c)):
        if abs(np.linalg.norm(c[i][:2] - c[i - 1][:2]) - 15.0) > 1e-9:
            bad.append("第 %d 段不是 15 m" % i)

    print("== 2) W→L→W 往返（用 README pin 的那个标定）==")
    yaw = math.radians(90.049771)
    R_WL = np.array([[math.cos(yaw), -math.sin(yaw), 0.0],
                     [math.sin(yaw), math.cos(yaw), 0.0],
                     [0.0, 0.0, 1.0]])
    t_WL = np.array([-0.00080, -0.00409, 0.11557])
    R_LW = R_WL.T
    cl = (R_LW @ (c - t_WL).T).T
    back = (R_WL @ cl.T).T + t_WL
    err = float(np.abs(back - c).max())
    print("   L 系里 x∈[%.2f,%.2f] y∈[%.2f,%.2f]  往返最大误差 %.3e m"
          % (cl[:, 0].min(), cl[:, 0].max(), cl[:, 1].min(), cl[:, 1].max(), err))
    if err > 1e-9:
        bad.append("W→L→W 往返误差 %.3e m 太大" % err)

    print("== 3) 帧方向自检：W 的 +x（东）在 L 里应转到 -y ==")
    e_w = np.array([1.0, 0.0, 0.0])
    e_l = R_LW @ e_w
    print("   W+x → L (%.4f, %.4f, %.4f)" % tuple(e_l))
    if abs(e_l[1] + 1.0) > 1e-6:
        bad.append("+90° 标定下 W 的 +x 应落到 L 的 -y，得到 %s" % np.round(e_l, 4))

    print("== 3b) 与 bridge 兜底的一致性（这条是那次飞歪的根因）==")
    # bridge 无 --calib-file 时用 Calib.predicted(0.0, world_axes="body")；薄层必须用同一份。
    Rp = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])   # R_z(+90°)
    tp = np.array([0.0, 0.05, 0.10])
    c0 = square_tour(15.0, 1, 2.0)[0][0]                                  # W 的第一个角点 (-7.5,-7.5,2)
    l0 = Rp.T @ (c0 - tp)                                                 # 薄层发给 SUPER/bridge 的 L 点
    back0 = Rp @ l0 + tp                                                  # bridge 的 L→W
    print("   W 角点 %s → 薄层发 L %s → bridge 还原 %s  (误差 %.2e m)"
          % (np.round(c0, 3), np.round(l0, 3), np.round(back0, 3),
             float(np.linalg.norm(back0 - c0))))
    if float(np.linalg.norm(back0 - c0)) > 1e-9:
        bad.append("薄层与 bridge 的兜底标定互逆性不成立")

    print("== 4) 契约字段 ==")
    print("   trajectory_id：每航点 +1（0..%d）；trajectory_flag：飞行中 1 / 完成 3；frame_id=L" % (len(c) - 1))
    print()
    if bad:
        print("SELFTEST FAIL")
        for b in bad:
            print("  -", b)
        return 1
    print("SELFTEST PASS")
    return 0


# --------------------------------------------------------------------------------------- 主程序
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--lio-root", default=LIO_ROOT_DEFAULT, help="前工程根目录（复用其 common/planner）")
    ap.add_argument("--world", default="", help="仅用于打印；SUPER 的云由 LIO 提供")
    ap.add_argument("--calib-file", default="", help="L→W 标定（_stage/calib.json）；不给则用单位阵并告警")
    ap.add_argument("--square-m", type=float, default=15.0)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--z", type=float, default=2.0, help="任务高度（W，米）")
    ap.add_argument("--first-hold-s", type=float, default=3.0)
    ap.add_argument("--vertical-first-m", type=float, default=None,
                    help="★ 起飞机制：先在停机坪正上方给出这个高度的竖直腿（不给=这条 harness 起不来）")
    ap.add_argument("--hold-s", type=float, default=-1.0, help="每个角点的 dwell；-1 = 不 dwell")
    ap.add_argument("--arrive-m", type=float, default=1.0, help="进盒即切的半径（盒半径 0.25 的宽松版）")
    ap.add_argument("--settle-speed", type=float, default=1.5)
    ap.add_argument("--settle-s", type=float, default=0.5)
    ap.add_argument("--leg-timeout-s", type=float, default=30.0)
    ap.add_argument("--odom", default="/lio/robo/odom")
    ap.add_argument("--odom-vel-topic", default="/lio/odom")
    ap.add_argument("--cmd-topic", default="/plan/cmd")
    ap.add_argument("--cmd-rate", type=float, default=100.0)
    ap.add_argument("--goal-topic", default="/planning/click_goal")
    ap.add_argument("--super-cmd-topic", default="/planning/pos_cmd")
    ap.add_argument("--super-config", default="super_lio_15m.yaml",
                    help="SUPER 的 config_name（必须在 super_planner/config/ 下真实存在）")
    ap.add_argument("--super-config-dir", default=_DSH + "/hku_super/super_planner/config",
                    help="启动前检查 --super-config 是否存在的目录")
    ap.add_argument("--ref-clamp-m", type=float, default=1.2,
                    help="单拍参考位移上限（两个参考源切换时防跳变；0=不限）")
    ap.add_argument("--ref-no-retract", type=int, default=0,
                    help="1 = 参考**永不后退**：若新参考落在当前指令点的后方（沿当前前进方向的分量为负），"
                         "就保持当前指令点不动，直到新规划追上来。0=关（老行为）。")
    ap.add_argument("--ref-washout-tau", type=float, default=0.0,
                    help=">0 = 参考交接『洗涤器』：当新参考落后于已发布点时，不冻结/不零速，而是保持位置连续"
                         "（offset = last_pub - plan）并以时间常数 tau 秒把它洗掉；offset 的变化率 "
                         "≤ --ref-washout-vmax。这样参考位置不回跳、速度也不会掉到 0。0=关（旧 no-retract 行为）。")
    ap.add_argument("--ref-washout-vmax", type=float, default=0.15,
                    help="洗涤器 offset 变化率上限（m/s），默认 0.15（即速度最多被拉低 0.15 m/s）。")
    ap.add_argument("--plan-debug", type=int, default=0,
                    help="1 = 每 0.5 s 打印一行目标/进度（wall 时间、leg、距 target、goal_i、发布速度、ref age、"
                         "hold/retract/washout），用来把离线发现的『路径环』对到薄层决策上。")
    ap.add_argument("--leg-debug", type=int, default=0,
                    help="1 = 每次换 leg 后的 1.2 s 内打印逐级速度（raw SUPER / slew / clamp / governor / final），"
                         "用来定位『腿起点掉速』是规划侧还是薄层侧。0=关。")
    ap.add_argument("--ref-max-speed-mps", type=float, default=6.0,
                    help="参考的**滑移速率**上限，m/s。这才是真正的限幅：100 Hz 下 1.2 m/拍 = "
                         "120 m/s 的目标滑移，等于没限（实测 missionA-ms-03：参考跳 4.3 m，"
                         "飞机压坡度追它、掉高度触地）。6 m/s 把 4.3 m 抹成 0.7 s；"
                         "4 m/s 的真实巡航只走 0.04 m/拍，不会被削。0=不限。")
    ap.add_argument("--ref-max-speed-z-mps", type=float, default=1.5,
                    help="参考**竖直**滑移速率上限，m/s。竖直不能靠压坡度补救，油门一顶就冲过头："
                         "实测 mz-02/03 在 6 m/s 三维限幅下 U 仍冲到 3.13/3.35 m（指令 2.0）。"
                         "1.5 m/s 把 1.8 m 垂直腿摊到 1.2 s，落在 WP_SPD_UP 2.5 m/s 之内。0=不限。")
    ap.add_argument("--ref-z-hold", type=float, default=0.0,
                    help="把参考的 z 限制在 --ref-z-hold ± --ref-z-tol 里（0=关）。平方航线是定高飞行，"
                         "而 SUPER 的三维优化器在窄走廊里会让 z 上下摆：实测 v2d-01 的参考 z 在"
                         "0.50~3.50 m 之间摆（真值 p95 偏高 +0.82 m，W3 差 0.02 m 不过），"
                         "而任务高度恒为 2.0 m。只在飞机已经爬到位（--ref-z-latch-m）后才生效，"
                         "所以垂直起飞段不受影响。")
    ap.add_argument("--ref-z-tol", type=float, default=0.20,
                    help="--ref-z-hold 的窗口半宽，m。要大于实测跟踪误差、小于 W3 的 ±0.30 m 门。")
    ap.add_argument("--ref-z-latch-m", type=float, default=1.60,
                    help="飞机（估计）高度超过这个值后锁存 --ref-z-hold，m。")
    ap.add_argument("--entry-max-speed-mps", type=float, default=0.0,
                    help="发射段（pad 与第一条腿）的参考限速，m/s；0=不限。起飞后的第一段是从悬停直接"
                         "接 4-5 m/s，飞机滞后 0.3-0.5 s，实测开头 10-20 s 的 |cmd−truth| p90 是"
                         "0.71-0.92 m 而全程只有 0.55-0.60（v3h-01，scripts/residual_segment.py），"
                         "W6 的四等分判据正是被这一段顶掉的（第一段 0.81 vs 0.56/0.51/0.58）。"
                         "发射段没有速度指标，慢一点不损失什么。")
    ap.add_argument("--final-arrive-m", type=float, default=0.0,
                    help="最后一条腿的到达半径（0=沿用 --arrive-m）。最后一条腿没有 pass-by，"
                         "实测 0.3 m 会让飞机在末目标附近绕圈（158a 4.7 s）；0.5 m 让它一次通过。")
    ap.add_argument("--pass-by-m", type=float, default=0.0,
                    help="『越过航点』判据的横向容差，m。>0 时到达 = **已越过航点所在平面**且横向偏差"
                         "≤该值（不是『进入半径』）。半径判据在高速切角时永远触发不了：90° 角、"
                         "转弯半径 R 的切角量是 R*(sqrt2-1)，5 m/s / max_acc 9 时约 1.2 m。"
                         "实测 missionA-pl-01：目标前推 6 m 后，飞机飞了 300 s 只算到 1 个航点。"
                         "0=关（老行为）。")
    ap.add_argument("--pass-by-long-m", type=float, default=0.0,
                    help="『越过航点』判据的**沿航迹**上界，m。0=老行为（半平面：along>=0 无上界）——"
                         "这个形状在目标与出弯方向共线时会误判：实测 missionA-cp-01 里"
                         "『ARRIVED at waypoint 2: the vehicle is 13.780 m from it』，一圈误判两次，"
                         "自报 13/13 而真值只到 7/13（scripts/verify_waypoints.py）。>0 时判据变成"
                         "一个盒子：0 <= along <= 该值 且 lateral <= pass-by-m。")
    ap.add_argument("--goal-pva", type=int, default=0,
                    help="1 = 用 PVA goal（mars PositionCommand 到 <goal-topic>_pva）：goal 仍是角点，"
                         "但把**离开角点的速度**一起给 SUPER，于是轨迹终点不是静止点、转角不停车。"
                         "需要 SUPER 打过 scripts/patch_goal_pva.py 并配置 super_planner/goal_pva_en=true。")
    ap.add_argument("--pre-goal-m", type=float, default=0.0,
                    help="★ 离当前角点还剩该距离时，把**下一个**角点发给 SUPER ★ 于是当前角点成为轨迹的"
                         "内部点、不在那里停车；而 A* 只有这么点余量，切不出大弯（与 --goal-lead 1 不同，"
                         "后者在 15 m 外换目标，实测切掉 8-9 m、W1b 7/13）。到达判据不变。0=关。")
    ap.add_argument("--corner-mode", default="outgoing",
                    choices=("outgoing", "bisector", "incoming"),
                    help="PVA goal 的终点速度方向：outgoing=沿出弯腿（实测 90° 角不可行，pv2-01 95 次优化失败）；"
                         "bisector=来向与去向的角平分线（90° 角 ⇒ 45°，推荐试）；incoming=沿来向（对照）。")
    ap.add_argument("--corner-speed-list", default="",
                    help="每个角的安全速度，逗号分隔，按圈循环（例如 \"2.0,2.4,2.0,2.4\"）。"
                         "空=用 --corner-speed。来源：scripts/hex_corner_speeds.py 的 v_safe。")
    ap.add_argument("--corner-speed", type=float, default=2.0,
                    help="PVA goal 的出弯速度大小，m/s。由几何决定：本世界两个紧角净空圆角 R=0.95 m，"
                         "v=sqrt(a_lat*R)≈2.0（scripts/corner_room.py）；2.5 m/s 时深偏差 0.40 m，"
                         "仍小于紧角的参考净空 0.45 m，但余量很薄。")
    ap.add_argument("--resync-s", type=float, default=1.5,
                    help="R1' resync 超时（s）：plan-box 的目标超前于 pacer，且飞机已到达该目标而 pacer leg 未推进"
                         "超过该时长时，退回 pacer 在手角点。0=关闭。")
    ap.add_argument("--super-odom", default="/lio/robo/odom")
    ap.add_argument("--super-cloud", default="/lio/cloud_world")
    ap.add_argument("--tour", choices=["square", "world"], default="square",
                    help="square = the legacy --square-m tour; world = read mission.corners from --world "
                         "(the hexagon arm uses this, so the waypoints and the map have one source)")
    ap.add_argument("--no-super", action="store_true", help="不自己起 fsm_node（调试用）")
    ap.add_argument("--stale-s", type=float, default=1.0, help="SUPER 断流多久后改发 hold")
    ap.add_argument("--stale-resend-s", type=float, default=0.8,
                    help="参考断流多久后尝试重发当前 goal（秒），用于唤醒 FSM 的 WAIT_GOAL（轨迹提前结束的兜底）。")
    ap.add_argument("--stale-resend-gap-s", type=float, default=0.8,
                    help="两次 stale-resend 的最小间隔（秒）。")
    ap.add_argument("--stale-resend-max", type=int, default=5,
                    help="一次断流 episode 内最多重发几次（有新参考到达即重置计数）。")
    ap.add_argument("--stale-fail-s", type=float, default=3.0,
                    help="★ 参考断流多久后**退出**（让 supervisor 按名字中止）. MEASURED phase10a: SUPER had a "
                         "PlannerFromRest stall (repeated PathSearch start dbg, aircraft holding 3.1 m from the "
                         "next corner) and this 3.0 s threshold killed the sortie (W1 6/13).  A stall is not a "
                         "reason to abandon a good tour: raise it to give the planner time to escape.")
    ap.add_argument("--ref-z-offset-m", type=float, default=0.0,
                    help="★ WHTF-Z-DATUM (2026-11-26) ★ add this many metres to the PUBLISHED altitude.  "
                         "MEASURED phase9f forensics: the command z is constant 2.022 m, the truth flies "
                         "1.869 m, and the FCU's own altitude estimate is +0.122 m above the truth while the "
                         "raw LIO is +0.014 m - i.e. the EKF/extnav ALTITUDE DATUM is ~0.12 m above the "
                         "world datum (calib t_WL z is +0.1156 m).  The vehicle holds the commanded altitude "
                         "in the FCU frame, so compensating the published z by the measured datum makes the "
                         "truth fly the altitude the mission asks for.  0 = historical behaviour.")
    ap.add_argument("--ref-v-slew", type=float, default=0.0,
                    help="★ WHTF-REF-VSLEW (2026-11-26) ★ slew limit on the commanded VELOCITY (m/s^2).  0 = off."
                         " MEASURED flight_quality Q3: the reference VELOCITY steps by up to 0.40-0.53 m/s in"
                         " 20 ms (20-26 m/s^2 of commanded acceleration) at waypoint handovers; the aircraft"
                         " overshoots those steps and scripts/analyze_loops.py counts 2-9 truth loops whose"
                         " command never loops.  Slew-limiting v keeps the position/velocity/acceleration"
                         " triple close to the planner's while never showing the FCU a step it cannot follow.")
    ap.add_argument("--log-period-s", type=float, default=5.0)
    ap.add_argument("--selftest", action="store_true")
    args, _unknown = ap.parse_known_args()

    if args.selftest:
        return selftest()

    # 启动横幅：把"这一趟到底开了什么"写进日志。一个没被读到的开关和一个没效果的开关长得一样
    # （本项目已为此付过两次学费），所以凡是被命令行打开的参考整形项都在这里报一行。
    add_lio_path(args.lio_root)
    from common import frames                      # noqa: E402  前工程：唯一的 L↔W 换算
    from planner import cmd_stream                 # noqa: E402  前工程：到达/悬停/推进判定

    # ★ 航线来源 ★
    #   --tour world（默认 in the hex arm）: 用世界文件里的 mission.corners（一 lap 的角点 × laps），
    #     这样**航点与地图同源**，世界文件冻结（SPEC S5）就等于航点冻结；hexagon 只能这么喂。
    #     第 87 轮：`laps` 现在真的生效（见 world_tour 的注释——在那之前它被忽略，一直飞 18 个角点）。
    #   --tour square: 老行为，用 --square-m 生成正方形巡游（v1/v2 的方形任务）。
    if args.tour == "world":
        try:
            corners_w, tour_info = world_tour(args.world, args.laps, args.z, verbose=True)
        except ValueError as _exc:
            print("FATAL: --tour world: %s" % _exc, flush=True)
            return 2
        if args.vertical_first_m is not None:
            corners_w = np.vstack([np.array([[0.0, 0.0, float(args.vertical_first_m)]]), corners_w])
        hold0 = float(args.first_hold_s)
        print("   tour: %d corners + %s = %d targets (%d laps requested, %d flown)"
              % (tour_info["corners_flown"],
                 "a vertical first leg" if args.vertical_first_m is not None else "no vertical leg",
                 len(corners_w), tour_info["laps_requested"],
                 tour_info["corners_flown"] // max(1, tour_info["corners_per_lap"])),
              flush=True)
    else:
        corners_w, hold0 = square_tour(args.square_m, args.laps, args.z, first_hold_s=args.first_hold_s,
                                       vertical_first_m=args.vertical_first_m)
    holds = [hold0] + [args.hold_s] * (len(corners_w) - 1)

    # ---- calib：**显式**，没有"拟合一下"这条后路 ----
    # ★ 默认值必须与 bridge 的兜底**逐位一致** ★
    #   bridge（`bridge_node.load_calib()`）在没有 `--calib-file` 时用
    #       frames.Calib.predicted(spawn_heading_deg=0.0, world_axes="body")
    #   即 L→W = R_z(+90°) + t=(0, +0.05, +0.10) m。
    #   我一开始在这里用单位阵，于是在 `NAV_SOURCE=truth`（harness 不传 calib）时：
    #       薄层把 W 的点当 L 发 → bridge 又按 +90° 转一次 → 飞机去的是**旋转 90° 的正方形**。
    #   现场证据：setpoints.csv 第一条 cmd=(7.50, −7.45, 2.10)，而薄层发的第一个角点是 (−7.5, −7.5)，
    #   (−7.5,−7.5) 绕 +90° 正是 (7.5,−7.5) —— 同一批命令被转了两次。
    if args.calib_file and os.path.exists(args.calib_file):
        with open(args.calib_file) as fh:
            d = json.load(fh)
        calib = frames.Calib(R_WL=np.array(d["R_WL"], dtype=float),
                             t_WL=np.array(d["t_WL"], dtype=float))
        print("calib: L->W from %s: %s" % (args.calib_file, calib.summary()), flush=True)
    else:
        calib = frames.Calib.predicted(spawn_heading_deg=0.0, world_axes="body")
        print("calib: NO --calib-file -> using the SAME predicted fallback as the bridge (%s).\n"
              "       这是 bridge 的兜底值；只要两边一致，W 的点就会被 bridge 还原回 W。\n"
              "       LIO 臂（NAV_SOURCE=lio）harness 会给两边同一份 _stage/calib.json，那时用实测值。"
              % calib.summary(), flush=True)
    R_LW = calib.R_WL.T
    corners_l = (R_LW @ (corners_w - calib.t_WL).T).T

    print("tour : %d 个航点（%g m 正方形 × %d 圈），W 系, z=%.2f" %
          (len(corners_w), args.square_m, args.laps, args.z), flush=True)
    print("       W 范围 x[%.2f,%.2f] y[%.2f,%.2f] → L 范围 x[%.2f,%.2f] y[%.2f,%.2f]" % (
        corners_w[:, 0].min(), corners_w[:, 0].max(), corners_w[:, 1].min(), corners_w[:, 1].max(),
        corners_l[:, 0].min(), corners_l[:, 0].max(), corners_l[:, 1].min(), corners_l[:, 1].max()),
        flush=True)
    print("       arrive %.2f m, hold %.1f s, cmd %.0f Hz, SUPER cmd topic %s" %
          (args.arrive_m, args.hold_s, args.cmd_rate, args.super_cmd_topic), flush=True)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseStamped, Quaternion
    from nav_msgs.msg import Odometry

    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    except Exception:                                   # noqa: BLE001
        rclpy.init(args=[])
    node = Node("planner_source_super")

    try:
        from quadrotor_msgs.msg import PositionCommand as CmdMsg
    except ImportError as exc:
        print("CANNOT START: quadrotor_msgs 不可用 (%s)" % exc, flush=True)
        return 2
    try:
        from mars_quadrotor_msgs.msg import PositionCommand as MarsMsg
    except ImportError as exc:
        print("CANNOT START: mars_quadrotor_msgs 不可用 (%s)" % exc, flush=True)
        return 2

    # 出口 QoS 与前工程一致：latched，深 5，RELIABLE
    qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cmd_pub = node.create_publisher(CmdMsg, args.cmd_topic, qos)
    goal_pub = node.create_publisher(PoseStamped, args.goal_topic, 10)
    # PVA goal topic must be <click_goal_topic> + "_pva": that is what fsm_ros2.hpp subscribes when
    # click goals are enabled (patch_goal_pva.py).
    goal_pva_pub = node.create_publisher(MarsMsg, args.goal_topic + "_pva", 10)
    best_effort = QoSProfile(depth=200, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT)

    def now_goal():
        return time.monotonic()

    state = {"p_l": None, "v_l": None, "n": 0, "prev_p": None, "prev_wall": 0.0,
             "ref": None, "ref_wall": 0.0, "n_ref": 0, "goal_i": -1,
             "last_pub": None, "last_pub_t": None, "last_pace_wall": 0.0, "hold_yaw": 0.0,
             # WHTF-PREGOAL-LATCH (2026-11-25): the leg for which --pre-goal-m has already advanced the
             # goal to i_leg+1.  Without this latch the choice was re-evaluated EVERY tick against a moving,
             # noisy LIO distance and the goal alternated A/B/A/B (measured phase4v: 30 straight-away
             # goal sends alternating between corner 1 and corner 2, then 2 and 3, ...; only 6 of 13
             # waypoints were reached and W1b fell to 3/13 with 0.58 m misses).  The latch makes the
             # advance MONOTONIC per leg: once the current corner has been handed over as an interior
             # point, the next corner stays the goal until the pacer really advances.
             "pre_goal_leg": -1}

    def here_w():
        if state["p_l"] is None:
            return None
        return calib.R_WL @ state["p_l"] + calib.t_WL

    def on_odom(m):
        p = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
        now = time.monotonic()
        dt = now - state["prev_wall"]
        if state["prev_p"] is not None and dt > 1e-3:
            raw = (p - state["prev_p"]) / dt
            state["v_l"] = raw if state["v_l"] is None else 0.8 * state["v_l"] + 0.2 * raw
        state["prev_p"], state["prev_wall"] = p, now
        state["p_l"], state["n"] = p, state["n"] + 1
        # ★ 步进器按 50 Hz 走，不按 odom 的 200 Hz 走 ★
        #   pacer.step 是整个航点状态机（到达判定、驻留、超时、相位切换）。它原来在**每一条**
        #   odom 上跑，而 /lio/robo/odom 实测 198 Hz —— 4 倍的活干在同一件事上。
        #   实测我的薄层占 128% CPU（一个 100 Hz 发布者不该超过一个核的零头），
        #   而这台机器上每一分 CPU 都要让给雷达仿真。50 Hz 对"到达/驻留"判定绰绰有余。
        if now - state["last_pace_wall"] >= 0.02:
            state["last_pace_wall"] = now
            pacer.step(here_w(),
                       None if state["v_l"] is None else float(np.linalg.norm(state["v_l"][:2])),
                       now)

    def on_odom_vel(m):
        v = np.array([m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z])
        if float(np.linalg.norm(v)) > 1e-6:
            state["v_l"] = v

    def on_ref(m):
        """SUPER 的参考：位置/速度/加速度是 L，**yaw 也是 L 系的角**（yaw_mode=2，沿速度方向）。

        ★ 第 88 轮审查 F2：yaw 不能直接搬 ★
          `/plan/cmd` 的 yaw 字段按 `cmd_stream.py:83-91` 的契约是**飞控的罗盘航向**
          （0=北, +90=东），而 SUPER 给的是 **L 系的 ENU 角**。以前这里写"已经是 FCU 的航向语义，
          直接搬"，于是整条链把 L 系的角当成罗盘航向发了出去。实测（kn3-01-01，5015 个采样）：
          `yaw_cmd` 等于真实航向的**相反数**（中位 7.3°、rms 28.7°），飞控照做了 5.9° 以内 ——
          也就是大半条航线上机头是歪的。换算只允许在 `common.frames.l_to_wire_yaw` 里做一次，
          在**发布那一拍**做（见 on_timer），这里保持 L 系原值。
        """
        state["ref"] = (np.array([m.position.x, m.position.y, m.position.z]),
                        np.array([m.velocity.x, m.velocity.y, m.velocity.z]),
                        np.array([m.acceleration.x, m.acceleration.y, m.acceleration.z]),
                        float(getattr(m, "yaw", 0.0)), float(getattr(m, "yaw_dot", 0.0)))
        state["ref_wall"], state["n_ref"] = time.monotonic(), state["n_ref"] + 1
        # WHTF-WAITGOAL-FIX: a reference just arrived -> the FSM is alive again; reset the stale-resend
        # budget so a LATER deadlock (e.g. Traj finish before the arrival gate) gets its own attempts.
        state["stale_resends"] = 0
        state["last_stale_resend_t"] = -1e9
    def seg_len_w(i):
        if i <= 0:
            return float(np.linalg.norm(corners_w[0][:2]))
        return float(np.linalg.norm(corners_w[i][:2] - corners_w[i - 1][:2]))

    pacer = cmd_stream.TourPacer(corners_w, args.hold_s, args.arrive_m, args.settle_speed,
                                 args.settle_s, args.leg_timeout_s, time.monotonic(),
                                 log=lambda s: print(s, flush=True), seg_len_w=seg_len_w,
                                 odom_label=args.odom, leg_speed=1.0,
                                 entry_hold_s=args.first_hold_s, holds=holds,
                                 # >0 turns on the "passed the waypoint" arrival test, which is what
                                 # lets the tour advance when the plan CARRIES SPEED through a
                                 # corner instead of stopping on it (see cmd_stream.py:step,
                                 pass_by_m=args.pass_by_m,
                                 pass_by_long_m=getattr(args, "pass_by_long_m", 0.0),
                                 final_arrive_m=float(getattr(args, "final_arrive_m", 0.0) or 0.0))

    node.create_subscription(Odometry, args.odom, on_odom, best_effort)
    node.create_subscription(Odometry, args.odom_vel_topic, on_odom_vel, best_effort)
    # ★★ P0：必须用 BEST_EFFORT 订 SUPER 的出口 ★★
    #   SUPER 的 `/planning/pos_cmd` 发布者是 `QoS(1).best_effort().keep_last(1)`
    #   （`super_planner/include/ros_interface/ros2/fsm_ros2.hpp:313-320`）。
    #   rclpy 的默认订阅是 RELIABLE → **永远匹配不上 → on_ref 一次都不触发**。
    #   我之前用默认 QoS，于是 state["ref"] 恒为 None，全程发 hold_sample（15 m 外的角点），
    #   飞机按"盲飞向角点"飞完了方形 —— swap-02..08 的那些"SUPER 规划出了 15 m 的边"全都不是 SUPER。
    qos_ref = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(MarsMsg, args.super_cmd_topic, on_ref, qos_ref)
    def publish_goal_if_needed(force=False):
        """pacer 换航点 → 一次 W→L 的 goal 给 SUPER（显式用 calib，不拟合）。

        force：SUPER 还没出过参考时每秒重发同一个 goal。fsm_node 是 Popen 之后才 spin 的，它建 goal
        订阅要 5–10 s；首个 goal 必丢，丢了以后 SUPER 停在 WAIT_GOAL，只有新 goal 能唤醒它。
        """
        # PRE-GOAL（--pre-goal-m）：离当前角点还剩 pre_goal_m 米时，把下一个角点发给 SUPER，当前角点
        # 因此成为**轨迹内部点**（SUPER 每条轨迹终点速度恒为 0，把角点当目标就必然在那里停）。
        # 到达判据不变：pacer 仍量到 pacer.i_leg 那个角点（pass-by 盒）。
        pre = float(getattr(args, "pre_goal_m", 0.0) or 0.0)
        sent_i = pacer.i_leg
        # 停机坪那一条腿（i_leg=0，竖直起飞）不能用 pre-goal：实测会跳过爬升（真值最高 0.39 m）。
        if pre > 0.0 and pacer.i_leg >= 1 and pacer.i_leg < len(corners_l) - 1:
            if state["pre_goal_leg"] == pacer.i_leg:
                # 本 leg 已经提前过一次：保持"下一个角点"单调，不来回切
                sent_i = pacer.i_leg + 1
            else:
                p_w_now = here_w()
                if p_w_now is not None:
                    d_now = float(np.linalg.norm(np.asarray(p_w_now, float)[:2]
                                                 - corners_w[pacer.i_leg][:2]))
                    if d_now < pre:
                        sent_i = pacer.i_leg + 1
                        state["pre_goal_leg"] = pacer.i_leg
        # RESYNC（--resync-s）：计划层已提前到下一角点、飞机也到了 sent target，但 pacer 迟迟不推进
        # （漏掉一次 pass-by 会让目标序列永久错位）→ 回退到手上角点重新接近。
        _resync_s = float(getattr(args, "resync_s", 1.5) or 0.0)
        if _resync_s > 0.0 and sent_i > pacer.i_leg:
            _p_rs = here_w()
            if _p_rs is not None:
                _d_sent = float(np.linalg.norm(np.asarray(_p_rs, float)[:2]
                                              - corners_w[min(sent_i, len(corners_w) - 1)][:2]))
                if _d_sent < 0.6:
                    if state.get("resync_leg") != pacer.i_leg:
                        state["resync_leg"] = pacer.i_leg
                        state["resync_t"] = now_goal()
                    elif now_goal() - float(state.get("resync_t") or now_goal()) > _resync_s:
                        print("CARROT-RESYNC t_wall=%.3f leg %d/%d: sent target reached (d=%.2f m) but pacer "
                              "did not advance for %.1f s -> fall back to the in-hand corner"
                              % (time.monotonic(), pacer.i_leg + 1, len(corners_l), _d_sent, _resync_s), flush=True)
                        sent_i = pacer.i_leg
                        state["pre_goal_leg"] = None
                        state["resync_t"] = now_goal()
                else:
                    state["resync_t"] = None
        if sent_i == state["goal_i"] and not force:
            return
        if sent_i == state["goal_i"] and force and (now_goal() - state["last_goal_t"]) < 1.0:
            return
        if sent_i != state["goal_i"]:
            state["stale_resends"] = 0
        state["goal_i"] = sent_i
        state["last_goal_t"] = now_goal()
        g = PoseStamped()
        g.header.stamp = node.get_clock().now().to_msg()
        g.header.frame_id = cmd_stream.FRAME_L
        gi_t = int(min(max(sent_i, pacer.i_leg), len(corners_l) - 1))
        pl = corners_l[gi_t].copy()
        # PVA GOAL（--goal-pva 1）：目标仍是角点（W1b 不放宽），但把**离开角点的速度**一起给 SUPER，
        # 方向由 --corner-mode 决定（bisector = 来向+去向的角平分线），大小 --corner-speed(-list)。
        # 停机坪腿与最后一个航点必须给 0（要停；给水平出弯速度会让 MINCO 每拍 feasibility 失败）。
        vout = np.zeros(3)
        if int(getattr(args, "goal_pva", 0)) and 0 < gi_t < len(corners_l) - 1:
            u_out = corners_l[gi_t + 1] - corners_l[gi_t]
            u_in = corners_l[gi_t] - corners_l[gi_t - 1]
            u_out = u_out / max(float(np.linalg.norm(u_out[:2])), 1e-9)
            u_in = u_in / max(float(np.linalg.norm(u_in[:2])), 1e-9)
            mode = str(getattr(args, "corner_mode", "outgoing"))
            if mode == "bisector":
                u = u_in + u_out
            elif mode == "incoming":
                u = u_in
            else:
                u = u_out
            nv = float(np.linalg.norm(u[:2]))
            # 每个角的安全速度可以不同（几何定）：--corner-speed-list "0.9,1.2,..." 按圈循环
            csl = str(getattr(args, "corner_speed_list", "") or "")
            if csl:
                vals = [float(x) for x in csl.split(",") if x.strip()]
                vc = vals[(gi_t - 1) % len(vals)] if vals else float(args.corner_speed)
            else:
                vc = float(args.corner_speed)
            if nv > 1e-6:
                vout = np.array([vc * u[0] / nv, vc * u[1] / nv, 0.0])
        state["last_goal_pt_l3"] = np.array([float(pl[0]), float(pl[1]), float(pl[2])], float)
        if int(getattr(args, "goal_pva", 0)):
            m = MarsMsg()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = cmd_stream.FRAME_L
            m.position.x, m.position.y, m.position.z = float(pl[0]), float(pl[1]), float(pl[2])
            m.velocity.x, m.velocity.y, m.velocity.z = float(vout[0]), float(vout[1]), float(vout[2])
            m.acceleration.x = m.acceleration.y = m.acceleration.z = 0.0
            m.jerk.x = m.jerk.y = m.jerk.z = 0.0
            m.yaw, m.yaw_dot = 0.0, 0.0
            m.trajectory_id = int(pacer.i_leg + 1)
            m.trajectory_flag = 1
            goal_pva_pub.publish(m)
            print("GOAL %d/%d → SUPER [PVA]: W(%s) = L(%.2f, %.2f, %.2f)  v_out (%.2f, %.2f)%s"
                  % (pacer.i_leg + 1, len(corners_w), np.round(corners_w[gi_t], 2),
                     pl[0], pl[1], pl[2], vout[0], vout[1],
                     "  [resend]" if force else ""), flush=True)
            return
        g.pose.position.x, g.pose.position.y, g.pose.position.z = float(pl[0]), float(pl[1]), float(pl[2])
        g.pose.orientation = Quaternion(w=1.0)
        goal_pub.publish(g)
        print("GOAL %d/%d → SUPER: W(%s) = L(%.2f, %.2f, %.2f)%s"
              % (pacer.i_leg + 1, len(corners_w), np.round(corners_w[gi_t], 2),
                 pl[0], pl[1], pl[2], "  [resend]" if force else ""), flush=True)


    def hold_sample(force_vertical=False):
        """SUPER 还没出参考 / 断流时的兜底。

        ★ 三种情形要分开（这是第二轮审查抓到的启动死锁）★
          (a) **还没收到过任何参考**（`n_ref == 0`）：`fsm_node` 是 Popen 之后才 spin 的，
              它建 goal 订阅要 5–10 s，而我第一拍就把首个 goal 发了 → **必丢**。
              这一段必须发**竖直腿目标**（停机坪正上方、z=2.0）：盲爬到 2 m 是安全的，
              而且 pacer 的 `_arm` 需要 z>0.5 或位移>0.5 m —— 发"当前位置"会让它永不 arm、
              永不换 leg、永不再发 goal，整套死锁。
              （旧版发 15 m 外的角点只是"盲爬"才偶然绕过这个 race，代价是盲飞。）
          (b) 有过参考但断流：**保持最后被指令点**（前工程 `ego_source.py:305-320` 的语义）。
          (c) 完全没有位姿：发竖直腿目标。

        `force_vertical` 用于**第一段（竖直腿）**：那一段故意由我们自己飞单调爬升，
        不用 SUPER 的参考。理由见 on_timer 里的注释。
        """
        if force_vertical or state["n_ref"] == 0:
            p = corners_l[0].copy()          # 竖直腿目标（(0,0,vertical_first_m) 或首角点）
        elif state["last_pub"] is not None:
            p = state["last_pub"].copy()
        elif state["p_l"] is not None:
            p = state["p_l"].copy()
        else:
            p = corners_l[0].copy()
        return cmd_stream.CmdSample(p, np.zeros(3), np.zeros(3),
                                    state["hold_yaw"], 0.0,
                                    pacer.i_leg + 1,
                                    cmd_stream.TRAJECTORY_STATUS_COMPLETED if pacer.done
                                    else cmd_stream.TRAJECTORY_STATUS_READY)

    def on_timer():
        # ★ WHTF-CARROT-WATCHDOG (2026-11-26) ★  在没有到达、没有超时的情况下，pacer 的 leg 长期不前进是
        #   "extended goal / carrot 死锁"的直接症状（phase20a：切角 0.54 m 让到达判据错过，plan box 每拍
        #   重发同一个延伸目标，SUPER 反复 rest-to-rest 规划，飞机在延伸点附近绕圈 7 次）。这里把症状
        #   打印出来，下一次飞行不用再靠事后回溯才发现。
        try:
            _p = state.get("p_l")
            _g = state.get("last_goal_pt_l3")
            _v = state.get("v_l")
            if _p is not None and _g is not None and not pacer.done:
                _leg = int(pacer.i_leg)
                if state.get("wd_leg") != _leg:
                    state["wd_leg"] = _leg
                    state["wd_since"] = time.monotonic()
                else:
                    _dt = time.monotonic() - float(state.get("wd_since", time.monotonic()))
                    _spd = float(np.linalg.norm(np.asarray(_v, float)[:2])) if _v is not None else 0.0
                    _d = float(np.linalg.norm(np.asarray(_p, float)[:2] - _g[:2]))
                    if _dt > 1.5 and _d < 0.6 and _spd < 0.30:
                        if time.monotonic() - float(state.get("wd_last_print", 0.0)) > 1.5:
                            state["wd_last_print"] = time.monotonic()
                            print("CARROT WATCHDOG: leg %d has not advanced for %.1f s while the vehicle is "
                                  "%.2f m from the sent goal and moving %.2f m/s -- extended-goal deadlock "
                                  "suspected (arrival gate missed after a corner cut?)"
                                  % (_leg + 1, _dt, _d, _spd), flush=True)
        except Exception:                                # noqa: BLE001
            pass
        # 还没收到过任何参考 → 每秒重发 goal（否则首个 goal 在 fsm_node 建好订阅前就丢了，永不唤醒）
        # ★ WHTF-STALE-GOAL-RESEND (2026-11-25) ★ ALSO resend when a reference HAS been seen but the stream
        #   has gone quiet for >0.8 s.  MEASURED phase4w (PRE_GOAL_M=1.5 + latching): SUPER reached the
        #   goal of the last dispatched corner, logged "Traj finish." and went WAIT_GOAL; the pacer had not
        #   declared arrival (LIO distance was just outside the 0.5 m gate) so no new goal was sent, the
        #   reference stayed silent >3 s and the plan box rejected the sortie ("SUPER 参考断流 3.0 s") at
        #   153 s -> the tour died mid-way (4/13 waypoints).  A goal message is what wakes the FSM out of
        #   WAIT_GOAL, so after a stale period the SAME goal is re-sent (the existing 1 s throttle keeps it
        #   from flooding).  The distance/speed of that last-metre standoff are printed so the next flight
        #   says WHY the gate was missed instead of only that it was.
        # MEASURED CORRECTION (2026-11-26 00:30): the first version fired whenever the reference was
        # >0.8 s old, i.e. DURING SUPER'S OWN PLANNING FAILURES.  It re-sent a goal every ~1 s, each re-send
        # reset the FSM's new_goal, and the flight never converged: phase4x spent 40 s on the pad
        # ("LEG 2 TIMEOUT ... 9.932 m from waypoint 2"), the tour then advanced artificially and the rest of
        # the sortie was chaos (6 loops, one 14 s command hold).  Now: one re-send attempt every 2.5 s, only
        # after 2.0 s of silence, and at most 3 attempts per goal -- enough to wake a finished FSM, not
        # enough to thrash a planner that is already retrying.
        _stale_age = (time.monotonic() - state["ref_wall"]) if state["ref_wall"] else 0.0
        # WHTF-WAITGOAL-FIX (Phase 1, 2026-11-27): the old rule needed 2.0 s of silence and only 3 attempts
        # per FLIGHT (counter never reset), so a second deadlock could not be woken: MEASURED phase103b
        # (corner 1.0): FSM logged `Traj finish.` -> WAIT_GOAL, the pacer's arrival gate was still 10 m
        # away (next leg), no goal was sent, the reference stayed silent and the sortie aborted at 3.0 s.
        # Now: if the stream is quiet AND we are near the sent goal (the WAIT_GOAL signature) or the gap
        # is very long, re-send the SAME goal with a short throttle; counters reset as soon as a reference
        # arrives, so each deadlock gets its own budget.
        _near_sent = False
        try:
            _p = state.get("p_l")
            _g = state.get("last_goal_pt_l3")
            if _p is not None and _g is not None:
                _near_sent = float(np.linalg.norm(np.asarray(_p, float)[:2] - np.asarray(_g, float)[:2])) < 1.5
        except Exception:                            # noqa: BLE001
            pass
        _sr_s = float(getattr(args, "stale_resend_s", 0.8) or 0.8)
        _sr_gap = float(getattr(args, "stale_resend_gap_s", 0.8) or 0.8)
        _sr_max = int(getattr(args, "stale_resend_max", 5) or 5)
        _stale_force = bool(state["n_ref"] > 0 and pacer.i_leg < len(corners_l) - 1 and not pacer.done
                            and ((_stale_age > _sr_s and _near_sent) or _stale_age > 2.0 * _sr_s)
                            and (time.monotonic() - state.get("last_stale_resend_t", -1e9)) > _sr_gap
                            and state.get("stale_resends", 0) < _sr_max)
        if _stale_force:
            state["last_stale_resend_t"] = time.monotonic()
            state["stale_resends"] = int(state.get("stale_resends", 0)) + 1
            _pw = here_w()
            if _pw is not None and pacer.i_leg < len(corners_l):
                _d = float(np.linalg.norm(np.asarray(_pw, float)[:2] - corners_w[pacer.i_leg][:2]))
                _v = None if state["v_l"] is None else float(np.linalg.norm(np.asarray(state["v_l"])[:2]))
                print("GOAL RESEND after stale reference: leg %d, |p-target| %.3f m (gate %.2f), |v| %s, "
                      "goal_i %d" % (pacer.i_leg + 1, _d, pacer.arrive_m,
                                     "n/a" if _v is None else "%.2f m/s" % _v, state["goal_i"]),
                      flush=True)
        publish_goal_if_needed(force=(state["n_ref"] == 0 or _stale_force))
        # ★ P0：SUPER 死了要大声说，不能静默继续发 hold ★
        #   但收尾阶段（stop.flag）是先杀子进程再退出的，那时看到 rc=-15 是正常的，不要误报。
        if child is not None and child.poll() is not None and not stop["flag"]:
            print("FATAL: fsm_node 已退出 (rc=%s) —— SUPER 不在环里了，停止发指令流"
                  % child.returncode, flush=True)
            stop["rc"] = 3
            stop["flag"] = True
            return
        now = time.monotonic()
        ref = state["ref"]
        # ★★ 参考断流太久 ⇒ 立刻失败退出，不要一路 hold 到撞围栏（第 88 轮补 8）★★
        #   MEASURED missionA-kw9-01-02：SUPER 从第 6 个航点（约 t=60 s）起不再发布新参考，
        #   `[status]` 的计数冻在 4312、age 一路涨到 **61 s**，而本层按 `--stale-s 1.0` 只是
        #   "保持上一点"，于是一条**冻住的目标**把飞机带了 50 多秒，最后是围栏/高度门在 100 m 外
        #   才中止。同一时刻 LIO 与真值只差 0.02 m —— 也就是说**跑飞的是参考，不是估计器**。
        #   `child.poll()` 只能发现进程"退出"，发现不了"活着但不发"，所以必须按**数据年龄**判。
        #   退出码 4 会让 `/plan/cmd` 停止，supervisor 的"规划静默 3 s"门随即按名字中止。
        if (child is not None and stop.get("rc", 0) == 0 and state["n_ref"] > 0 and not pacer.done
                and (now - state["ref_wall"]) > float(getattr(args, "stale_fail_s", 3.0))):
            print("FATAL: SUPER 参考断流 %.1f s（>%.1f s 阈值）—— 停止发指令流，让 supervisor 按名字中止"
                  % (now - state["ref_wall"], float(getattr(args, "stale_fail_s", 3.0))), flush=True)
            stop["rc"] = 4
            stop["flag"] = True
            return
        # ★ 第一段（竖直腿）由我们自己飞，不用 SUPER 的参考 ★
        #   MEASURED missionA-ny-02: the plan box stayed on leg 1/13 for the WHOLE 57 s sortie
        #   (`cmd x` in -0.12..+0.03, `cmd y` in -0.03..+0.95, i.e. it never left the pad) while
        #   `cmd_z` wandered 1.02..1.99 with NO trend.  That wander is SUPER's: its FSM only emits
        #   rest2rest trajectories and replans at replan_rate, and PlanFromRest zeroes the initial
        #   velocity every time, so for a goal only 1.8 m away the reference keeps decelerating to
        #   zero and re-accelerating -- a bob of about +-0.5 m.  The aircraft followed it, bounced
        #   off the floor twice (truth_U 1.01 -> 0.10 -> 1.43), and the pacer's 0.45 m height gate
        #   never latched, so the tour never started.
        #   The first leg is BY DESIGN a blind vertical climb ("盲爬到 2 m 是安全的"), so it is
        #   flown here as a monotone ramp to the vertical-leg target, shaped by the rate limiter,
        #   and SUPER takes over from leg 2 onward.
        on_vertical_leg = (pacer.i_leg == 0)
        state["is_hold"] = False
        _ref_age = (now - state["ref_wall"]) if state["ref_wall"] else 0.0
        if on_vertical_leg or ref is None or _ref_age > args.stale_s:
            # WHTF-GOV-HOLD-FIX: while SUPER is silent the plan box HOLDS (and the governor is
            # bypassed), so it never creeps toward a stale target.
            state["is_hold"] = True
            s = hold_sample(force_vertical=on_vertical_leg)
            state["_src"] = "hold"
        else:
            # ★★ yaw 在这一拍换算成飞控的罗盘航向（第 88 轮审查 F2）★★
            #   换算只允许发生在 common.frames.l_to_wire_yaw 里（一处），且必须用**同一份 calib**
            #   把位置和航向都转过去；否则机头与航迹不是一个坐标系，实测偏差中位 7.3°、rms 28.7°。
            yaw_ned = float(frames.l_to_wire_yaw(ref[3], calib))
            if not state.get("yaw_logged"):
                state["yaw_logged"] = True
                print("YAW: SUPER yaw %.4f rad (L) -> wire heading %.4f rad (%.1f deg), "
                      "calib yaw %.3f deg" % (float(ref[3]), yaw_ned, math.degrees(yaw_ned),
                                              calib.yaw_deg()), flush=True)
            s = cmd_stream.CmdSample(ref[0], ref[1], ref[2], yaw_ned, ref[4],
                                     pacer.i_leg + 1,
                                     cmd_stream.TRAJECTORY_STATUS_COMPLETED if pacer.done
                                     else cmd_stream.TRAJECTORY_STATUS_READY)
            state["hold_yaw"] = yaw_ned               # latch：断流时保持这个航向，不要发 0.0
            state["_src"] = "super"
        # ★ WHTF-CURV-GOV (2026-11-28) ★ 曲率限速：让"参考点的前进速度"不超过 sqrt(a_lat_max / kappa)。
        #   为什么不是重定时：SUPER 每 100 ms 就从**实测状态**重新规划，轨迹起点永远是飞机当前位置，
        #   所以无法通过"延迟回放"把参考变慢（延迟点会落在新轨迹之外）；能实现同一速度上限的方式是
        #   限制**发布点的进给速率**：p_pub 每拍最多向 ref 前进 v_lim*dt，弯道里 ref 很快而 p_pub 被限速，
        #   飞机因此减速，SUPER 下一拍从（已经慢下来的）实测状态重规划。直道 v_lim=|v_ref|，不受影响。
        # ★ WHTF-REF-VSLEW：指令速度的 slew 限制（0 = 关）★
        #   位置保持规划器给的点（位置本来就有速率钳位），只把速度限制成飞机跟得上的变化率。
        if float(getattr(args, "ref_v_slew", 0.0) or 0.0) > 0.0 and state.get("n_ref", 0) > 0:
            # ★ BUGFIX 2026-11-27 (round 7) ★ `last_pub_wall` 从未被赋值：state.get(..., now) 恒取默认值
            #   now ⇒ `_dt_slew = 0` ⇒ `_a = 0` ⇒ 但 `_n > _a` 时仍按 0 缩放，速度被**冻在 v_slew**？
            #   实际后果是 slew 分支的行为不可预测（多数拍被钳到 0 变化后又被覆盖）。真正的“上一拍发布
            #   时刻”是 `last_pub_t`（on_timer 末尾赋值）。修好后 REF_V_SLEW 才真正限制速度方向跳变：
            #   交接处实测指令 |dv/dt| 曾达 4.5-16.9 m/s²（远超 3.0），这就是角点速度塌陷的机制。
            _dt_slew = max(1e-4, now - state["last_pub_t"]) if state.get("last_pub_t") is not None \
                else 1.0 / max(1.0, args.cmd_rate)
            _a = float(args.ref_v_slew) * _dt_slew
            _v = np.asarray(s.v, float)
            _vlast = state.get("v_slew")
            if _vlast is None:
                state["v_slew"] = _v.copy()
            else:
                _dv = _v - _vlast
                _n = float(np.linalg.norm(_dv))
                if _n > _a and _n > 1e-9:
                    _v = _vlast + _dv * (_a / _n)
                state["v_slew"] = _v.copy()
            s = cmd_stream.CmdSample(s.p, _v, s.a, s.yaw, s.yaw_dot, s.trajectory_id, s.trajectory_flag)
            state["vslew_n"] = int(state.get("vslew_n", 0)) + 1
            state["_v_after_slew"] = float(np.linalg.norm(np.asarray(s.v, float)[:2]))
        # ★ P0：两个参考源之间的钳位 ★
        #   SUPER 掉一拍再回来时，指令会在"最后指令点"与"前方 0.5 m"之间跳十几米。
        #   ego 臂为此有 EGO_REF_CLAMP_M=1.2（`run_mission.sh:373`），这里照做：单拍位移上限。
        #
        # ★★ 但单拍上限不是限速 ★★  MEASURED missionA-ms-03：垂直腿悬停得极好
        #   （truth/cmd 差 p50 0.027 m），然后参考从 (0,0) 一次跳到 (-3.06,-3.03)，
        #   飞机为追它压坡度、掉高度，31 s 时 U 从 1.94 → 0.94 → 32 s 触地 0.10 m，
        #   之后 SITL 模型彻底发散（真值到 273 m）。
        #   100 Hz 定时器下 1.2 m/拍 = **120 m/s 的目标滑移速率**，等于没限。
        #   所以真正的限幅必须是"速率 × dt"：6 m/s 的滑移上限把 4.3 m 抹到 0.7 s，
        #   压力落到姿态环能跟的范围内；而 4 m/s 的真实巡航参考只走 0.04 m/拍，
        #   远在 0.06 m 的限幅之内，不会被削。
        p_super_raw = np.asarray(s.p, dtype=float).copy()
        if args.ref_z_hold > 0 and not state.get("z_latch"):
            hw = here_w()
            if hw is not None and float(hw[2]) >= float(args.ref_z_latch_m):
                state["z_latch"] = True
                print("ZHOLD latched: estimated z %.2f m >= %.2f m -> reference z held at %.2f +- %.2f m"
                      % (float(hw[2]), float(args.ref_z_latch_m), float(args.ref_z_hold),
                         float(args.ref_z_tol)), flush=True)
        if state["last_pub"] is not None and (args.ref_max_speed_mps > 0 or args.ref_clamp_m > 0):
            prev_t = state.get("last_pub_t")
            dt = (now - prev_t) if prev_t is not None else 1.0 / max(1.0, args.cmd_rate)
            v_cap = float(args.ref_max_speed_mps)
            # ★ 发射段限速（--entry-max-speed-mps）★
            #   起飞后的第一条腿（pad -> c1 的对角线）是从**悬停**直接接到 4-5 m/s 的参考：飞机滞后
            #   0.3-0.5 s，于是开头 10-20 s 的 |cmd−truth| p90 是 0.71-0.92 m，而后面整趟只有
            #   0.55-0.60（实测 v3h-01，scripts/residual_segment.py）。W6 按"四等分"判据就是被这一段
            #   顶掉的（第一段 0.81，其余 0.56/0.51/0.58）。发射段本身没有速度指标，慢一点不损失什么。
            if float(getattr(args, "entry_max_speed_mps", 0.0)) > 0.0 and pacer.i_leg <= 1:
                v_cap = min(v_cap, float(args.entry_max_speed_mps))
            cap = v_cap * max(dt, 1e-3)
            if args.ref_clamp_m > 0:
                cap = min(cap, args.ref_clamp_m)
            d = s.p - state["last_pub"]
            n = float(np.linalg.norm(d))
            # ★★ 参考永不后退 ★★
            #   `PlanFromRest` 从**实际位姿**起规划（super_planner.cpp:409-410），而实际位姿落后指令点
            #   v*延迟（4 m/s × 0.2 s ≈ 0.8 m）。于是每次"轨迹走完 → 重新规划"，新轨迹的起点就在
            #   指令点**后面**约 0.8 m，参考整体往回跳一次；我的限幅器再把这一跳摊成 5 m/s 的倒退。
            #   这不是规划，这是重规划的毛刺：指令点倒退时飞机要么被拽回去要么彻底跟不上。
            #   实测 missionA-pp-01：W6（指令 vs 真值，去掉时间基后 p90）0.68/0.71/0.77/0.79 m，
            #   超出 0.60 的判据；按"到角点距离"和"参考速度"分桶都是均匀的（p50 0.31、p90 0.67）——
            #   说明它不是拐角问题也不是速度问题，而是这些 1 m 级的**倒跳**把 p90 抬起来的。
            #   所以：若新参考落在当前前进方向的后方，就保持不动，等新规划追上来。
            retract = 0.0
            if args.ref_no_retract and state.get("last_dir") is not None and n > 1e-6:
                retract = float(d @ state["last_dir"])      # <0 means the target is behind
                if retract < -0.05:
                    state["n_retract"] = state.get("n_retract", 0) + 1
                    state["_rdr_hit"] = True
                    if float(getattr(args, "ref_washout_tau", 0.0) or 0.0) > 0.0:
                        # WHTF-REF-WASHOUT (Phase 1, 2026-11-27): keep POSITION continuous instead of
                        # freezing/zeroing.  MEASURED phase99a: at every leg start the new SUPER plan
                        # starts from the MEASURED pose while the published reference is ahead by the
                        # tracking lag (~0.3-0.5 m); the old no-retract branch then froze position and
                        # zeroed velocity (clamp=0.00, final 0.02-0.36 while raw/slew/gov were 0.80).
                        # Washout keeps s.v = plan velocity, re-anchors a decaying offset so the
                        # published position stays continuous, and limits the offset rate.
                        _woff = state.get("wash_off")
                        _wnew = np.asarray(state["last_pub"], float)[:2] - np.asarray(s.p, float)[:2]
                        if _woff is None or float(np.linalg.norm(np.asarray(_woff, float)[:2])) < 0.05:
                            state["wash_off"] = np.array([_wnew[0], _wnew[1], 0.0], float)
                            state["wash_n"] = int(state.get("wash_n", 0)) + 1
                            if state["wash_n"] in (1, 10, 50, 200):
                                print("REF-WASHOUT #%d: re-anchor |off| %.3f m at leg start"
                                      % (state["wash_n"], float(np.linalg.norm(_wnew))), flush=True)
                        # s.p / s.v / s.a stay = plan; the offset is applied at publish time below.
                    else:
                        # without the washout the historical behaviour is freeze + zero velocity
                        s.p = state["last_pub"].copy()
                        s.v = np.zeros(3)
                        s.a = np.zeros(3)
                    d = np.zeros(3)
                    n = 0.0
            clamped = n > cap
            if clamped:
                s.p = state["last_pub"] + d / n * cap
                state["_clamp_hit"] = 1
            else:
                state["_clamp_hit"] = 0
            # ★ 竖直通道单独、更慢 ★
            #   垂直腿是一次 0.2 m → 2.0 m 的阶跃。水平追阶跃可以靠压坡度（有 g 的余量），
            #   竖直不能：油门顶上去就会冲过头。实测 mz-02/03 在 6 m/s 的三维限幅下仍然
            #   U 冲到 3.13 / 3.35 m（指令 2.0），把 supervisor 的 3.0 m 爬升门顶穿。
            #   1.5 m/s 把 1.8 m 摊到 1.2 s，落在 WP_SPD_UP 2.5 m/s 之内。
            if args.ref_max_speed_z_mps > 0:
                zcap = args.ref_max_speed_z_mps * max(dt, 1e-3)
                dz = float(s.p[2] - state["last_pub"][2])
                if abs(dz) > zcap:
                    s.p[2] = state["last_pub"][2] + float(np.sign(dz)) * zcap
                    clamped = True
            # ★★ 定高窗口（--ref-z-hold）★★
            #   平方航线是定高飞行，任务高度恒为 2.0 m；SUPER 的三维优化器在窄走廊里却会让 z 上下摆
            #   （实测 v2d-01：参考 z 0.50~3.50 m，真值 p95 偏高 +0.82 m，W3 差 0.02 m 不过，W6 也被
            #   这一维抬高）。这不是"改规划"，而是**任务本来就只有平面**：锁存后把参考 z 夹回任务高度。
            #   锁存条件是飞机已经爬到位（估计 z ≥ --ref-z-latch-m），所以垂直起飞段完全不受影响。
            if args.ref_z_hold > 0 and state.get("z_latch"):
                # `--ref-z-hold` 是**任务高度（W）**，而 s.p[2] 是 **L**（t_WL.z = +0.11557）。
                # 不减掉这个平移，窗口就整体高 11.6 cm，把飞机命令到 2.07-2.17 m（实测 cmd_z 上限
                # 正好是窗口上沿 2.16557）。第 88 轮审查 F3。
                zt = float(args.ref_z_hold) - float(calib.t_WL[2] if hasattr(calib, "t_WL") else 0.0)
                lo, hi = zt - float(args.ref_z_tol), zt + float(args.ref_z_tol)
                if float(s.p[2]) < lo or float(s.p[2]) > hi:
                    s.p[2] = min(max(float(s.p[2]), lo), hi)
                    clamped = True
                    state["z_hold_hits"] = state.get("z_hold_hits", 0) + 1
            # ★★ 被限幅的那一拍，速度前馈要不要改成"限幅后的真实滑移速率"？默认**不改** ★★
            #   理由是本轮实测出来的一个硬矛盾：
            #     · 限幅只动位置、不动速度时，指令自相矛盾（位置以 6 m/s 前进、速度前馈写 0），
            #       这确实是 missionA-pm-01 里看到的"落后 → 重新规划 → 再跳"的材料；
            #     · 但改成 (p_new − p_prev)/dt 之后，**参考速度会超过规划器自己的上限**：
            #       pv-01 用的是 max_vel 5.0 的配置，`setpoints.csv` 的参考峰值却是 6.00 m/s ——
            #       那一拍的速度前馈正是 REF_MAX_MPS=6.0 的滑移速率。规划从没要过 6 m/s，是我加的。
            #   而 W6 的残差是"滞后 × 速度"，参考峰值 4.96 的三次飞行残差 0.52~0.59（过线），
            #   峰值 6.00 的三次是 0.72~0.82（不过）。所以这个改写只该作为实验开关，
            #   默认保持 SUPER 自己的速度：`--ref-ff 1` 才改写。
            if clamped and args.ref_ff:
                v_eff = (s.p - state["last_pub"]) / max(dt, 1e-3)
                s.v = v_eff
                s.a = np.zeros(3)
        state["_v_after_clamp"] = float(np.linalg.norm(np.asarray(s.v, float)[:2]))
        # 记住**真的走出去的**方向：`--ref-no-retract` 用它判断"新参考是不是在后方"。
        # 只在实际前进了 >1 mm 时更新，所以悬停/冻结的那几拍不会把方向设成 0。
        prev_pub = state["last_pub"]
        # ★★ 参考调速器：把参考变成一条自洽、连续的轨迹（`--ref-gov-kp > 0` 才启用）★★
        #   位置限幅（上面的 cap）解决的是"参考别跳"，但它有个副作用：位置在以 5 m/s 滑动的那些拍里，
        #   速度前馈仍然是 SUPER 那条轨迹自己的值 —— 两者方向和大小都不一致。飞控在
        #   `BRIDGE_FIELDS=pos` 时忽略速度，这个矛盾是隐形的；一旦开了 `posvel`，飞控会把这个
        #   自相矛盾的速度喂进它的加速度受限参考模型（shape_pos_vel_accel_xy）。实测 qa-01：
        #   真值冲到 7.12 m/s（参考峰值只有 5.00）、高度到 3.58 m、路径 211 m —— 被推起来了。
        #   调速器改成：状态 p_ref，每拍
        #       v = clamp(v_super + kp*(p_super − p_ref), vmax)
        #       p_ref += v * dt
        #   位置和速度由同一个 v 产生，所以处处自洽、处处连续，速度天然有界。
        #   注意它**每拍都要跑**：第一版把它写进了 `if nadv > 1e-3`（只在有位移的那拍更新），
        #   那样静止的拍就不会收敛。
        adv = s.p - prev_pub if prev_pub is not None else np.zeros(3)
        nadv = float(np.linalg.norm(adv))
        if nadv > 1e-3:
            state["last_dir"] = adv / nadv
        # ★★ CUSP WATCH（第 89 轮）：参考路径在腿中**掉头**的那一下 ★★
        #   MEASURED `kx1-02-01` t=106.9 s（scripts/dip_zoom.py）：发布的参考从 1.32 m/s 平滑减到
        #   **0.000 m/s 并连续两拍位置完全冻结**，然后倒着走 8 cm、横着走 7 cm，再重新前进 1.2 m/s。
        #   `dip_context.py` 在四趟上量到 7–9 次/趟，全部在离角点 **4–5 m** 处、换轨迹后 4–6 s，
        #   所以它不是"角点交棒"也不是"超时闸丢计划"（patch 10 之后 `Replan over time` 已经是 0）。
        #   缺的那块证据是"这一刻 SUPER 的状态机在做什么"：`fsm_node` 的日志与薄层写**同一个文件**，
        #   行序就是真实顺序，所以这一行就是能把两边钉在一起的钉子——下一趟直接看它前后各 5 行。
        if prev_pub is not None and nadv > 2e-3:          # >0.2 m/s at 100 Hz
            d_prev = state.get("cusp_dprev")
            if d_prev is not None:
                nprev = float(np.linalg.norm(d_prev))
                if nprev > 2e-3:
                    cosang = float(np.dot(adv[:2], d_prev)) / (nadv * nprev)
                    if cosang < -0.2:                     # a >101 deg fold, not wire jitter
                        state["cusp_n"] = state.get("cusp_n", 0) + 1
                        # ★ t_wall = time.monotonic() 与 `setpoints.csv`/`wire.csv` 的 `t_wall` 是同一个时钟 ★
                        #   （同一个进程所在同一台机器），所以这一列可以**直接**和记录对表，
                        #   不需要像 §79.4 那样去猜 epoch↔sim 的映射。
                        print("CUSP #%d t_wall=%.3f: the reference folded %.0f deg in one tick "
                              "(step %.3f m after %.3f m; |v| %.2f m/s) at L(%.2f, %.2f) "
                              "leg %d/%d done=%s origin=%s"
                              % (state["cusp_n"], now,
                                 math.degrees(math.acos(max(-1.0, min(1.0, cosang)))),
                                 nadv, nprev, float(np.linalg.norm(s.v[:2])),
                                 float(s.p[0]), float(s.p[1]),
                                 pacer.i_leg + 1, len(corners_w), pacer.done,
                                 "hold" if (on_vertical_leg or ref is None
                                            or (now - state["ref_wall"]) > args.stale_s) else "super"),
                              flush=True)
            state["cusp_dprev"] = adv[:2].copy()
        _spn_pub = float(np.linalg.norm(np.asarray(s.v, float)[:2]))
        if _spn_pub > 0.2:
            state["pub_speed_nz"] = _spn_pub
        if not state.pop("_rdr_hit", False):
            state["rdr_t0"] = None
            state["gate_t0"] = None
        state["last_pub"] = s.p.copy()
        state["last_pub_t"] = now
        # WHTF-REF-WASHOUT (cont.): publish plan + decaying offset; offset rate capped.
        _wtau = float(getattr(args, "ref_washout_tau", 0.0) or 0.0)
        if _wtau > 0.0 and state.get("wash_off") is not None:
            _dtw = max(1e-3, now - float(state.get("last_pub_t", now - 1.0 / max(1.0, args.cmd_rate))))
            _woff = np.asarray(state["wash_off"], float).copy()
            _decay = np.exp(-_dtw / max(0.05, _wtau))
            _woff_new = _woff * _decay
            _doff = (_woff_new - _woff) / _dtw
            _dmax = max(1e-3, float(getattr(args, "ref_washout_vmax", 0.15) or 0.15))
            _dn = float(np.linalg.norm(_doff[:2]))
            if _dn > _dmax:
                _doff = _doff * (_dmax / _dn)
                _woff_new = _woff + _doff * _dtw
            s.p = np.asarray(s.p, float).copy()
            s.p[:2] = s.p[:2] + _woff_new[:2]
            s.v = np.asarray(s.v, float).copy()
            s.v[:2] = s.v[:2] + _doff[:2]
            state["wash_off"] = _woff_new
            state["wash_v"] = float(np.linalg.norm(_doff[:2]))
            if float(np.linalg.norm(_woff_new[:2])) < 1e-3:
                state["wash_off"] = None
        elif state.get("wash_off") is not None and float(getattr(args, "ref_washout_tau", 0.0) or 0.0) <= 0.0:
            state["wash_off"] = None
        # publish the planned (clamp/z-shaped) state directly (the old optional low-pass and
        # final-slew stages were removed with their switches: both were off in the accepted arm).
        p_pub = np.asarray(s.p, float).copy()
        v_pub = np.asarray(s.v, float).copy()
        a_pub = np.asarray(s.a, float).copy()

        state["pub_prev"] = (np.asarray(p_pub, float).copy(), np.asarray(v_pub, float).copy())
        try:
            state["pub_v"] = np.asarray(v_pub, float).copy()
        except Exception:                            # noqa: BLE001
            pass
        # ★★ PLAN-DEBUG (Phase 1, 2026-11-27): one line every 0.5 s of WALL time, so the offline loop /
        # low-speed census (sim time) can be aligned to what the thin layer was doing (leg, goal, distance,
        # published speed, reference age).  setpoints.csv has both t_wall and t_sim_us, so the wall->sim map
        # exists after the flight without instrumenting the plan box with the sim clock.
        if int(getattr(args, "plan_debug", 0)):
            _noww = time.monotonic()
            if _noww - float(state.get("plan_dbg_last", -1e9)) >= 0.5:
                state["plan_dbg_last"] = _noww
                try:
                    _p = here_w()
                    _leg = int(pacer.i_leg)
                    _tgt = corners_l[_leg] if _leg < len(corners_l) else None
                    # 2026-11-28 audit: _p is here_w() (W) but _tgt was corners_l (L, rotZ +90) -> the old
                    # "d" was meaningless.  Compute it in W; keep tgt printed in L for continuity with the
                    # other PLANDBG fields (goal/sent are L).
                    _tgt_w = corners_w[_leg] if _leg < len(corners_w) else None
                    _d = (float(np.linalg.norm(np.asarray(_p, float)[:2] - np.asarray(_tgt_w, float)[:2]))
                          if _p is not None and _tgt_w is not None else float("nan"))
                    _gi = int(state.get("goal_i", -1))
                    _sent = corners_l[_gi] if 0 <= _gi < len(corners_l) else None
                    _cmdv = float(np.linalg.norm(np.asarray(state.get("pub_v", np.zeros(3)), float)[:2])) if state.get("pub_v") is not None else -1.0
                    print("PLANDBG wall=%.3f leg=%d/%d tgt=(%.2f,%.2f) d=%.2f goal_i=%d sent=(%s) "
                          "cmd=%.2f ref_age=%.2f hold=%d retr=%d wash=%.2f" % (
                              _noww, _leg + 1, len(corners_l), float(_tgt[0]), float(_tgt[1]), _d, _gi,
                              "%.2f,%.2f" % (float(_sent[0]), float(_sent[1])) if _sent is not None else "nan",
                              _cmdv, (time.monotonic() - state["ref_wall"]) if state["ref_wall"] else -1.0,
                              int(state.get("is_hold", 0)), int(state.get("n_retract", 0)),
                              float(np.linalg.norm(np.asarray(state["wash_off"], float)[:2])) if state.get("wash_off") is not None else 0.0),
                      flush=True)
                except Exception as _e:  # noqa: BLE001
                    print("PLANDBG error:", _e, flush=True)
        # ★★ LEG-DEBUG (Phase 1, 2026-11-27): what happens in the first 1.2 s of a new leg? ★★
        if int(getattr(args, "leg_debug", 0)):
            _leg_now = pacer.i_leg + 1
            if state.get("leg_dbg_prev") != _leg_now:
                state["leg_dbg_prev"] = _leg_now
                state["leg_dbg_t0"] = now
                state["leg_dbg_n"] = 0
            _age = now - float(state.get("leg_dbg_t0", now))
            if _age <= 1.2:
                state["leg_dbg_n"] = int(state.get("leg_dbg_n", 0)) + 1
                if state["leg_dbg_n"] % 5 == 1:      # every 5th 100 Hz tick = 50 ms
                    _raw = 0.0
                    if state.get("ref") is not None:
                        try:
                            _raw = float(np.linalg.norm(np.asarray(state["ref"][1], float)[:2]))
                        except Exception:  # noqa: BLE001
                            pass
                    print("LEGDBG leg=%d age=%.2f raw=%.2f slew=%.2f clamp=%.2f gov=%.2f final=%.2f "
                          "dxyalong=%.3f un=%.2f hold=%d retr=%d" % (
                              _leg_now, _age, _raw,
                              float(state.get("_v_after_slew", -1.0)),
                              float(state.get("_v_after_clamp", -1.0)),
                              float(state.get("gov_un", -1.0)),
                              float(np.linalg.norm(np.asarray(v_pub, float)[:2])),
                              float(state.get("gov_dxy_along", -999.0)),
                              float(state.get("gov_un", -1.0)),
                              int(state.get("is_hold", 0)),
                              int(state.get("n_retract", 0))), flush=True)
                    if state.get("wash_off") is not None:
                        print("   LEGDBG wash |off|=%.3f vcorr=%.2f" % (
                            float(np.linalg.norm(np.asarray(state["wash_off"], float)[:2])),
                            float(state.get("wash_v", 0.0))), flush=True)
        # ★★ LOWSPEED PROVENANCE (round 18, temporary) ★★ which stage turns 0.8 m/s into 0.2?
        _vrp = float(np.linalg.norm(np.asarray(v_pub, float)[:2]))
        _now_ls = now
        if _vrp < 0.30 and not state.get("is_hold"):
            if _now_ls - float(state.get("ls_last", 0.0)) > 0.5:
                state["ls_last"] = _now_ls
                _refv = 0.0
                if state.get("ref") is not None:
                    try:
                        _refv = float(np.linalg.norm(np.asarray(state["ref"][1], float)[:2]))
                    except Exception:  # noqa: BLE001
                        _refv = -1.0
                _sv = float(np.linalg.norm(np.asarray(state.get("v_slew", np.zeros(3)), float)[:2]))
                _pre_lp = float(np.linalg.norm(np.asarray(s.v, float)[:2]))
                print("LOWSPEED raw=%.2f slew=%.2f pre_lp=%.2f final=%.2f age=%.2f hold=%d "
                      "retract=%d gate=%d clamped=%d src=%s vslew=%.2f clamp=%d vclamp=%.2f dxyalong=%.2f un=%.2f dlast=%.2f leg=%d"
                      % (_refv, _sv, _pre_lp, _vrp,
                         (now - state["ref_wall"]) if state["ref_wall"] else -1.0,
                         1 if state.get("is_hold") else 0,
                         int(state.get("n_retract", 0)), int(state.get("gate_n", 0)),
                         int(state.get("_clamped", 0)), str(state.get("_src", "?")),
                         float(state.get("_v_after_slew", -1.0)), int(state.get("_clamp_hit", 0)),
                         float(state.get("_v_after_clamp", -1.0)),
                         float(state.get("gov_dxy_along", -999.0)), float(state.get("gov_un", -999.0)),
                         float(np.linalg.norm(np.asarray(s.p, float)[:2] - np.asarray(state["last_pub"], float)[:2]))
                         if state.get("last_pub") is not None else -1.0,
                         pacer.i_leg + 1), flush=True)
        try:
            state["_clamped"] = 1 if clamped else 0
        except Exception:  # noqa: BLE001
            state["_clamped"] = int(state.get("_clamped", 0))
        m = CmdMsg()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = s.frame_id
        _zoff = float(getattr(args, "ref_z_offset_m", 0.0) or 0.0)
        m.position.x, m.position.y = float(p_pub[0]), float(p_pub[1])
        m.position.z = float(p_pub[2]) + _zoff          # WHTF-Z-DATUM: altitude datum compensation
        m.velocity.x, m.velocity.y, m.velocity.z = (float(v_pub[0]), float(v_pub[1]), float(v_pub[2]))
        m.acceleration.x, m.acceleration.y, m.acceleration.z = (float(a_pub[0]), float(a_pub[1]),
                                                                float(a_pub[2]))
        m.yaw, m.yaw_dot = float(s.yaw), float(s.yaw_dot)
        m.kx = [float(v) for v in cmd_stream.KX]
        m.kv = [float(v) for v in cmd_stream.KV]
        m.trajectory_id = int(s.trajectory_id)
        m.trajectory_flag = int(s.trajectory_flag)
        cmd_pub.publish(m)

    if float(getattr(args, "ref_z_offset_m", 0.0) or 0.0) != 0.0:
        print("CMD Z DATUM: publishing z + %+0.4f m (compensates the measured EKF altitude datum; the "
              "mission z stays the planning frame's z)" % float(args.ref_z_offset_m), flush=True)
    timer = node.create_timer(1.0 / max(1.0, args.cmd_rate), on_timer)

    def on_status():
        print("[status] odom %d (%.0f Hz-ish), SUPER ref %d (age %.2f s), leg %d/%d, %s, done=%s"
              % (state["n"], 0.0, state["n_ref"],
                 (time.monotonic() - state["ref_wall"]) if state["ref_wall"] else -1.0,
                 pacer.i_leg + 1, len(corners_w),
                 "dwelling" if pacer.dwelling else "flying", pacer.done), flush=True)

    node.create_timer(args.log_period_s, on_status)

    # ---- fsm_node（SUPER 本体）----
    child = None
    if not args.no_super:
        # ★ P0：先确认配置真的存在 ★
        #   `Config(ROOT_DIR+"config/"+name)` 遇到缺文件会抛 YAML::BadFile 直接 abort，
        #   而进程死了没人看 → 飞机在**零规划器**下飞完 3 圈，日志里只有一行 "starting: ..."。
        cfgp = os.path.join(args.super_config_dir, args.super_config)
        if not os.path.isfile(cfgp):
            have = sorted(f for f in os.listdir(args.super_config_dir) if f.endswith(".yaml")) \
                if os.path.isdir(args.super_config_dir) else []
            print("CANNOT START: SUPER 配置不存在 %s\n  可用：%s" % (cfgp, ", ".join(have)),
                  flush=True)
            return 2
        cmd = ["ros2", "run", "super_planner", "fsm_node", "--ros-args",
               "-p", "config_name:=%s" % args.super_config]
        print("starting: %s  (config=%s)" % (" ".join(cmd), cfgp), flush=True)
        # start_new_session：ros2 run 是 Popen 包装、不 exec（ros2run/api/__init__.py:64），
        # 直接 terminate 只杀掉 wrapper，fsm_node 会变孤儿继续发 /planning/pos_cmd。
        child = subprocess.Popen(cmd, start_new_session=True)

    def _bye():
        # killpg：子进程是 start_new_session=True 起的独立进程组，terminate 只杀 wrapper。
        if child is not None and child.poll() is None:
            try:
                import os as _os
                _os.killpg(_os.getpgid(child.pid), signal.SIGTERM)
            except Exception:                            # noqa: BLE001
                try:
                    child.terminate()
                except Exception:                        # noqa: BLE001
                    pass

    # ★ 信号处理里只置标志，收尾放在 spin 循环之后 ★
    #   在 handler 里 destroy_node()/shutdown() 会和 executor 的 waitset 抢生命周期，
    #   实测抛 `InvalidHandle: cannot use Destroyable because destruction was requested`。
    stop = {"flag": False, "rc": 0}

    def _sig(_s, _f):
        stop["flag"] = True

    signal.signal(signal.SIGTERM, _sig)
    signal.signal(signal.SIGINT, _sig)

    # 单线程执行器：所有回调都是非阻塞的短活（存一个位姿 / 存一个参考），多线程只带来
    # 自旋和 GIL 争用的开销。这台机器上 CPU 要留给雷达仿真，所以按最省的方式跑。
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        while rclpy.ok() and not stop["flag"]:
            # 5 ms：100 Hz 的出口 timer 需要被及时 spin，0.1 s 会把实测频率压到 ~66 Hz（实测）
            ex.spin_once(timeout_sec=0.005)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        _bye()
        try:
            node.destroy_node()
        except Exception:                                # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:                                # noqa: BLE001
            pass
    # 退出码由上面的 FATAL 分支决定：3 = fsm_node 死了，4 = 参考断流超过 --stale-fail-s
    return int(stop.get("rc", 0))


if __name__ == "__main__":
    sys.exit(main())
