# 两种地图的交付状态（2026-12-02）

本文件是"两张地图"的交付记录：①主图 `sim/worlds/forest_hex12.yaml`（冻结 SPEC，不许改）；②大直道测试图
`sim/worlds/corridor5x50.yaml`（诊断图，可改）。复核命令：
```
python3 scripts/check_map_delivery.py --world sim/worlds/forest_hex12.yaml --closed   # 主图
python3 scripts/check_map_delivery.py --world sim/worlds/corridor5x50.yaml           # 走廊
```

## 1) 主图 forest_hex12.yaml（冻结）
- 生成规则：`v2.mode=random-nolane-wp-cell-keepout`，seed 20240521，pitch 1.0 m，24 列，hex_radius 10 m，
  522 根柱（0.2 m 方柱 z<2.1 / 圆柱 z>2.1、随机 yaw），航点 3×3 keepout，laps 声明 3 圈×6 角点。
- 几何：arena x/y ±14，ceiling 4.5，spawn/pad (0,0)，mission 6 角点 ×3 圈；飞行高度 2.0 m。
- **交付状态：几何/净空/可通行检查 PASS**（BFS 通行、无柱重叠、无 keepout 侵入）。
- 飞行证据（2 m/s PVA 交付对，H6 有效）：`pva25-01/02`、`pva16-01/02`：15 行验收全过、W4 CLEAR、
  truth-plan p90 0.24–0.30、trk p90 0.20–0.22、loc p90 0.09–0.12。
  全套图：sheet-pva25a/b.png、sheet-pva16a/b.png。
- 已知残差：Q2（robot_r=0.10 保守机身）−0.015…−0.073 m；2 m/s 下贴柱余量小、run-to-run 波动 ±0.05–0.1 m
  （最近一次复验 hexdel 失败 W4 触柱 −0.054/−0.085，说明交付对仍属"边缘通过"，需要 MPPI/姿态级控制收尾）。
- 冻结指纹与 `scripts/check_frozen.py` 保持 PASS（未改）。

## 2) 走廊图 corridor5x50.yaml（rev6，诊断）
- 几何：x∈[−2.5,2.5]（宽 5 m）、y∈[0,50]（长 50 m），四周墙 x=±2.5、y=−1..51，floor 0/ceiling 4.5；
  pad=(0,0)（**SITL 实际从世界原点起飞，world.spawn 不被采用**），mission 6 个直线角点：
  (0,2)(0,12)(0,22)(0,32)(0,42)(0,48)（同一条直线，为适配 SUPER 局部地图/A* 网格而离散；几何路线仍是直线）。
- 柱子：72 根，1 m 单元内**随机柱心**、随机 yaw、0.2 m 方柱、航点 0.60 m 环内留空、柱间最小间隙 0.29 m；
  `v2.seed=20261202`，keep_frac 0.62（稀化，保证 5 m 走廊在 0.2 m 膨胀 + 0.18 m 机体下可通行）。
- **交付状态：几何/净空/可通行检查 PASS**（BFS 通行、keepout 无侵入、柱间无重叠）。
- 已飞证据（2 m/s PVA，H6 有效）：corr6/corr15：飞到 y≈29–34.5 m、巡航 p90 1.42–2.06 m/s、
  **W4 CLEAR +0.13…+1.36 m**（远好于 hex 的 ±0.1 m，说明"直线避障更容易"成立）、过冲事件 3–12 次峰值≤2.4 m/s。
  全套图：sheet-c6a/b.png、sheet-c15.png、sheet-corra/b.png。
- **2026-12-02 10:00 里程碑：走廊已能完整飞完！**（corrA 对，H6 有效）
  - `corrA-01-01`：真值到 **y=48.6 m（终点）**、7/7 航点按序到位（W1/W1b PASS）、W2 PASS、
    W3 PASS、W5/W6 PASS；**唯一失败行 W4 = −0.011 m**（0.04% 采样轻微擦碰）；
  - `corrA-02-02`：真值到 **y=49.5 m**、7/7 航点按序到位、W2/W4 PASS（**W4 CLEAR +0.147 m**）、W5/W6 PASS；
    **唯一失败行 W3**（高度偏差 p50 −0.335 m，门 0.30 m）；
  - 巡航 p90 **2.12 / 2.14 m/s**（目标 ≥1.90）；W4 余量比 hex 大一个量级。
  - 全套图：`sheet-ca1.png`、`sheet-ca2.png`。
- 用到的修复：A* 预算配置、rolling 最后一段、leg-timeout 语义、`map_sliding` 局部地图、6 个共线角点、
  稀化随机柱；两台 map 的交付检查脚本 `scripts/check_map_delivery.py` 均 PASS。
- 已修/已定位的框架问题：
  ①SITL 原点（pad 改 (0,0)）；②rolling 目标最后一段缺失（已补丁）；③leg timeout 被当 tour complete
  （已改为 retry 后 FAIL，不再静默完成）；④A* 搜索预算 0.1 s 硬编码（已改成 `super_planner/astar_time_limit`
  配置并通过静态门禁）；⑤局部地图 `map_sliding` 对走廊的诊断配置已尝试（enable true），仍受 LIO/地图清理影响。

## 3) 交付判定
- 两张地图的**文件级交付**（几何、生成规则、种子、keepout、可通行、复核脚本、全套图）**已完成**；
- 主图：2 m/s PVA 已有两对全过验收的交付飞行（pva16/pva25），但复验波动 → 属"边缘交付"；
- 走廊图：地图本身交付完成（BFS PASS、W4 大余量、2 m/s 巡航），但"从一头飞到另一头"尚未闭环
  （y≈35 m 后 ROG-Map/LIO 问题），列为下一轮目标。
