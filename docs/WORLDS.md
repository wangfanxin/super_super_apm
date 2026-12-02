# 地图（世界文件）目录与格式

本仓库的地图都是 YAML（`sim/worlds/*.yaml`），由 `sim/src/lidar_imu.py` 做 LiDAR 射线仿真，
`sim/src/raycast.py` 提供几何；同一文件同时定义飞机起点、停机坪、墙体、柱子与任务航点。

## 1. 地图一览

| 世界 | 用途 | 状态 |
|---|---|---|
| **`forest_hex12.yaml`** | **主图/交付地图**：半径 10 m 六边形、6 角点 × 3 圈、522 根柱子（1 m 柱距、0.2 m 方柱）、飞行高度 2.0 m | **冻结 SPEC，禁止修改**（`scripts/check_frozen.py`） |
| `corridor5x50.yaml` | 5 m×50 m 直线走廊诊断图（随机柱、6 个共线角点、四周墙） | 诊断用；交付版本不使用。当前能完整飞完但**不是交付物** |
| `bench_open.yaml` | 空旷台架（能力标定） | 诊断 |
| `bench_low.yaml` / `bench_ring.yaml` | 低空/环形台架 | 诊断 |
| `forest6x4.yaml` 等 | 小规模/历史测试图 | 历史 |

**交付只认主图 `forest_hex12.yaml` 的成绩**；诊断图的数字必须标注"诊断"，不得与交付指标混用。

## 2. 世界 YAML 结构（最小可飞字段）

```yaml
spawn:   {x: 0.0, y: 0.0, z: 0.205, yaw_deg: 0.0}     # 飞机初始位姿（SITL 实际上从世界原点起飞）
pad:     {x: 0.0, y: 0.0, radius: 0.35, height: 0.205} # 停机坪（起飞/降落基准）
arena:                                                # 场地边界：LiDAR 会打到墙/地板/天花板
  floor_z: 0.0
  ceiling_z: 4.5
  walls: {x: [-14.0, 14.0], y: [-14.0, 14.0]}          # 轴对齐墙（长走廊/窄场地靠它给 LIO 特征）
sensor:  {...}                                        # 雷达安装/量程/噪声（主图 10 Hz、40 m、2 cm）
imu:     {...}                                        # IMU 频率/噪声
mission:
  takeoff_alt: 2.0
  hold_s: 3.0
  laps: 3                                             # 声明圈数（飞行臂可截断）
  corners: [[10,0,2.0], [5,8.66,2.0], ...]            # 航点（W 系）；主图 6 角点 × 圈
pillar_geometry: {type: box_below_cylinder_above, box_half_side_m: 0.1, cylinder_radius_m: 0.1, z_split: 2.1}
pillars:
  - {x: -11.2237, y: -11.4512, r: 0.1, z0: 0.0, z1: 4.2, yaw_deg: 2.1}
  # ...
v2: {...}                                             # 生成器元数据（种子/网格/keepout），供复核
```

要点：
- 柱子统一用 `r`（半边长/半径，主图 0.1 m）；`z_split` 以下按方柱、以上按圆柱（SPEC S2）。
- `mission.corners` 的 z 在飞行时会被 `--alt` 覆盖；`laps` 声明总圈数，飞行臂按 `LAPS` 截断。
- 墙/地板/天花板都会进 LiDAR 点云（保证 LIO 有特征，走廊图即为此设计）。
- `spawn` 只用于记录；**SITL 飞机实际从世界原点起飞**，所以画图时 pad 应放在原点附近。

## 3. 冻结规则（主图）

- `scripts/check_frozen.py` 校验：6 个角点坐标（半径 10.000 m）、柱子数量/几何、地图 SHA-256、
  生成器参数指纹。任何一项不匹配都拒绝起飞。
- 修改主图 = 先得到 owner 同意 + 在文档写清原句/新句 + 更新 `check_frozen.py` 的指纹 + 重刷所有验收数字。
- 不要为了让某趟通过而改地图；这是本仓库最重要的一条纪律。

## 4. 新增一张地图（诊断用）

1. 用 `scripts/build_world.py` 或 `scripts/make_world_corridor.py` 生成（参考其 v2 元数据与柱心随机规则）；
2. 确保 `scripts/check_frozen.py` 不会误把它当主图（它只认 `forest_hex12.yaml`）；
3. 飞行时显式 `WORLD_NAME=<file>.yaml`（并在报告里标注"诊断"）；
4. 交付指标仍只在主图上评估。

## 5. 主图生成参数（复核用）

主图 `v2` 元数据（冻结）：`mode=random-nolane-wp-cell-keepout`、`seed=20240521`、`pitch=1.0`、
`cols=24`、`pad_clear=0.35`、`overlap_m=0.02`、`hex_radius_m=10.0`、`laps=3`、航点单元留空 +
航点邻域 keepout；几何：522 根柱、半径 10 m、柱距 1 m、0.2 m 方柱。
生成器参考：`scripts/make_world_v2_hex.py`（本仓库历史生成器）。
