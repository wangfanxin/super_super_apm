# 配置速查（环境变量 / 世界 / 规划器 / 飞控参数）

本仓库所有可调项都通过**环境变量**或**文件**暴露，不需要改代码。部署/复现只需要关注本文列出的部分；
完整实验参数在 `docs/internal/` 的历史记录里。

## 1. 路径与环境（`setup/env.sh`）

唯一路径来源，所有脚本自动 source；用环境变量覆盖即可：

| 变量 | 默认 | 说明 |
|---|---|---|
| `DSH_ROOT` | 仓库根 | 工程根，一般不用改 |
| `ARDUPILOT_ROOT` | `.build/ardupilot` | SITL 源码/构建目录 |
| `WS_SUPER` / `LIO_WS` | `.build/ws_super` / `.build/lio_ws` | 两个 colcon 工作区 |
| `LIO_LOGS` | `.runs` | 录制输出目录（每趟一个 `missionA-*`） |
| `CALIB_FILE` | `calib/calib.json` | LIO→世界标定（规划盒/桥必须共用） |
| `MID360_PATTERN` | `sim/pattern/mid360_pattern.csv` | 雷达扫描模式文件（本仓库自带） |

机器本地覆盖写入 `setup/runtime.env`（不提交）。

## 2. 飞行会话（`scripts/arms/run_session.sh`）

标准入口：`TAG_PREFIX=xx bash scripts/arms/run_session.sh`，常用变量：

| 变量 | 默认 | 说明 |
|---|---|---|
| `TAG_PREFIX` | — | 会话 tag；产物 `missionA-<tag>-NN-AA` |
| `SORTIES` | 2 | 一次会话飞几趟（交付协议固定 2） |
| `WORLD_NAME` | `forest_hex12.yaml` | 世界文件（见 [WORLDS.md](WORLDS.md)） |
| `TOUR` / `LAPS` | `square` / 1 | `world` = 用世界文件里的航点；`LAPS` 套数 |
| `SUPER_CONFIG` | `super_planner_hex_hs_cache_c30b.yaml` | 规划器配置（见 §4） |
| `PVA` / `PVA_PARMS` | 0 / — | `PVA=1` 启用 Pos+Vel+Accel 参考；`PVA_PARMS` 指定飞控参数 |
| `EXTRA_PARMS` | `guided_limits_bench5_vert_agile.parm` | 非 PVA 模式的飞控参数 |
| `CORNER_SPEED` | 0.45 | 角点参考速度 m/s（2 m/s 交付用 0.45） |
| `REF_MAX_MPS` | 1.35 | 参考限速（2 m/s 交付必须显式设 2.0） |
| `CLR_GOV_MARGIN` / `CLR_GOV_LOOK_M` | 0 / 0.40 | 净空调速：按前方净空压参考速度（交付用 0.45 / 0.8） |
| `BRIDGE_ARGS` | `--ff-acc-max 6.0 --ff-vel-max 1.35 --ff-acc-slew 130` | 桥的额外参数（PVA 时含 `--fields posvelacc`） |
| `GEOFENCE_M` | 13 | 地理围栏半径 m（长走廊测试要放大） |
| `TARGET_MODE` 等 | `corner` | 仅走廊诊断用（rolling carrot），六边形臂保持默认、**不要设置** |
| `WARMUP` | 0 | 不做预热（硬性约定） |
| `DRY_RUN=1` | — | 只打印将使用的配置，不飞 |

## 3. 交付配方（2 m/s PVA）

```bash
TAG_PREFIX=xx PVA=1 SORTIES=2 \
SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml \
CORNER_SPEED=0.45 REF_MAX_MPS=2.0 \
PVA_PARMS=$PWD/fcu_interface/params/guided_limits_pva_2ms_j60.parm \
CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh
```

（等价入口：`make demo`。）

## 4. 规划器配置（`hku_super/super_planner/config/`，运行时也复制在 `hku_super/config/`）

| 配置 | 用途 |
|---|---|
| `super_planner_hex_hs_cache_c30b.yaml` | 六边形主图的框架基线（inflation 3、robot_r 0.18、replan 10 Hz、HANDOVER defer） |
| `super_planner_hex_hs_cache_c30b_tv200m.yaml` | **2 m/s PVA 交付配置**：max_vel 2.0 / acc 5 / jerk 5、perception_slow_vel 0.5、guide cache off |
| `super_planner_hex_hs_cache_c30b_tv150m.yaml` | 1.5 m/s 变体（同结构） |
| `super_planner_hex_hs_cache_c30b_corr.yaml` | 走廊**诊断**配置（sliding map、inflation 2、`astar_time_limit 0.3`）——非交付 |
| `super_planner_hex_hs_cache.yaml` | 1.35 m/s 历史基线 |

关键字段：`max_vel / max_acc / max_jerk`、`perception_slow_vel`、`guide_cache_en`、`inflation_step`、
`robot_r`、`map_size / fix_map_origin / map_sliding`、`planning_horizon`、
`super_planner/astar_time_limit`、`replan_rate / replan_time_limit`。

## 5. 飞控参数（`fcu_interface/params/`）

| 参数文件 | 用途 |
|---|---|
| `guided_limits_pva_2ms_j60.parm` | **2 m/s PVA 交付参数**：WPNAV_SPEED 200 / ACCEL 500 / JERK 20 / PSC_NE_JERK 60 等 |
| `guided_limits_pva_2ms.parm` | 同族默认版本 |
| `guided_limits_pva_2ms_pos15/18/22/26.parm` | 过冲调研用的位置增益变体（**非交付**，会牺牲航点精度） |
| `guided_limits_bench5_vert_agile.parm` | 1.35 m/s 基线参数 |
| `apm_lio_only.parm` / `ekf_trust_lio*.parm` | EKF 外部导航源设置（LIO 作为唯一状态源） |

## 6. 验收阈值（判据细节以 [ACCEPTANCE.md](ACCEPTANCE.md) 为准）

| 指标 | 阈值（2 m/s 交付目标） |
|---|---|
| H6（LiDAR 实时性） | 该趟作废条件；每趟必须 PASS |
| W4 真值-柱面最小距离 | **> 0（CLEAR）**；Q2 保守机身半径 ≥ −0.02（参考行） |
| truth-plan p90 | ≤ 0.30 m |
| trk p90（控制跟踪误差） | ≤ 0.25 m |
| loc p90（真值-EKF） | ≤ 0.12 m |
| F1 dv 违规 | 0 |
| rest2rest | 0 |
| nav age p99 | ≤ 50 ms |
| W2 巡航速度 | p90 ≥ 1.40 m/s（2 m/s 目标 ≥1.90） |

## 7. 世界与地图

- 主图：`sim/worlds/forest_hex12.yaml`（冻结，禁止修改）。
- 诊断图：`sim/worlds/corridor5x50.yaml`、`bench_*.yaml` 等。
- 世界 YAML 格式与冻结规则见 [WORLDS.md](WORLDS.md)。
