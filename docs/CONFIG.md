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
| `SORTIES` | 1 | `make fly` 的架次数，`make demo` 跑两趟 |
| `WORLD_NAME` | `forest_hex20_dense.yaml` | 通过 `make fly WORLD=...` 选择世界 |
| `TOUR` / `LAPS` | `world` / 1 | 使用世界文件里的航点和圈数 |
| `SUPER_CONFIG` | `super_planner_sitl_2ms.yaml` | 当前规划器配置 |
| `EXTRA_PARMS` | `guided_limits_pva_2ms_pos22.parm` | GUIDED 位置、速度、加速度控制配置 |
| `CORNER_SPEED` | 0.45 m/s | 换算为航点处的期望速度，60° 转向请求 0.90 m/s，直行最多请求巡航速度的 80% |
| `HOLD_S` / `FIRST_HOLD_S` | 0 / 0 s | 航点和起飞点驻留时间 |
| `ARRIVE_M` / `FINAL_ARRIVE_M` | 0.36 / 0.38 m | 通常到达与末点的三维距离门限。请求非零水平速度的中间航点须实际穿过垂直于期望速度的航点平面。 |
| `PASS_BY_M` / `PASS_BY_LONG_M` | 0.34 / 0.55 m | 正向穿越航点平面的误差上限和相邻定位样本的纵向门限 |
| `SETTLE_S` / `SETTLE_SPEED` | 0.6 s / 0.30 m/s | 对采用稳定判据的航段，进入距离门限且速度合格即可到达；非严格稳定判据还可在门限内等到超时。水平过点直接推进。 |
| `SITL_MODEL` | `x:$SIM_ROOT/models/quad_1630g_250mm.json` | 仿真 X 型机体，1.63 kg / 250 mm。旧机体可显式传入 `x:$SIM_ROOT/models/quad_1kg_250mm.json`。 |
| `DRY_RUN=1` | — | 只打印将使用的配置，不飞 |

## 3. 历史交付配方（2 m/s PVA）

```bash
TAG_PREFIX=xx PVA=1 SORTIES=2 \
SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml \
CORNER_SPEED=0.45 REF_MAX_MPS=2.0 \
PVA_PARMS=$PWD/fcu_interface/params/guided_limits_pva_2ms_j60.parm \
CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh
```

当前入口为 `make fly`，使用上表的配置。

## 4. 规划器配置（`hku_super/super_planner/config/`，运行时也复制在 `hku_super/config/`）

| 配置 | 用途 |
|---|---|
| `super_planner_sitl_2ms.yaml` | 当前 `make fly` 默认。航点给定的巡航高度由水平 A* 和 MINCO 保持。粗栅格边长为 0.10 m，沿六个轴向膨胀 1 格。CIRI 与候选轨迹用 0.25 m 机体半径复验。 |
| `super_planner_hex_hs_cache_c30b.yaml` | 六边形主图的框架基线（inflation 3、robot_r 0.18、replan 10 Hz、HANDOVER defer） |
| `super_planner_hex_hs_cache_c30b_tv200m.yaml` | 历史 2 m/s PVA 对照，max_vel 2.0 / acc 5 / jerk 5、perception_slow_vel 0.5、guide cache off |
| `super_planner_hex_hs_cache_c30b_tv150m.yaml` | 1.5 m/s 变体（同结构） |
| `super_planner_hex_hs_cache_c30b_corr.yaml` | 走廊**诊断**配置（sliding map、inflation 2、`astar_time_limit 0.3`）——非交付 |
| `super_planner_hex_hs_cache.yaml` | 1.35 m/s 历史基线 |

### 当前 2 m/s 配置的安全与净空

| 作用位置 | 参数和生效值 | 含义 |
|---|---|---|
| 点云 | `lio.output.dense=true`、`pub_step=1`、`point_filt_num=1` | 每帧有效的密集世界系回波供 ROG 射线更新。LIO 配准使用每个 0.20 m 体素中最靠近中心的实测点。 |
| 射线原点 | `ray_origin_odom_topic=/lio/odom`、`odom_topic=/lio/robo/odom` | 一帧射线共享扫末的雷达位置，按点云时间戳精确配对。该仿真中雷达与内置 IMU 的原点重合。滚动地图及规划使用机体中心。 |
| 占据概率 | `p_hit=.90`、`p_miss=.48`、`p_occ=.85`、`p_free=.499`、`p_min=.12`、`p_max=.98` | 命中和穿越分别增加和减少对数几率。阈值决定占据、自由、未知，限幅控制旧证据能累积多少。 |
| 几何与观测距离 | `resolution=.05`、`ray_range=[.50,100]` m、`map_size=[24,24,6]` m、滑动门限 2.5 m | 在滚动细栅格内更新射线。实际可用距离还受仿真回波和 LIO 过滤限制。 |
| 水平 A* | `inflation_resolution=.10` m、`inflation_step=1`、`one_step_diagonals=false`、`unk_inflation_en=false`、`frontend_in_known_free=false` | 占据粗格标记自身和六个轴向邻格，受标记邻格的中心最远相距 0.10 m，允许搜索未知空间。水平搜索边和直连捷径还按连续线段到细格障碍中心的距离复验 0.25 m 半径。 |
| 走廊 CIRI | `robot_r=.25` m、`corridor_bound_dis=.56` m、`corridor_line_max_length=1` m、`iris_iter_num=2` | 机体半径、种子线段周围的搜索界、一般种子线段最大长度和走廊迭代次数。定高时在任务高度截面计算走廊交叠，MINCO 将交叠点依次投影到引导线段，按段内位置插值起始时间。 |
| 高度 | `virtual_ground_height=.65`、`virtual_ceil_height=3.15` m | 规划坐标系 L 的虚拟地板、天花板设置。ROG 按栅格对齐并留出膨胀余量，各查询接口还有不同的边缘处理。 |
| 速度与时序 | `max_vel=2` m/s、`max_acc=5` m/s²、`max_jerk=5` m/s³、`planning_horizon=12` m、重规划 10 Hz、拼接前视 0.15 s、规划预算 0.12 s | 前三者是规划运动边界，后三类参数限制可见路径长度和重规划时序。 |
| 感知限速 | `perception_unknown_ratio=.80`、`perception_slow_vel=.90` m/s | 制动视距内未知采样严格超过 80% 时限速；另一项判据检查路线左右各 0.05 m 处的粗膨胀格是否占据。 |
| 候选轨迹与制动 | `traj_clearance_check_mode=2`、`traj_clearance_dt=.05` s、`stop_at_trajectory_end=true`、`backup_traj_en=false` | 提交前用轨迹样本的连续坐标作球心，检查距离小于 0.25 m 的细格中心是否占据或越界。实际采样间隔至多 0.025 s。通过目标后的制动段使用同一复验。 |
| 独立真值评分 | 0.225 m 球形包络 | 在仿真障碍物几何上扣除旋翼包络，检查从起飞到落地的全程净空。接触样本数指采样数。 |

## 5. 飞控参数（`fcu_interface/params/`）

| 参数文件 | 用途 |
|---|---|
| `guided_limits_pva_2ms_pos22.parm` | 当前 `make fly` 的 GUIDED PVA 参数。位置 P 为 2.2，水平速度环 P/I/D 为 4.2/0.9/0.12，`PSC_NE_VEL_FF=0.245` s⁻¹ 按目标速度补偿无风模拟器的水平阻力。`ATC_INPUT_TC=0.035` s 控制倾角输入响应。 |
| `guided_limits_pva_2ms_j60.parm` | 位置环 P 为 `3.0`、速度环 P/D 为 `4.5/0.35` 的对照 |
| `guided_limits_pva_2ms.parm` | 同族默认版本 |
| `guided_limits_pva_2ms_pos15/18/26.parm` | 过冲调研用的参数变体 |

该 SITL 配置让 MAVLink ODOMETRY 携带 LIO 的采样时间。SERIAL0 使用 TCP，名义速率设为 10 Mbit/s，以便飞控估算报文的接收时刻。高频传播里程计使用 `VISO_DELAY_MS=0`、位置噪声 0.06 m 和速度噪声 0.11 m/s。用 `scripts/extnav_timing.py` 可以对照飞控记录的测量时刻与输入时戳，用 `scripts/attitude_response.py` 可以从倾角目标和 SITL 真值速度复算响应延迟。

2 m/s 档正常规划的加加速度上限为 5 m/s³。新观测截断当前路径时，SUPER 从交接点的 P/V/A 重搜；需要停车时优先沿已验证的曲线减速，并重新检查完整机体净空。如果余下距离只能紧急制动，允许使用 `emergency_max_jerk=30` m/s³，与该 SITL 配置的 `WP_JERK` 一致。

有障碍靠近直连段时，水平 A* 按现有占据格的距离为可通行边增加代价。固定高度走廊保留引导路径的绕弯，MINCO 的 `corridor_center_weight=45` 让轨迹在原走廊内偏向中间，原碰撞半径和可行域继续用于验证。

默认的 SITL 构建在原生 GUIDED PVA 中，用连续加速度样本计算有界前馈。`SUPER_SITL_TILT_LEAD_S=0.060` s 补偿倾角目标的响应延迟。EKF 输出预测器的 `EK3_TAU_OUTPUT=10` 厘秒缩短飞控位置和速度对新观测的响应时间。
| `guided_limits_bench5_vert_agile.parm` | 1.35 m/s 基线参数 |
| `apm_lio_only.parm` / `ekf_trust_lio*.parm` | EKF 外部导航源设置（LIO 作为唯一状态源） |

1.63 kg 仿真机体以原有 250 mm 机体的桨盘面积和推重比为基准。参考悬停电流由 6.00 A 按质量比的 3/2 次方换算为 12.49 A，转动惯量依据相同质量分布等比缩放。ArduPilot SITL 在标称电压和空气密度下按 (mg/0.39) 标定静态最大推力，约 41.0 N。飞控的 `MOT_THST_HOVER=0.39` 是线性化推力初值。按当前推力曲线换算，理想悬停约为 1591 µs 的电机输出。每趟均保存实际模型用于复核。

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
