# super_super_apm — 密集森林自主巡线（SUPER + Super-LIO + ArduPilot SITL）

一个**可直接部署复现**的无人机自主飞行全栈工程：在 1 m 柱距、10 m 半径的六边形"森林"里沿航点自主飞行，
由 **SUPER** 做轨迹规划、**Super-LIO** 提供定位、**ArduPilot SITL** 执行（GUIDED Pos+Vel+Accel），
**本仓库自带的验收/出图工具**把每一趟飞行的每个数字从录制数据里重新算出来。

- 纯 SITL 仿真，不飞真机；一套命令从零部署到飞完并出图。
- 图纸与参数全部在仓库内，**没有隐藏的外部依赖**（ArduPilot 源码按 `PINS.env` 的 commit 由脚本拉取）。
- 三张回归图共用滚动地图和 2 m/s PVA 规划配置。薄层派发航点并转发 SUPER 的 PVA，ArduPilot GUIDED 负责闭环跟踪。

## WSL 建置和回归

使用 Ubuntu 22.04 / ROS 2 Humble 或 Ubuntu 24.04 / ROS 2 Jazzy。装好 ROS 2 的 PCL 包、`libpcl-dev`、`libyaml-cpp-dev`、`libgoogle-glog-dev`、`libgflags-dev`、`libdw-dev` 和 `requirements.txt` 后，在仓库根目录运行：

```bash
bash setup/fetch_ardupilot.sh --build
make build
make verify
make fly WORLD=corridor8x100.yaml TAG=straight
LEG_TIMEOUT_S=105 TIMEOUT_S=240 make fly WORLD=corridor8x100_dense_narrow.yaml TAG=straight-dense
LEG_TIMEOUT_S=50 FINAL_ARRIVE_M=0.25 make fly WORLD=corridor8x100_features.yaml TAG=straight-features
make fly WORLD=forest_hex20_dense.yaml TAG=hex
make fly WORLD=forest_rect14x10_dense.yaml TAG=rect
```

直道任务从 `(0, 2, 2)` 到 `(0, 102, 2)`，中途没有补点。默认六边形和矩形在起飞点和角点保护区之外的每个 1 m 格子内随机放一根柱，共 513 根和 531 根。生成器按指定种子放置，A* 根据在线 LiDAR 地图搜索绕行。原清空航线版本 `forest_hex20_route.yaml` 与冻结地图 `forest_hex12.yaml` 保留用于对照。每趟保存 `world_used.yaml`，并在 `figures/index.html` 写全套图。航迹图和膨胀图同时绘出已下发的 SUPER PVA、实飞真值和名义航点直连。机头图对比实际下发航向、真值机头和地速方向。评分使用实际下发航点、真值和 wire 录制，并列出被障碍物阻断的航点直连。

默认飞行入口使用 1.63 kg、250 mm 对角轴距的 X 型仿真机体，每趟将实际加载的模型保存为 `airframe_model.json`。模拟 LiDAR/IMU 使用 SITL 模型时钟和局部位置，评分还独立核对机载 DataFlash 的 `SIM2`。旧 1.00 kg 机体可通过 `SITL_MODEL="x:$PWD/sim/models/quad_1kg_250mm.json"` 显式选用。

使用其他随机布局时可生成带种子的独立地图。

```bash
python3 scripts/make_validation_worlds.py --world forest_hex20_dense.yaml --seed 42
make fly WORLD=forest_hex20_dense_seed42.yaml TAG=hex42
```

ArduPilot 的 EKF 默认使用 LIO 的三维位置和速度。`EK3_OGN_HGT_MASK=4` 将飞控对外的本地高度与外部导航原点对齐。薄层用 LIO 判定到点，并将 SUPER 生成的轨迹航向转换到飞控的 NED 坐标系。SITL 先静止采集至少 3 s IMU，用两帧一致的地面观测找平。`lio.kf.track_level_floor` 在巡航时把匹配通过的地面观测加入同一个滤波器，持续约束俯仰、横滚和高度。斜坡或未知地面可关闭两个地面选项。定位、规划与飞行跟踪使用传感器估计，仿真真值用于传感器生成、独立监护与离线验收。

默认 SUPER 以巡航航点的高度生成水平 A* 路径及 MINCO 轨迹，标准航线的高度为 2.00 m。A* 使用 0.10 m 粗栅格膨胀（沿六个轴向各一格），候选轨迹另有 0.25 m 机体净空复验。周期重规划在上一条轨迹上拼接，机头沿短时前视的轨迹切向。对连通的过点目标，MINCO 使用任务请求的位置、速度、加速度作为航点边界条件。提交轨迹时，规划器在该航点后接一段通过净空检查的制动轨迹，让接续计划延迟时仍有路可停。局部前缀可能停在航点之前，任务继续等候下一次重规划。末点请求零速度、零加速度，进入末点到达门限即交接 LAND。

ROG-Map 直接读取 Super-LIO 发布的 `/lio/cloud_world`。默认每帧使用密集去畸变点云，LIO 自身匹配使用 0.20 m 体素下采样。ROG-Map 以 0.05 m 分辨率记录端点命中和射线经过的自由空间。2 m/s 配置在制动距离内的未观测采样占比超过 80% 或侧向余量不足时，把当次规划的速度上限设为 0.90 m/s。

`make fly WORLD=corridor8x100_dense.yaml` 运行 100 m 密集柱林避障，`WORLD=corridor8x100.yaml` 测开放中心线，`WORLD=corridor8x100_features.yaml` 以相同柱位测分段柱对照。避障地图的柱体从地面开始每 0.50 m 改变矩形截面。气压计对照可用 `ALT_MODE=baro` 启动。

`WORLD=corridor8x100_dense_narrow.yaml` 使用窄柱对照图。两张密林直道保留相同的 824 根柱子、柱位、朝向、分段和航点净空。可用 `python3 scripts/make_validation_worlds.py --world corridor8x100_dense.yaml --narrow-pillars` 重建这个每边减小 0.05 m 的版本。`make fly` 用 0.225 m 旋翼包络评估真值净空，并用同一口径标注飞行图。

> 第一次使用请直接看 **[docs/GETTING-STARTED.md](docs/GETTING-STARTED.md)**；
> 文档总目录在 **[docs/README.md](docs/README.md)**。

---

## 1. 重构前的 2 m/s 基线（2026-12-02）

| 项 | 状态 |
|---|---|
| 主地图 | **冻结 SPEC** `sim/worlds/forest_hex12.yaml`：半径 10 m 六边形、6 角点 × 3 圈、522 根 1 m 柱距的柱子、飞行高度 2.0 m。**不允许改**（`scripts/check_frozen.py` 校验） |
| 交付速度 | **2.0 m/s（PVA）**：GUIDED Pos+Vel+Accel 和 yaw（MAVLink type_mask `0x0800`） |
| 交付证据（两对，15 行验收全过、W4 CLEAR） | `pva16-01/02`、`pva25-01/02`：truth-plan p90 **0.24–0.30 m**、tracking p90 **0.20–0.22 m**、localization p90 **0.09–0.12 m**、巡航 p90 2.16–2.18 m/s、F1 dv 违规 0、rest2rest 0、nav age p99 33–35 ms |
| 全套图 | [`docs/evidence/hex-2ms-delivery/`](docs/evidence/hex-2ms-delivery/)（每趟 13 张 + contact sheet + INDEX） |
| 已知限制 | 2 m/s 下贴柱余量只有 ±0.03–0.08 m，复验趟可能轻微擦碰（W4 −0.05 级）；Q2 保守机身半径仍 −0.02…−0.07 m。根治方向：MPPI/姿态级外环 |
| 1.35 m/s 基线 | 配方和测量结果见 [docs/internal/](docs/internal/) |
| 走廊 5×50 m 诊断图 | `sim/worlds/corridor5x50.yaml` 已能完整飞行（`corrA` 对），但**属于诊断实验、不是交付版本**，现状见 [docs/WORLDS.md](docs/WORLDS.md) |

## 2. 系统架构

```
                 ┌──────────────────────────── WSL2 / Ubuntu 22.04 ────────────────────────────┐
                 │                                                                             │
 世界 YAML ─────►│  sim/src/lidar_imu.py  ──点云/IMU──►  slam/super_lio  ──► /lio/robo/odom      │
 (冻结 SPEC)     │        │  (10 Hz LiDAR, 200 Hz IMU)        │           /lio/cloud_world     │
                 │        │                                  ▼                              │
                 │        │                         bridge_nodes/thin/planner_source_super.py│
                 │        │                         (航点推进 + SUPER PVA 转发)               │
                 │        │                                  │ /plan/cmd (pos,vel,acc,yaw)    │
                 │        │                                  ▼                              │
                 │        │                         bridge_nodes/mavlink/bridge_node.py      │
                 │        │                         (MAVLink 中继 + supervisor 安全监护)      │
                 │        │                                  │ SET_POSITION_TARGET_LOCAL_NED │
                 │        │                                  ▼ type_mask 0x0800              │
                 │  SITL (ArduPilot copter, 1.63 kg / 250 mm) ◄── 飞控参数 .parm    │
                 │        │                                                                   │
                 │        └──真值(tap.csv)/飞控日志/规划日志────────────► 录制: .runs/missionA-*│
                 │                                                                             │
                 │  离线: scripts/accept.py (15 行验收) + truth_plan_split.py (误差分解)      │
                 │        + plot_*.py / make_contact_sheet.py (全套图)                        │
                 └─────────────────────────────────────────────────────────────────────────────┘
```

细节（顶层/话题/坐标系/时序）见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 与更长的 [docs/PIPELINE.md](docs/PIPELINE.md)。

## 3. 仓库结构

| 路径 | 内容 |
|---|---|
| `bridge_nodes/` | 航点推进和参考转发、MAVLink 桥、supervisor、公共库 |
| `hku_super/` | 规划器 SUPER 源码（`super_planner`、`rog_map`、`mission_planner`）、运行配置 `config/`、补丁 `patches/` |
| `slam/` | Super-LIO（LiDAR-inertial 里程计）与 livox 驱动/消息 |
| `sim/` | 世界文件 `worlds/`、雷达/IMU 仿真 `src/`、机体模型 `models/`、冻结检查基准 `frozen/` |
| `fcu_interface/` | 飞控参数 `params/`（含 2 m/s PVA 交付参数）、消息定义 `msgs/` |
| `scripts/` | 飞行臂（`arms/run_session.sh`）、验收、出图、分析、清理工具（199 个脚本） |
| `tests/` | 无飞行门禁 `tests/run_all.sh` 与单元测试 |
| `docs/` | 文档（部署/架构/配置/飞行指南/故障排查）+ `evidence/` 证据 + `internal/` 历史研究记录 |
| `calib/` | LIO→世界 标定 `calib.json` |
| `setup/` | 部署脚本：`env.sh`（唯一路径来源）、`fetch_ardupilot.sh`、`patch_ardupilot_tap.sh`、`build.sh`、`run_hex.sh` |

## 4. 环境要求

- **Windows 11 + WSL2（Ubuntu 22.04）**（推荐）或原生 Ubuntu 22.04；至少 8 GB 内存、6 GB 空闲磁盘。
- **ROS 2 Humble**（含 pcl 依赖）：
  ```bash
  sudo apt install ros-humble-desktop ros-humble-pcl-ros ros-humble-eigen3-cmake-module \
                   ros-humble-pcl-conversions libeigen3-dev libyaml-cpp-dev libpcl-dev
  ```
- Python 3.10 + `requirements.txt`（numpy/PyYAML/pymavlink/matplotlib）。
- 构建工具：`build-essential cmake git python3-pip colcon`。
- **ArduPilot SITL**（约 1.5 GB 源码 + 构建产物）由脚本按 `PINS.env` 的 commit 拉取即可，**默认无需打补丁**：
  真值来自 SITL 的 `SIM_STATE`（`sim/src/sim_state_recv.py` 写每趟的 `tap.csv`）。仓库另附 legacy UDP-tap 补丁，
  只用于历史校验（`TRUTH_SRC=tap`），见 [docs/TRUTH-TAP.md](docs/TRUTH-TAP.md)。

## 5. 快速开始（从零到飞完并验收）

```bash
git clone <this-repo> super_super_apm && cd super_super_apm
. setup/env.sh                      # 载入路径/ROS 环境（脚本内部也会自动 source）

# 1) ArduPilot SITL：拉源码并按 PINS.env 的 commit 构建（一次即可）
bash setup/fetch_ardupilot.sh --build          # 按 PINS.env 拉取并构建 SITL（默认真值源，无需补丁）

# 2) 构建两个 colcon 工作区（SUPER 规划器 + Super-LIO）
bash setup/build.sh

# 3) 无飞行门禁（提交/部署前必须 PASS）
bash tests/run_all.sh
bash scripts/check_static.sh

# 4) 检查环境是否完整（推荐）
bash scripts/verify_install.sh

# 5) 飞两趟六边形 SITL
make demo            # 同一六边形图飞两趟；产物在 $LIO_LOGS/missionA-demo-01-01 等

# 6) 复算验收
python3 scripts/score_sitl.py --run "$LIO_LOGS/missionA-demo-01-01" --world sim/worlds/forest_hex20_dense.yaml
```

飞行期间**不要**在 Windows 侧做重负载操作：WSL VM 被抢占 1–2 s 就会让 H6（LiDAR 实时性）失效，
该趟按规则作废。详见 [docs/FLIGHT-GUIDE.md](docs/FLIGHT-GUIDE.md)。

## 6. 一次会话产出什么

`.runs/missionA-<tag>-01-01/`（或 `LIO_LOGS` 指定目录）里是**自包含**的一次飞行：

| 文件 | 内容 |
|---|---|
| `tap.csv` | 真值（patched SITL 输出），验收/误差分解的基准 |
| `setpoints.csv` / `wire.csv` | 发给飞控的指令（位置/速度/加速度/模式/轨迹 id） |
| `lio.csv`、`fcu_client.log`、`traj.log`、`accept.json`、`manifest.json` | 定位、桥/监护、规划、验收结果、运行清单 |

- 验收口径：`docs/ACCEPTANCE.md`（H1–H6、W0–W6 共 15 行）。
- 误差分解：`python3 scripts/truth_plan_split.py --tag <run>`（abs/along/cross/corner/loc/trk…）。
- 全套图：`python3 scripts/make_contact_sheet.py --tag <run> --out <png>`，
  以及 `scripts/plot_flight_topdown.py`、`plot_flight_timeseries.py`、`plan_exec.py`、
  `plot_corner_details.py`、`plot_velocity_tracking.py`、`plot_clearance_map.py`。

## 7. 文档

| 文档 | 内容 |
|---|---|
| [docs/GETTING-STARTED.md](docs/GETTING-STARTED.md) | 部署全流程（依赖→构建→首飞→验收→出图） |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 节点/话题/坐标系/数据流/控制律 |
| [docs/CONFIG.md](docs/CONFIG.md) | 环境变量、世界、规划器/PVA 参数、验收阈值速查 |
| [docs/FLIGHT-GUIDE.md](docs/FLIGHT-GUIDE.md) | 两趟协议、H6 政策、评分与出图、主机静默、清理 |
| [docs/WORLDS.md](docs/WORLDS.md) | 地图目录（冻结主图/台架/诊断图）与 world YAML 格式 |
| [docs/TRUTH-TAP.md](docs/TRUTH-TAP.md) | 真值 tap 补丁：作用、安装、没有时的替代 |
| [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) | 常见故障（H6、LIO stale、geofence、端口/锁、构建） |
| [docs/ACCEPTANCE.md](docs/ACCEPTANCE.md) | 15 行验收判据与政策 |
| [docs/PIPELINE.md](docs/PIPELINE.md) | 更长的链路细节（历史沉淀） |
| [docs/internal/](docs/internal/) | 历史研究记录（速度阶梯、实验日志、走廊复盘等，非部署必读） |
| [docs/evidence/](docs/evidence/) | 证据索引与图片 |

## 8. 约定

1. **只飞 SITL，不飞真机**；结果必须能在本仓库内复现。
2. 每轮 **2 趟**；H6 失效的趟按规则作废。
3. **WARMUP=0**（不做预热）；飞行期间主机静默。
4. 冻结 SPEC 地图/航点不得修改；任何改动先更新 `scripts/check_frozen.py` 指纹并说明。
5. 提交前 `bash tests/run_all.sh` + `bash scripts/check_static.sh` 必须 PASS。
6. 第三方来源与 commit 固定在 [PINS.env](PINS.env)。

## 9. 引用

见 [CITATION.cff](CITATION.cff)。第三方代码（SUPER / Super-LIO / livox_ros_driver2 / ArduPilot）
的许可与来源见 [PINS.env](PINS.env) 与各目录内 LICENSE 文件。
