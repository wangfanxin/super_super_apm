# super_super_apm — 密集森林自主巡线（SUPER + Super-LIO + ArduPilot SITL）

一个**可直接部署复现**的无人机自主飞行全栈工程：在 1 m 柱距、10 m 半径的六边形"森林"里沿航点自主飞行，
由 **SUPER** 做轨迹规划、**Super-LIO** 提供定位、**ArduPilot SITL** 执行（GUIDED Pos+Vel+Accel），
**本仓库自带的验收/出图工具**把每一趟飞行的每个数字从录制数据里重新算出来。

- 纯 SITL 仿真，不飞真机；一套命令从零部署到飞完并出图。
- 图纸与参数全部在仓库内，**没有隐藏的外部依赖**（ArduPilot 源码按 `PINS.env` 的 commit 由脚本拉取）。
- 当前交付：**2 m/s PVA 版本**（见下）；历史 1.35 m/s 基线同样可跑。

> 第一次使用请直接看 **[docs/GETTING-STARTED.md](docs/GETTING-STARTED.md)**；
> 文档总目录在 **[docs/README.md](docs/README.md)**。

---

## 1. 当前交付状态（2026-12-02）

| 项 | 状态 |
|---|---|
| 主地图 | **冻结 SPEC** `sim/worlds/forest_hex12.yaml`：半径 10 m 六边形、6 角点 × 3 圈、522 根 1 m 柱距的柱子、飞行高度 2.0 m。**不允许改**（`scripts/check_frozen.py` 校验） |
| 交付速度 | **2.0 m/s（PVA）**：参考走 GUIDED Pos+Vel+Accel（MAVLink type_mask 0x0C00），桥接层 `--fields posvelacc`，薄层发布一致的 p/v/a |
| 交付证据（两对，15 行验收全过、W4 CLEAR） | `pva16-01/02`、`pva25-01/02`：truth-plan p90 **0.24–0.30 m**、tracking p90 **0.20–0.22 m**、localization p90 **0.09–0.12 m**、巡航 p90 2.16–2.18 m/s、F1 dv 违规 0、rest2rest 0、nav age p99 33–35 ms |
| 全套图 | [`docs/evidence/hex-2ms-delivery/`](docs/evidence/hex-2ms-delivery/)（每趟 13 张 + contact sheet + INDEX） |
| 已知限制 | 2 m/s 下贴柱余量只有 ±0.03–0.08 m，复验趟可能轻微擦碰（W4 −0.05 级）；Q2 保守机身半径仍 −0.02…−0.07 m。根治方向：MPPI/姿态级外环 |
| 1.35 m/s 基线 | 仍可用（`setup/run_hex.sh` 默认臂），见 [docs/internal/](docs/internal/) 的历史记录 |
| 走廊 5×50 m 诊断图 | `sim/worlds/corridor5x50.yaml` 已能完整飞行（`corrA` 对），但**属于诊断实验、不是交付版本**，现状见 [docs/WORLDS.md](docs/WORLDS.md) |

## 2. 系统架构

```
                 ┌──────────────────────────── WSL2 / Ubuntu 22.04 ────────────────────────────┐
                 │                                                                             │
 世界 YAML ─────►│  sim/src/lidar_imu.py  ──点云/IMU──►  slam/super_lio  ──► /lio/robo/odom      │
 (冻结 SPEC)     │        │  (10 Hz LiDAR, 200 Hz IMU)        │           /lio/cloud_world     │
                 │        │                                  ▼                              │
                 │        │                         bridge_nodes/thin/planner_source_super.py│
                 │        │                         (任务 pacer + 参考整形 + PVA 一致性)     │
                 │        │                                  │ /plan/cmd (pos,vel,acc,yaw)    │
                 │        │                                  ▼                              │
                 │        │                         bridge_nodes/mavlink/bridge_node.py      │
                 │        │                         (MAVLink 中继 + supervisor 安全监护)      │
                 │        │                                  │ SET_POSITION_TARGET_LOCAL_NED │
                 │        │                                  ▼ type_mask 0x0C00              │
                 │  SITL (ArduPilot copter, models/quad_1kg_250mm.json) ◄── 飞控参数 .parm    │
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
| `bridge_nodes/` | **本项目的薄层**：任务 pacer / 参考整形 / PVA 一致性；MAVLink 桥 + supervisor；公共库 |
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

## 5. 快速开始（从零到飞完交付并出图）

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

# 5) 飞 2 趟 2 m/s PVA 交付版本（约 8 分钟；主机必须保持静默）
make demo            # = TAG=demo 的两趟；产物在 .runs/missionA-demo-01-01 等

# 6) 验收 + 全套图
python3 scripts/accept.py --run .runs/missionA-demo-01-01 --world sim/worlds/forest_hex12.yaml --alt 2.0
python3 scripts/make_contact_sheet.py --tag demo-01-01 --out /tmp/demo-sheet.png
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
