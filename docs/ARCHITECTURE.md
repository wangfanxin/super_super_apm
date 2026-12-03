# 架构（节点 / 话题 / 坐标系 / 控制律 / 数据流）

本文是部署和排障需要的"系统图"。更细的历史链路说明见 [PIPELINE.md](PIPELINE.md)。

## 1. 进程全景

一次飞行由 `scripts/arms/run_session.sh`（或 `scripts/fly_hex2.sh`）拉起以下进程：

| # | 进程（入口） | 作用 | 关键输出 |
|---|---|---|---|
| 1 | **ArduPilot SITL** `$ARDUPILOT_ROOT/build/sitl/bin/arducopter` | 飞控固件（copter, FRAME_CLASS/TYPE 1/X），按 `sim/models/quad_1630g_250mm.json`（1.63 kg / 250 mm）动力学 | MAVLink、`tap.csv`（真值，需 tap 补丁） |
| 2 | **`sim/src/lidar_imu.py`** | 用世界 YAML 做 LiDAR 射线仿真（MID-360 10 Hz、2 cm 噪声）+ IMU 200 Hz | `/sim/lidar`、`/sim/imu` 点云/IMU |
| 3 | **`super_lio_node`**（`.build/lio_ws`） | LiDAR-inertial 里程计（Super-LIO），唯一定位源 | `/lio/robo/odom`、`/lio/cloud_world` |
| 4 | **`bridge_nodes/thin/planner_source_super.py`**（plan box） | 任务 pacer（航点推进/到达判据）+ 参考整形（限速/净空调速/角点/桥接）+ 发布 PVA | `/plan/cmd`（100 Hz，p/v/a/yaw）、`/plan/goal_pva` |
| 5 | **SUPER 规划器 `fsm_node`**（`.build/ws_super`） | 10 Hz 重规划：ROG-Map 栅格 + A* + 安全走廊 + MINCO 优化 + 备份轨迹 | `position_cmd`（被 plan box 订阅） |
| 6 | **`bridge_nodes/mavlink/bridge_node.py`** | 桥 + supervisor：把 `position_cmd` 转成 MAVLink GUIDED setpoint、检查安全性/时延/地理围栏，必要时 DISABLE/ABORT | MAVLink 指令、`fcu_client.log` |
| 7 | 录制/日志 | 每趟生成自包含目录（见下表） | `.runs/missionA-*` |

离线（飞行后）由 `scripts/accept.py`、`truth_plan_split.py`、`plot_*.py` 复算所有数字。

## 2. 坐标与帧

| 帧 | 含义 | 谁产生/使用 |
|---|---|---|
| **W（world）** | 世界 ENU：x 东、y 北、z 上；原点 = 世界 YAML 的 `spawn/pad` | 世界文件、验收（tap.csv 是 W 系） |
| **L（lio）** | Super-LIO 的 `lio_world` 帧，与 W 有一个刚体变换 | LIO 输出、规划器输入 |
| **wire** | 固件/MAVLink 的本地 NED 帧 | bridge 发送、FCU |

`calib/calib.json` 给出 L↔W 的旋转+平移（本项目实测 L 相对 W 有约 90° 旋转，见文件内 `R_WL`）。
**计划盒、桥、supervisor、标定文件必须用同一份 calib**，否则目标会整体偏转（排障高优项）。
大多数脚本通过 `setup/env.sh` 的 `CALIB_FILE` 引用它。

## 3. 主干数据流

```
世界 YAML ──► lidar_imu.py ──► /sim/lidar,/sim/imu ──► super_lio ──► /lio/robo/odom ─┐
                                                                        /lio/cloud_world ─┐
                                                                                          ▼
任务航点(pacer) ──► SUPER fsm_node (10 Hz: ROG-Map→A*→走廊→MINCO→备份) ──► position_cmd ─┐
                                                                                          ▼
                                    plan box: 参考整形 + PVA 一致性 ──► /plan/cmd ──► bridge ──► MAVLink ──► SITL
                                                                                          │
   SITL 真值/日志 ◄── 录制(.runs) ◄────────────────────────────────────────────────────────┘
```

### 控制链（2 m/s PVA 交付版本）

1. SUPER 给出以时间参数化的轨迹；plan box 按 100 Hz 采样成**位置/速度/加速度**参考（PVA），
   并做限速、净空调速、角点策略、桥接与 **PVA 一致性**（v/a 与实际发出的位置差分一致，避免"冲过头"）。
2. bridge 以 `SET_POSITION_TARGET_LOCAL_NED`（type_mask **0x0C00**：位置+速度+加速度+yaw）发给 ArduPilot
   GUIDED 模式；`WPNAV_SPEED 200 cm/s`、`WPNAV_ACCEL 500`、`WPNAV_JERK 20` 等限制由交付参数
   `fcu_interface/params/guided_limits_pva_2ms_j60.parm` 放开。
3. ArduPilot 内层位置→速度串级跟踪；外环带宽与滞后是 2 m/s 下跟踪误差的主要来源（详见
   [internal/](internal/) 的历史分析）。
4. bridge/supervisor 同时监视：规划参考时延、nav age（LIO 采样新鲜度）、地理围栏、异常姿态/速度；
   超阈值立即 DISABLE 指令流并让 supervisor 接管（abort/land）。

## 4. 一次飞行的目录（自包含）

```
.runs/missionA-<tag>-NN-AA/
├── tap.csv               真值（W 系，patched SITL 写出；验收基准）
├── setpoints.csv         100 Hz 指令（L 系 p/v/a + 状态）
├── wire.csv              实际发给 FCU 的 setpoint（wire 系）
├── lio.csv               LIO 位姿/速度（L 系）
├── fcu_client.log        桥/监护日志（ENABLED/DISABLED、ABORT 原因）
├── traj.log              规划器日志（A*/优化/换段/失败原因）
├── accept.json           15 行验收结果
├── manifest.json         世界/参数/版本清单
└── scans.csv / imu.csv … 传感器与其它记录（视录制级别）
```

## 5. 关键门禁（代码位置）

| 门禁 | 位置 | 作用 |
|---|---|---|
| 地图/航点冻结 | `scripts/check_frozen.py` | SHA-256 + 六角点几何，改了就不许飞 |
| 源码补丁断言 | `scripts/check_static.sh` | SUPER 补丁、SPEC、几何、消息一致性 |
| 单飞锁/残留进程 | `scripts/fly_hex2.sh` + `scripts/clean_harness.sh` | 防止两套仿真并行污染 |
| H6（LiDAR 实时性） | 飞行脚本 + `accept.py` | 雷达仿真单帧超时即该趟作废 |
| 验收 15 行 | `scripts/accept.py`（判据见 [ACCEPTANCE.md](ACCEPTANCE.md)） | 碰撞/跟踪/定位/健康/任务完整度 |
| 提交前门禁 | `tests/run_all.sh` | 语法、单元测试、标准检查 |

## 6. 扩展点

- **换规划器**：plan box 与 bridge 只认 `position_cmd` 话题，不认具体规划器（环境变量 `PLANNER` 可换）。
- **换控制接口**：bridge 的 `--fields posvelacc|posvel|pos` 决定发什么类型的 setpoint；PVA 一致性在
  `bridge_nodes/mavlink/bridge_node.py` 的 `BRIDGE_PVA_CONSISTENT`。
- **换地图**：`sim/worlds/*.yaml`（格式见 [WORLDS.md](WORLDS.md)）；主图受冻结保护。
