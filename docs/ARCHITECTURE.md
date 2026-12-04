# 系统架构与变更

## 闭环链路

PVA 分别是位置、速度、加速度。粗实线表示飞行闭环。虚线路径向记录和验收提供数据。

```mermaid
flowchart TB
    world["地图 YAML<br/>物理柱体、墙地顶、按序航点"]
    sitl["ArduCopter SITL<br/>1.63 kg X 机体动力学"]
    truth["原生模型状态与时钟<br/>UDP tap + DataFlash SIM2"]
    sensor["合成 MID-360 / 内置 IMU<br/>10 Hz 扫描、200 Hz IMU"]
    lio["Super-LIO / ESKF<br/>标定、去畸变、配准、IMU 传播"]
    ray["ROG-Map<br/>滚动概率图、射线更新、膨胀图"]
    mission["航点薄层 / TourPacer<br/>2 m 固定高度、过点 PVA"]
    plan["SUPER<br/>A* → CIRI 走廊 → MINCO → 净空检查与提交"]
    relay["PVA 薄层 → MAVLink 桥<br/>采样、坐标转换、校验、转发"]
    ext["MAVLink ODOMETRY<br/>带 LIO 源时刻的机体里程计"]
    ekf["ArduPilot EKF3<br/>ExternalNav 融合"]
    guided["ArduPilot GUIDED<br/>位置/速度 → 姿态/角速率 → 电机"]
    supervisor["任务监督<br/>等待就绪、起飞、故障处置、降落"]
    score["离线验收及 11 张图<br/>有序到点、实际净空、参考/真值、速度、姿态"]

    world --> sensor
    world --> mission
    sitl ==> truth
    truth ==>|在线 UDP tap| sensor
    sensor ==>|/livox/lidar 和 /livox/imu| lio
    lio ==>|/lio/cloud_world、/lio/odom| ray
    lio ==>|/lio/robo/odom| ray
    lio -->|/lio/robo/odom| mission
    mission -->|/planning/click_goal_pva| plan
    ray ==> plan
    plan ==>|/planning/pos_cmd → /plan/cmd| relay
    lio ==>|/lio/robo/odom| ext
    ext ==> ekf
    ekf ==> guided
    relay ==>|SET_POSITION_TARGET_LOCAL_NED| guided
    guided ==> sitl
    ekf -->|状态与模式| supervisor
    supervisor -->|任务状态与模式命令| guided
    world -.-> score
    truth -.-> score
    lio -.-> score
    plan -.-> score
    relay -.-> score
    supervisor -.-> score
```

原生状态同时供传感器仿真和离线评分。在线 ROG-Map 的占据来自 LIO 点云，规划器没有地图 YAML 中的柱体真值。航点是任务输入。飞控用 EKF3 估计闭环跟踪，因此 LIO、EKF 和仿真真值是三条独立可比的曲线。 [任务入口](../scripts/run-mission.sh) · [评分](../scripts/score_sitl.py)

## 数据、坐标与频率

| 环节 | 数据与口径 | 默认频率或触发 |
| --- | --- | --- |
| 传感器 | 射线按真实 MID-360 图案生成。点云为仿真 PointCloud2，含逐点秒偏移。IMU 在雷达壳体坐标中输出并考虑安装杠杆臂。 | 扫描 10 Hz，每帧 20,000 个候选射线；IMU 200 Hz |
| LIO 配准 | 用 0.20 m 体素降采样后的点做匹配。配准收敛后，把每帧密集去畸变点变换到 LIO 世界系并发布到 `/lio/cloud_world`，保留当前扫描还是会受盲区和有效回波过滤。 | 匹配、密集云和扫描同步原点 `/lio/odom` 约 10 Hz，`pub_step=1` |
| LIO 传播 | `/lio/robo/odom` 提供机体位姿与机体系 twist，使用传感器时间戳。启动先用静态 IMU 估计姿态和偏置，SITL 再用水平起飞地板校平及跟踪高度。 | IMU 传播标称 200 Hz |
| 建图 | 同一帧的世界系点云和传感器原点用于积分。机体里程计移动滚动地图中心，并给 SUPER 提供位置与速度。 | 输入约 10 Hz，处理积压时使用最新待融合帧 |
| 任务 | 世界系 W 中读取有序航点。到点逻辑用 LIO 估计确认通过；角点发下一航点的 PVA 目标。 | 任务状态检查 50 Hz，目标按航点变化发送 |
| SUPER | 前端生成导引和安全走廊，优化器产生带起终边界的 PVA。方向按轨迹切向并受角速度约束。 | 重规划请求 10 Hz，PVA 采样 100 Hz |
| MAVLink | `ODOMETRY` 送 ExternalNav。`SET_POSITION_TARGET_LOCAL_NED` 送位置、速度、加速度和 yaw，依据 LIO 与任务坐标变换统一到飞控本地系。 | 当前脚本分别请求 100 Hz，实得率和样本龄以日志为准 |
| 真值及记录 | UDP tap 保存 SITL 原生世界轨迹和模型时钟；DataFlash SIM2 复核。FCU 估计、LIO、规划和实际下发分别录制。 | 真值按记录原有时间戳验收，图表离线生成 |

任务几何和图表用 W（东、北、上）。定位和规划在重力对齐的 LIO 局部世界系 L 中运行，L 的水平基准随启动坐标而定。`calib/calib.json` 给出仿真中 L→W 的固定变换。ROS 机体量按 FLU 解释，ExternalNav 的 MAVLink 子系为 BODY_FRD，控制指令发布到飞控 EKF 原点的 LOCAL_NED。机体系速度随相应的姿态变换，不能直接把 ODOM 的 twist 当成世界系速度。yaw 正负和原点映射在桥内统一处理。 [标定与变换](../bridge_nodes/common/frames.py) · [MAVLink 序列化](../bridge_nodes/mavlink/mavlink_impl.py)

默认传感器外参为 `odom_robo=[0.05,0,0.10,0,45,0]`，45° 在传感器壳体到机体的关系中表达，LiDAR 到同一壳体内 IMU 保持单位外参。规划高度在 W 中固定 2.00 m，转换后与 LIO 和 EKF 共用标定基准。EKF 消息保留 LIO 源采样时刻；仿真机体跟踪和 EKF 输出预测器会形成短时差值。高度基准复核应同时看 LIO、FCU、真值，以及起飞、平飞和落地三个区间。 [LIO 参数](../slam/config/livox_360.yaml) · [桥接](../bridge_nodes/mavlink/bridge_node.py)

## 真机的输入切换

```mermaid
flowchart LR
  MID[MID-360 点云与 IMU] --> LIO[Super-LIO]
  LYG[LYG 动捕刚体] --> Adapter[LYG ROS 适配器]
  LIO -->|去畸变世界系点云| ROG[ROG-Map]
  Adapter -->|静态标记障碍点云| ROG
  LIO -->|机体里程计| Bridge[MAVLink 桥]
  Adapter -->|机体里程计| Bridge
  ROG --> SUPER[SUPER]
  SUPER -->|PVA 和 yaw| Bridge
  Bridge -->|ExternalNav 及授权任务指令| APM[ArduPilot]
```

每次启动选择一套传感器。真实 LIO 使用重力对齐，关闭仿真地板约束。LYG 用刚体高度及已登记的障碍几何。两者各有场地标定，飞控模式与起降由飞手控制。 [真机启动与标定](HARDWARE.md)

## 地图、过点和净空

| 项 | 当前参数与用途 |
| --- | --- |
| ROG-Map | 概率体素 0.05 m，滚动体积 24 × 24 × 6 m，中心移动超过 2.5 m 更新。射线范围 0.5–100 m，实际可见距离还受传感器与 LIO 限制。栅格射线有占据端点、穿过的空闲格和未观测格。 |
| 概率 | 命中 `p_hit=0.90` 给体素累加占据证据；射线穿过 `p_miss=0.48` 累加空闲证据。`p_occ=0.85`、`p_free=0.499` 是占据和空闲阈值，信念限制在 `[0.12,0.98]`。这些是对数几率更新用的概率参数，与碰撞净空是不同量。 |
| 几何 | 0.10 m 是 A* 使用的粗膨胀图一格轴向膨胀。走廊与候选轨迹的机体净空检查用 0.25 m 半径；检查对原始概率图取机体包络占据，两项不直接相加。评分扣除独立的 0.225 m 旋翼包络。 |
| 走廊 | 水平搜索前视 12 m，固定高度 A*、线段与 CIRI 走廊、MINCO；走廊种子扩展参数 0.56 m，普通引导段 1.0 m，安全走廊段上限 6.0 m。允许通过有净空的直线，也在发现障碍后绕行。 |
| 速度 | 默认 SITL 规划上限为 2.0 m/s、5.0 m/s²、5.0 m/s³。预计制动距离内，未观测比例超过 80% 或侧向余量不足时，候选速度上限降到 0.90 m/s。SITL 紧急制动 jerk 上限另设为 30.0 m/s³。 |
| 到点 | 任务不设中间驻留，常规空间到点门限 0.36 m，过点平面的侧向误差门限 0.34 m，相邻样本沿程跨度受 0.55 m 限制。终点运行默认 0.25 m 口径；离线真值到点半径独立为 0.50 m。 |
| 换规划 | 旧轨迹的 0.15 s 未来状态是拼接边界，求解墙钟预算 0.12 s，轨迹不能错过拼接时刻提交。位置、速度、加速度沿旧前缀连续。 |
| 过角点 | 入段与出段的单位方向之和给出角平分线，保有正向过点速度。临近过点优先完成旧轨迹上的已验证穿点。更早的重规划中，若新旧候选都验证了同一航点的穿越，则按下文比较。新目标或新占据仍可触发切换、改道或制动。 |
| 朝向 | 用轨迹切向而不是直接指向下一航点，`yaw_dot_max=3.0 rad/s`。低速或急转仍可能存在机头与地速偏角，按图中地速与机头对照评估。 |
| 飞控 | 默认仿真模型 1.63 kg，轴距 250 mm。GUIDED/EKF 参数覆盖含 `PSC_NE_POS_P=2.2`、水平速度 PID `4.2/0.9/0.12`、速度前馈 `0.245`、`EK3_TAU_OUTPUT=10`。60 ms 倾角前馈仅编入 SITL。 |

SUPER 用两条已求解轨迹的绝对穿点时间比较进度。相差超过一个 0.15 s 拼接周期时，优先较早穿点。相差在周期内且穿点前有至少 0.5 s 的共同时间窗口时，比较拼接后至多 1.0 s 的水平最低速度和 jerk RMS。最低速度改善至少 0.10 m/s 或 jerk RMS 降低至少 0.25 m/s³，且另一指标未恶化超过对应阈值，才有换轨收益。采样间隔至多 50 ms。

择优建议保留旧轨迹时，SUPER 再次核对其机体净空，确认剩余轨迹中心线为已观测空闲。临近穿点的原进度保护仍按原净空口径执行。保留决定复用 0.30 s 的重规划间隔，避免每个规划 tick 都重复求解。新目标或旧轨迹出现占据可立即触发求解。此比较直接读现有轨迹，新轨迹仍经过原提交检查。 [SUPER 提交前比较](../hku_super/super_planner/src/super_core/super_planner.cpp)

原版 HKU SUPER 示例也有 `p_hit=0.90`、`p_occ=0.85`，以 `p_miss=0.49` 配置射线更新项。此项目配置启用射线更新并改为 0.48，故同样数量的穿透射线更快清除占据。A*、CIRI、MINCO 和从旧轨迹取接缝状态沿用 SUPER 的方法。固定高度、安全停车策略、过点进度保护、LIO→ROG-Map 输入和 ArduPilot 通路属于本项目集成。 [HKU SUPER 示例](https://github.com/hku-mars/SUPER/blob/master/super_planner/config/click_smooth_ros1.yaml) · [当前规划配置](../hku_super/config/super_planner_sitl_2ms.yaml) · [飞控参数](../fcu_interface/params/guided_limits_pva_2ms_pos22.parm)

固定高度 A* 搜索可给靠近占据格的部分增加代价。MINCO 对距离现有走廊平面小于 0.15 m 的轨迹采样加软代价，当前 `corridor_center_weight=45`。时间、平滑性和这项代价共同决定走廊里的轨迹。净空校验仍使用走廊平面和机体包络。 [A* 搜索](../hku_super/super_planner/src/super_core/astar.cpp) · [轨迹代价](../hku_super/super_planner/src/traj_opt/exp_traj_optimizer_s4.cpp)

飞控仿真按顺序加载合并后的 `apm_lio_only.parm`、任务参数、EKF 调整和 GUIDED PVA 参数，覆盖时最后一项生效。`ALT_MODE=baro` 会在基础参数之后叠加气压计高度配置。每趟运行清单记录实际参与加载的文件及其哈希。 [SITL 启动与清单](../scripts/run-mission.sh)

### 制动中的轨迹接手

旧制动参考剩余部分仍通过机体净空检查时，SUPER 可从已提交参考的未来拼接状态重新搜索旁路。候选须能验证到达目标，或在旧停车时刻仍保持运动且终点与旧停车位置有足够间距。提交前检查位置、速度、加速度、jerk、航向及航向角速度连续性，重新检查候选余段净空，并核对求解预算及拼接时刻。候选失败时沿用仍清晰的制动轨迹。新占据使剩余距离不足时，连续制动仍可能找不到已验证的停车解。 [制动与轨迹提交](../hku_super/super_planner/src/super_core/super_planner.cpp) · [制动换轨实测](VALIDATION.md#4-ms-密柱回归)

## 相对原始 Git 的改动

比较基线是用户原仓库提交 `793e5509f69a6b562536210d7731a879e1f7f163`。基线已有一套 2 m/s PVA 的 `make demo`，默认 `make fly` 是旧六边形启动臂。本版把常用入口合并到同一套 2 m/s 配置。

| 层 | 原始 Git → 当前版本 |
| --- | --- |
| 仿真 | 默认密柱六边形，增加同规则矩形及正确的 100 m 直道。密柱格保留候选柱，角点与起飞区保留空区。柱位随机且可复现，高度每 0.50 m 用 0.15/0.25 m 边长构造截面变化。显式墙、地面和顶棚为仿真和 LIO 提供几何特征。 |
| 传感器与 LIO | 保留 45° 安装、0.20 m 匹配体素和密集云输出。密集云发布步进由 2 改为 1，每个有效扫描都可建图。统一模拟点云和 IMU 壳体坐标、杠杆臂及逐点时间，修正初始化与地面高度基准。 |
| ROG-Map | 原 2 m/s 演示已启用射线，`p_miss` 由 0.49 改为 0.48。用扫描时刻的传感器原点做射线，机体里程计用于滑窗与速度。概率格仍为 0.05 m，实际粗膨胀设置从 0.10 m × 3 改为 0.10 m × 1。 |
| SUPER | 固定高度，前视从 16 m 改为 12 m，走廊扩展从 0.80 m 改为 0.56 m，规划包络从 0.18 m 改为 0.25 m。拼接前视从 0.10 s 改为 0.15 s，求解预算从 0.35 s 改为 0.12 s。增加可行路径前缀与制动恢复，保护已提交拼接和过点进度。角点按进出方向交接，引导只采样到过点时刻。 |
| 薄层与 MAVLink | 原调参臂中部分限速、清障和二次改变 PVA 的逻辑从默认链路移出。薄层负责航点、状态和原生 PVA 转发；桥传输同步位姿和机体系速度，分别记录原始参考及真实下发。 |
| ArduPilot 与验收 | 增加原生 SITL 机体、对应 GUIDED/EKF 参数与仿真前馈。真值评估独立于 LIO 和飞控估计，记录自动生成 11 张图，并用 DataFlash 对照。 |
| 部署 | 锁定外部源码版本，并以同一构建入口部署 SITL 和两个真机传感器入口。历史实验代码和旧配置可按 Git 历史复查。 |

```bash
git log --oneline 793e550..
git diff --stat 793e550..HEAD
git diff 793e550..HEAD -- bridge_nodes hku_super slam fcu_interface sim scripts
```

## MIT MIGHTY 的后续对照

MIGHTY 的 Hermite 样条是当前 SUPER 内 MINCO 轨迹优化器的后续对照方案。论文报告的 6.7 m/s 实飞峰值来自 MID-360、DLIO、Intel NUC 13 和 PX4 的组合。当前项目继续使用 Super-LIO、ROG-Map、SUPER 和 ArduPilot，由 SUPER 提交 PVA。 [MIGHTY 论文，第 V 节](https://arxiv.org/abs/2511.10822) · [MIGHTY 上游](https://github.com/mit-acl/mighty)

直接对照可复用同一密柱任务的地图快照、走廊、接缝 PVA 和过点边界。分别记录优化器耗时、完整重规划耗时、超预算提交拒绝、轨迹连续性、jerk 和机体净空。后续 SITL 对照沿用同一地图种子、速度档及跟踪与落地验收口径。 [仿真评分口径](VALIDATION.md)

## 来源与许可

规划与建图源于 HKU MaRS Lab 的 SUPER 和 ROG-Map，定位源于 Liansheng Wang 等人的 Super-LIO，传感器 ROS 接口源于 Livox-SDK，飞控源于 ArduPilot。仓库保留源码许可头、原有许可文件和 [CITATION.cff](../CITATION.cff)。MID-360 射线表来自 Livox Laser Simulation 的 `scan_mode/mid360.csv`，随附来源项目的 MIT 许可。 [SUPER](https://github.com/hku-mars/SUPER) · [ROG-Map](https://github.com/hku-mars/ROG-Map) · [Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) · [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2) · [Livox Laser Simulation](https://github.com/Livox-SDK/livox_laser_simulation) · [射线表许可](../sim/pattern/LICENSE) · [ArduPilot](https://github.com/ArduPilot/ardupilot)
