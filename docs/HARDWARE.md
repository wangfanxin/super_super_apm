# 真机部署与验收

| 部署目录 | 定位与障碍输入 | 传感器接口与约定 |
| --- | --- | --- |
| [lio_real_deploy](../lio_real_deploy/run.sh) | MID-360 点云和内置 IMU → Super-LIO → 机体里程计与去畸变世界系点云 → ROG-Map | `/lio/robo/odom`、`/lio/cloud_world`，以及旧机架的 MID-360 安装与 IMU 配置起点 |
| [mocap_real_deploy](../mocap_real_deploy/run.sh) | LYG 动捕刚体 → 机体里程计；已登记的障碍标记 → 静态球形点云 → ROG-Map | LuMoSDK 的 TCP/ZeroMQ 数据、刚体 ID、旧 MAVLink 发送脚本的轴向约定 |

两条真机链路共用 SUPER、ROG-Map 和 MAVLink 桥。使用 MID-360 实时避障时选 `MODE=real REAL_SOURCE=lio`。真机规划继承 2 m/s 仿真档。平时运行 `make fly` 使用 4 m/s 档，做真机同档对照时用 `SUPER_CONFIG=super_planner_sitl_2ms.yaml make fly`。 [架构](ARCHITECTURE.md) · [仿真记录](VALIDATION.md)

## 1. 在 Orin NX 构建

旧机使用 JetPack 6、Ubuntu 22.04 和 ROS 2 Humble。在新 Orin NX 上使用同一系统组合时，按 README 把 `ros_distro` 设为 `humble`，在 Orin 本机克隆仓库并创建带 ROS 系统包的 venv。完成通用依赖和 `requirements.txt` 安装后，按下面的模式构建。部署使用本仓库、系统依赖和现场配置，无需从旧工作区复制任何文件。 [README 环境准备](../README.md#1-准备-ubuntu-和-ros-2) · [NVIDIA JetPack](https://developer.nvidia.com/embedded/jetpack-sdk-623) · [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

LIO 构建自动下载并编译固定版本的 Livox-SDK2，随同 MID-360 驱动、Super-LIO 和 SUPER 一起部署。SDK 默认安装到仓库的 `.build/real/livox-sdk2/install`，驱动直接使用其中的共享库。SDK 的构建与安装均以普通用户权限完成。 [版本锁定](../PINS.env) · [构建脚本](../setup/build.sh)

```bash
make deploy MODE=real REAL_SOURCE=lio
```

动捕模式构建 SUPER 和控制消息，使用仓库内的 LYG 接收器及其消息定义。在同一个 ROS 环境和 venv 中安装依赖并构建。

```bash
sudo apt install python3-zmq python3-protobuf
make deploy MODE=real REAL_SOURCE=mocap
```

## 2. 复制现场模板

```bash
cp lio_real_deploy/site.env.example lio_real_deploy/site.env
cp mocap_real_deploy/site.env.example mocap_real_deploy/site.env
```

每个目录的 `site.env` 存现场变量，已被 Git 忽略。用 Linux 绝对路径，含空格的值用引号。默认 `REAL_STAGE=sensor`。

- **MID-360 网络**。给 Orin 的雷达网口设置可与 MID-360 互通的静态 IPv4，把网口地址和雷达地址分别填入 `LIVOX_HOST_IP`、`LIVOX_LIDAR_IP`。启动器据此生成本次运行的 `mid360_used.json`。需要自定义端口或完整网络配置时，可用 `LIVOX_CONFIG` 指定 JSON 文件。保留驱动的零外参，由 LIO 应用实际安装外参。驱动向 `/livox/lidar` 发布约 10 Hz 的 `CustomMsg`，向 `/livox/imu` 发布内置 IMU，LIO 使用点的相对采样时间去畸变。 [现场模板](../lio_real_deploy/site.env.example) · [MID-360 启动](../slam/livox_ros_driver2/launch_ROS2/mid360_real_launch.py)
- **LIO 安装**。运行时在共用配置上叠加真机消息类型、当地重力、安装外参和地面开关，实际生效的参数保存在运行目录的 `lio_real.yaml`。`REAL_LIO_CONFIG` 可替换默认真机覆盖文件。默认沿用旧配置的 45° 下视安装、机体平移 `[0.085, 0, 0.075]` m 和雷达至 IMU 平移 `[-0.011, -0.02329, 0.04412]` m。每换一套安装，按实际方向和杆臂在台架确认，整条链路各应用一次。 [共用 LIO 配置](../slam/config/livox_360.yaml) · [真机覆盖](../slam/config/livox_360_real.yaml)
- **LYG 动捕**。填写动捕发布端的 `MOCAP_HOST`，默认端口 6868、机身刚体 ID 0。仓库内置所需的 Protobuf 字段定义，直接读取 LYG 的 ZeroMQ 数据。里程计发布到 `/real/mocap/odom`，位置为米、机体为 FLU，姿态按旧程序约定转换。时间戳用 Orin 的接收时间，速度由连续帧估算。先测采样频率、网络抖动和轴向。 [现场模板](../mocap_real_deploy/site.env.example) · [LYG 适配器](../mocap_real_deploy/lyg_odometry.py)
- **动捕障碍**。执行任务时 `MOCAP_OBSTACLES` 必须指向 `[{"id": 2, "radius_m": 0.25}]` 这类 JSON。为每个实际障碍填刚体 ID 和包住其实体的半径，并把标记刚体原点设在障碍中心。`/real/mocap/cloud` 约 10 Hz 发布这些球，ROG-Map 登记占据且关闭射线清除。未登记的墙、柱和人员不在这张地图里。声明的标记丢失时，里程计和地图都暂停；障碍标记偏离初始化位置超过 5 cm 时，两路锁止至重启。 [障碍清单示例](../mocap_real_deploy/obstacles.example.json)

```bash
make verify MODE=real REAL_SOURCE=lio
make run MODE=real REAL_SOURCE=lio
# LYG 动捕选用下列命令，切换前先退出前一套。
make verify MODE=real REAL_SOURCE=mocap
make run MODE=real REAL_SOURCE=mocap
```

`make verify` 或 `bash <目录>/run.sh --check` 检查当前阶段的配置并退出。运行时 ROS 默认使用该 Orin 的本机域 31，日志在 `.runs/real/`。从另一终端看话题和调服务时，使用同一 ROS 环境，并导出 `ROS_DOMAIN_ID=31 ROS_LOCALHOST_ONLY=1`。如果现场 `REAL_ROS_DOMAIN_ID` 有改动，用同一个值。可用 `REAL_ENV=/path/to/site.env` 指定现场配置。

### Super-LIO 配置对照

旧值来自 LYG 工作区实机启动文件 `Livox_mid360.py` 加载的 `src/Super-LIO/src/super_lio/config/livox_360.yaml`。表格比较的是雷达定位链路。当前纯动捕模式的定位来自 LYG 里程计。

| 参数 | 旧工作区的 MID-360 实机 | 当前仿真与默认真机 LIO | 作用 |
| --- | --- | --- | --- |
| `lio.sensor.voxel_fliter_size` | 0.50 m | 0.20 m | 匹配点云的体素降采样边长 |
| `lio.hash_map.vox_resolution` | 0.50 m | 0.25 m | LIO 内部 iVox 邻域索引分辨率 |
| `lio.sensor.filter_rate` | 3 | 1 | MID-360 扫描点的采样步长 |
| `lio.output.dense` | `true` | `true` | 输出保留预处理后、匹配降采样前的去畸变扫描点 |
| `lio.output.pub_step` | 1 | 1 | 每帧有效扫描都可发布，随扫描频率约 10 Hz |

ROG-Map 在规划侧单独建立 0.05 m 占据网格和 0.10 m 膨胀网格，`inflation_step=1`。它用输入点云更新规划地图。LIO 匹配体素与 iVox 只影响定位内部处理。 [规划配置](../hku_super/config/super_planner_sitl_2ms.yaml) · [点云输出链路](ARCHITECTURE.md)

## 3. 坐标、高度与 ExternalNav

`nav` 阶段加入 MAVLink 桥。填写 `FCU_LINK`（优先稳定的 `/dev/serial/by-id/...`）、所用口的 `FCU_BAUD` 和实际 `FCU_SYSID`。旧工作区有 921600 的串口记录，部署要以这台板卡和对应端口设置为准。端口使用 MAVLink 2，停掉旧 ExternalNav 发送程序，由同一个桥发 MAVLink `ODOMETRY` #331。发送循环上限 20 Hz，每个新样本最多发一次，所以实际可低于 20 Hz。导航质量字段用 0 表示未知。飞控源选择、原点和延迟保持为现场设置，在飞控上核对当前 EKF 源组和 `VISO_DELAY_MS`。无 GNSS 时分别确认 EKF 原点、Home 与任务的局部原点。 [MAVLink 桥](../bridge_nodes/mavlink/bridge_node.py) · [ArduPilot ExternalNav](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html) · [EKF 数据源](https://ardupilot.org/copter/docs/common-ekf-sources.html)

- **机体与现场坐标**。用 [标定模板](../setup/real_calibration.example.json) 写出 `REAL_CALIB`。它用 `p_W = R_WL p_L + t_WL` 把定位/规划局部系 L 换到飞控局部 ENU 系 W。两系均向上，仅标定水平旋转和三轴平移，速度及加速度只旋转。台架测正东向、正北向、升高和已知航向，核对 ODOMETRY、飞控局部位置与任务坐标。旧 LIO 的初始化朝向和动捕室的绝对轴向各自测一次。
- **规划高度**。真实 LIO 保留重力对齐，关闭 `level_with_launch_floor` 和 `track_level_floor`。地板斜、台阶、平台或观测退化时，固定水平面容易给出错误高度；真实 LIO 的 Z 仍会有漂移。动捕模式直接用刚体 Z。旧 LIO 飞控配置使用 ExternalNav 作高度源。飞控如果改用气压高度，变化发生在飞控 EKF，SUPER 与点云仍依赖定位源本身的 Z。现场用独立的测高或动捕做静置、已知升降和等高平移，分别记录原点偏差和随时间、路程变化的漂移；连续漂移需先定位，单次标定平移只能校正固定基准。
- **真实任务**。`mission` 阶段用 `WAYPOINTS` 或 `site.env` 的 `REAL_MISSION` 指定航点文件。格式与仿真一致。`mission.takeoff_alt` 在这个阶段是固定规划高度，单位 m，属于 FCU 局部 ENU，也用于判断准入悬停高度。不同航点采用同一 Z。`REAL_GROUND_L_M`、`REAL_CEILING_L_M` 属于定位 L 系，是 ROG-Map 的虚拟边界。地图以体素对齐上下界并在膨胀层额外留边，确认任务高度在有效走廊内。`REAL_ROBOT_RADIUS_M` 属于规划器机身包络，以实测旋翼外缘与误差预算填写。规划速度、加速度和加加速度通过 `site.env` 设置。 [航点格式](../README.md#5-自定义航点) · [任务模板](../setup/real_mission.example.yaml) · [真机调参速查](#真机调参速查)

## 真机调参速查

MID-360 LIO 和 LYG 共用 SUPER 规划参数。现场项填对应部署目录的 `site.env`，任务启动时由 `planner_profile()` 在共用 YAML 上覆盖真机值。默认运行目录是 `.runs/real/<定位源>-<时间>/`。本次规划参数看 `planner_real.yaml`，MID-360 定位参数看 `lio_real.yaml`。两份文件是启动记录，下一次启动请改表中的配置来源。 [LIO 现场模板](../lio_real_deploy/site.env.example) · [LYG 现场模板](../mocap_real_deploy/site.env.example) · [真机配置生成](../setup/real_session.py)

### 机体、障碍和任务高度

| 参数 | 修改位置和当前值 | 意义 |
| --- | --- | --- |
| `REAL_ROBOT_RADIUS_M` → `super_planner.robot_r` | 对应的 `site.env`，留空沿用 2 m/s 仿真档的 **0.25 m** | SUPER 用于安全走廊及轨迹机体净空检查的包络半径。以规划中心到最远旋翼外缘或护圈的实测距离为起点，结合定位和跟踪误差留余量。若 34 cm 是完整外包正方形的边长，以其中心为原点时的几何外接半径约 0.240 m。 |
| `rog_map.resolution` | 共用规划 YAML，0.05 m | 原始占据体素边长，影响障碍细节、地图计算量及净空检查的空间粒度。 |
| `rog_map.inflation_resolution`、`inflation_step`、`one_step_diagonals` | 共用规划 YAML，0.10 m、1、`false` | 膨胀层体素边长、膨胀步数和一步膨胀是否包含斜邻格。目前占据格向六个轴向邻格各扩一步，标称方向距离 0.10 m。膨胀网格和机体半径在不同检查中使用，实际可通过宽度还受离散网格对齐影响。 |
| `rog_map.unk_inflation_en`、`unk_inflation_step` | 共用规划 YAML，`false`、0 | 单独控制未知区域的膨胀。前方未知区域限速和障碍遮挡检查还有各自的判定。 |
| `rog_map.raycasting.p_hit`、`p_miss`、`p_occ` | 共用规划 YAML，0.90、0.48、0.85 | 分别控制命中增加占据证据、射线穿过增加空闲证据，以及判为占据的概率阈值。LIO 模式使用射线更新，LYG 模式把现场清单中的标记障碍作为静态点云写入地图并关闭射线更新。 |
| `super_planner.traj_clearance_check_mode`、`traj_clearance_dt` | 共用规划 YAML，2、0.05 s | 启用机体包络的轨迹净空复核。时间步长取 `traj_clearance_dt` 与原始占据体素边长除以规划速度上限中的较小值，下限 1 ms。 |
| `mission.takeoff_alt`、`REAL_CALIB` | 航点 YAML 和 `site.env` 指定的现场标定文件 | 任务高度用飞控 ENU。标定的 `t_WL[2]` 定义两系的高度平移，规划高度由任务高度减去该平移得到。 |
| `REAL_GROUND_L_M`、`REAL_CEILING_L_M` | 对应的 `site.env`，真机必填，单位 m | 定位 L 系下的地图虚拟上下界。ROG-Map 按体素向内对齐，膨胀层还会额外留边。核对规划日志中的实际虚拟高度和任务 Z。 |

[共用规划 YAML](../hku_super/config/super_planner_sitl_2ms.yaml) · [ROG-Map 体素和边界](../hku_super/rog_map/include/rog_map/rog_map_core/config.hpp) · [航点模板](../setup/real_mission.example.yaml) · [标定模板](../setup/real_calibration.example.json)

### 规划运动能力与飞控

| 参数 | 修改位置和当前真机值 | 意义 |
| --- | --- | --- |
| `REAL_SPEED_MPS` → `traj_opt.boundary.max_vel` | 对应的 `site.env`，默认 **2.0 m/s** | SUPER 的轨迹速度上限，也用来生成连续过点的速度参考。 |
| `REAL_ACCEL_MPS2` → `traj_opt.boundary.max_acc` | 同一份 `site.env`，默认 **5.0 m/s²** | MINCO 正常轨迹的线加速度约束。 |
| `REAL_JERK_MPS3` → `traj_opt.boundary.max_jerk` | 同一份 `site.env`，默认 **5.0 m/s³** | MINCO 正常轨迹的加加速度约束，限制加速度变化的快慢。 |
| `super_planner.emergency_max_jerk` | 2 m/s 规划 YAML，**30.0 m/s³** | 常规制动无法满足当前净空时，应急停车轨迹搜索使用的 jerk 上限。正常轨迹仍用表中的 5.0 m/s³。实机响应由飞控限制和机体能力决定。 |
| `super_planner.yaw_dot_max`、`yaw_tangent_tracking` | 2 m/s 与 4 m/s 规划 YAML 均为 **3.0 rad/s**、`true` | 用规划速度的水平切向生成航向。插值节点之间按 `0.65 × yaw_dot_max × Δt` 限制角度步进，约合 112°/s。多项式在节点之间的瞬时斜率可能更高。飞控接收的是航向角，MAVLink 掩码屏蔽了 `yaw_rate`。 |
| `super_planner.perception_unknown_ratio`、`perception_slow_vel` | 共用规划 YAML，0.80、0.90 m/s | 前视采样的未知比例超阈值或侧向余量不足时，限速取任务上限与 0.90 m/s 的较小值。 |
| `fsm.replan_rate`、`super_planner.replan_time_limit`、`replan_forward_dt` | 共用规划 YAML，10 Hz、0.12 s、0.15 s | 分别是重规划请求频率、求解预算和轨迹接续前视时间。用 Orin 实测耗时及 PVA 下发间隔核对接续余量。 |
| 实际起飞质量、`PSC_*`、`ATC_*`、`EK3_SRCn_*`、`VISO_DELAY_MS` | 称量实机，并查看飞控的当前参数和 DataFlash。共用规划 YAML 的 `traj_opt.flatness.mass` 为 1.63 kg | 位置与姿态跟踪、EKF 定位源和外部导航延迟分别由真机飞控配置。仓库 `fcu_interface/params/` 存的是 SITL 参数。 |

LIO 和动捕的现场配置均可按需填写这三项。变量缺省或留空时，按共用 2 m/s 规划 YAML 取默认值。已有 `site.env` 中的显式值优先，例如旧文件里的 `REAL_SPEED_MPS=0.5` 仍按 0.5 m/s 规划。重新启动 `mission` 后，在本次 `planner_real.yaml` 的 `traj_opt.boundary` 核对有效值。

LIO 真机和 2 m/s SITL 共用中间航点的 0.36 m 到达判定、0.34/0.55 m 过点窗口和定位高度来源。真机任务由人工起飞后授权，终点按 0.25 m 到达公差和 0.30 m/s 收尾速度等待接管。现场任务高度、虚拟上下界和坐标标定来自现场配置，MAVLink 串口发送以真机的 20 Hz 配置运行。 [航点调度](../bridge_nodes/thin/planner_source_super.py) · [飞控桥接](../bridge_nodes/mavlink/bridge_node.py)

APM 由飞手在实际固件上调节。参考项包括 `WP_ACC`、`WP_JERK`、GUIDED 航向目标速率 `ATC_RATE_WPY_MAX`、航向加速度 `ATC_ACC_Y_MAX` 及航向 PID。历史 4 m/s SITL 的 `ATC_RATE_WPY_MAX=150°/s` 属于仿真飞控的参数覆盖。真机启动脚本只发送导航和任务指令。 [4 m/s SITL 飞控参考](../fcu_interface/params/guided_limits_pva_4ms_pos26_yaw150.parm) · [ArduPilot GUIDED 指令](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) · [ArduPilot Copter 参数](https://ardupilot.org/copter/docs/parameters.html)

[LIO 现场模板](../lio_real_deploy/site.env.example) · [动捕现场模板](../mocap_real_deploy/site.env.example) · [真机约束覆盖](../setup/real_session.py) · [SUPER 轨迹边界](../hku_super/config/super_planner_sitl_2ms.yaml) · [ArduPilot EKF 数据源](https://ardupilot.org/copter/docs/common-ekf-sources.html)

### MID-360 Super-LIO

飞行中的障碍来自 MID-360 实时扫描。Super-LIO 把去畸变世界系点云送到 `/lio/cloud_world`，ROG-Map 用 `/lio/odom` 的雷达原点做射线更新，用 `/lio/robo/odom` 的机体位姿移动局部地图。2 m/s 配置使用 `load_pcd_en: false` 和 `raycasting.enable: true`。 [实时建图配置](../hku_super/config/super_planner_sitl_2ms.yaml)

先看共用配置 `slam/config/livox_360.yaml`，再看真机覆盖 `slam/config/livox_360_real.yaml`。只给某台机器改参数时，可把默认真机覆盖文件另存一份，按相同 ROS YAML 结构添加需要覆盖的键，并在 LIO 的 `site.env` 里用 `REAL_LIO_CONFIG` 指向这份文件。 [共用配置](../slam/config/livox_360.yaml) · [真机覆盖](../slam/config/livox_360_real.yaml)

| 参数 | 当前真机值和来源 | 意义 |
| --- | --- | --- |
| `lio.sensor.voxel_fliter_size` | 共用，**0.20 m** | 匹配前降采样的体素边长，影响匹配点数、定位精度与每帧耗时。键名保留源码中的 `fliter` 拼写。 |
| `lio.hash_map.vox_resolution` | 共用，**0.25 m** | LIO 内部 OctVox 地图的索引体素边长，影响匹配邻域。 |
| `lio.sensor.filter_rate` | 共用，1 | MID-360 原始扫描点的取样步长。 |
| `lio.output.dense`、`lio.output.pub_step` | 共用，`true`、1 | 向 ROG-Map 发布匹配体素降采样之前的去畸变世界系扫描。每个有效处理帧都可发布，MID-360 常见约 10 Hz。 |
| `lio.extrinsic.odom_robo`、`lio.extrinsic.lidar_imu` | 真机覆盖。默认沿用 45° 下视，安装平移与旋转以文件为起点 | 机体和雷达、IMU 之间的外参。换机架后按实际安装核对方向和杆臂。 |
| `lio.sensor.lidar_type`、`lio.sensor.gravity_norm`、`lio.kf.level_with_launch_floor`、`lio.kf.track_level_floor` | 真机覆盖，1、9.7946 m/s²、`false`、`false` | 使用 MID-360 的 CustomMsg、当地重力和真实安装参数。真机启动器要求两项仿真地板校准开关关闭。 |

## 4. 台架到人工授权任务

| `REAL_STAGE` | 运行内容 | 检查项 |
| --- | --- | --- |
| `sensor` | MID-360 + Super-LIO，或 LYG 动捕 | 拆桨确认三轴、朝向、时间戳和掉线。用独立测量记录位置与高度误差。 |
| `nav` | 传感器加 ExternalNav，桥接飞控状态 | 拆桨确认只出现选定 FCU 的数据、导航融合和 EKF 健康。分别验证断流后飞控的响应。 |
| `mission` | 传感器、ExternalNav、SUPER 及待授权 PVA | 飞手人工起飞后，在开阔区域稳定进入 GUIDED 并悬停，再调用任务服务。 |

```bash
export ROS_DOMAIN_ID=31 ROS_LOCALHOST_ONLY=1
ros2 service call /real/start_mission std_srvs/srv/Trigger '{}'
ros2 service call /real/stop_mission std_srvs/srv/Trigger '{}'
```

启动服务检查 FCU 已解锁、GUIDED、在空中，EKF 和局部位置新鲜，外部导航新鲜，ROG-Map 在 0.50 s 内实际融合了点云，且两种位置对齐后水平差不超过 0.50 m、高度差不超过 0.25 m。开始前还要求距任务高度不超过 0.30 m，飞控速度不高于 0.30 m/s。比较值用于检查一致性。若飞控正在融合这一路定位，仍须独立测量才能得知真实误差。桥只发触发之后的新鲜 PVA，名义发送 20 Hz。PVA、定位或地图更新过期、模式退出、主动停发或任务结束会锁止 PVA，下一次任务需重启。停发时飞控可能保留最后的 Guided 位置目标；飞手通过预验证的飞控模式接管。启动器的任务流程从人工悬停开始，到飞手接管结束。 [任务检查](../bridge_nodes/mavlink/real_gate.py) · [ArduPilot Guided](https://ardupilot.org/copter/docs/ac2_guidedmode.html) · [EKF 失效保护](https://ardupilot.org/copter/docs/common-ekf-inav-failsafe.html)

## 仿真专用组件

| SITL 专用 | 真机对应项 |
| --- | --- |
| MID-360 虚拟射线、虚拟 IMU、SITL tap 和 DataFlash SIM2 真值 | 真实传感器输入，测距或动捕做独立对照 |
| 固定地理原点、仿真 `calib/calib.json`、已知水平地板校平与地板跟踪 | 场地标定、实测高度基准、实飞记录 |
| 自启动的解锁、起飞、降落监督器，以及读取真值的仿真围栏 | 人工起降和接管，使用现场飞控的模式与围栏设置 |
| 1.63 kg 模型、仿真 `PSC_*`/`ATC_*` 参数、60 ms 倾角前馈与解锁跳检 | 与实机质量、桨径及推重比匹配的增益、限制和正常解锁检查 |
| 本机 TCP 的百赫兹 PVA/ExternalNav 请求与厘米级真值评分 | 实际串口带宽、时延、制动距离和独立净空测量 |

初次联调保留传感器录包、`nav.csv`、`wire.csv`、下发 PVA 和 FCU DataFlash。用宽间距软障碍检验绕行和人工接管，再根据实测净空、跟踪与制动调整参数。当前已经在 WSL 构建两套 ROS 工作区，并用旧 LYG 消息定义验证数据回环。Orin NX、MID-360、LYG 摄像头和真实飞控的联调及实飞仍待验证。 [仿真机体参数](../fcu_interface/params/guided_limits_pva_2ms_pos22.parm) · [SITL 前馈补丁](../sim/patches/ardupilot-guided-tilt-lead.patch)
