# 真机部署与验收

| 部署目录 | 定位与障碍输入 | 传感器接口与约定 |
| --- | --- | --- |
| [lio_real_deploy](../lio_real_deploy/run.sh) | MID-360 点云和内置 IMU → Super-LIO → 机体里程计与去畸变世界系点云 → ROG-Map | `/lio/robo/odom`、`/lio/cloud_world`，以及旧机架的 MID-360 安装与 IMU 配置起点 |
| [mocap_real_deploy](../mocap_real_deploy/run.sh) | LYG 动捕刚体 → 机体里程计；已登记的障碍标记 → 静态球形点云 → ROG-Map | LuMoSDK 的 TCP/ZeroMQ 数据、刚体 ID、旧 MAVLink 发送脚本的轴向约定 |

两条链路共用 SUPER、ROG-Map 和 MAVLink 桥。动捕可独立运行，无需接 MID-360。旧 EGO 规划器、起飞脚本和两个旧 MAVLink 发送程序无需启动。工程保留 `MODE=sim` 用于已验证的 2 m/s SITL。[架构](ARCHITECTURE.md) · [仿真记录](VALIDATION.md)

## 1. 在 Orin NX 构建

旧机使用 JetPack 6、Ubuntu 22.04 和 ROS 2 Humble。在新 Orin NX 上使用同一系统组合时，按 README 把 `ros_distro` 设为 `humble`，在 Orin 本机克隆仓库并创建带 ROS 系统包的 venv。完成通用依赖和 `requirements.txt` 安装后，按下面的模式构建。部署使用本仓库、系统依赖和现场配置，无需从旧工作区复制任何文件。 [README 环境准备](../README.md#1-准备-ubuntu-和-ros-2) · [NVIDIA JetPack](https://developer.nvidia.com/embedded/jetpack-sdk-623) · [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

LIO 构建自动下载并编译固定版本的 Livox-SDK2，随同 MID-360 驱动、Super-LIO 和 SUPER 一起部署。SDK 默认安装到仓库的 `.build/real/livox-sdk2/install`，驱动直接使用其中的共享库。SDK 的构建与安装均以普通用户权限完成。 [版本锁定](../PINS.env) · [构建脚本](../setup/build.sh)

```bash
make deploy MODE=real REAL_SOURCE=lio
```

动捕模式构建 SUPER 和控制消息。Orin 端接收器和 LYG 消息定义在 `mocap_real_deploy/lyg_odometry.py`，ZeroMQ 和 Protobuf 由仓库根目录的 `requirements.txt` 安装。现场 LYG 工作站负责启动动捕软件并开放数据发布。

```bash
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
- **LYG 动捕**。在动捕工作站启用 LuMoSDK 的 ZeroMQ TCP 数据发布并开启刚体跟踪。`MOCAP_HOST` 填工作站的 IP 或主机名，默认端口 6868，`MOCAP_RIGID_ID` 按现场刚体编号填写。接收器使用刚体位置、跟踪标志和欧拉角，向 `/real/mocap/odom` 发布米制位置与 FLU 机体速度。时间戳用 Orin 的接收时间。先用 `sensor` 阶段验证话题、轴向、采样频率和网络抖动。 [现场模板](../mocap_real_deploy/site.env.example) · [LYG 适配器](../mocap_real_deploy/lyg_odometry.py)
- **动捕障碍**。执行任务时 `MOCAP_OBSTACLES` 必须指向 `[{"id": 2, "radius_m": 0.25}]` 这类 JSON。为每个实际障碍填刚体 ID 和包住其实体的半径，并把标记刚体原点设在障碍中心。`/real/mocap/cloud` 约 10 Hz 发布这些球，ROG-Map 登记占据且关闭射线清除。未登记的墙、柱和人员不在这张地图里。声明的标记丢失时，里程计和地图都暂停；障碍标记偏离初始化位置超过 5 cm 时，两路锁止至重启。 [障碍清单示例](../mocap_real_deploy/obstacles.example.json)

```bash
make verify MODE=real REAL_SOURCE=lio
make run MODE=real REAL_SOURCE=lio
# LYG 动捕选用下列命令，切换前先退出前一套。
make verify MODE=real REAL_SOURCE=mocap
make run MODE=real REAL_SOURCE=mocap
```

`make verify` 或 `bash <目录>/run.sh --check` 检查当前阶段的配置与运行依赖。串口模式还检查当前账号的读写权限，现场按设备权限配置相应用户组。发布端连通性由运行中的 `sensor` 阶段验证。ROS 默认使用该 Orin 的本机域 31，日志在 `.runs/real/`。从另一终端看话题和调服务时，使用同一 ROS 环境，并导出 `ROS_DOMAIN_ID=31 ROS_LOCALHOST_ONLY=1`。如果现场 `REAL_ROS_DOMAIN_ID` 有改动，用同一个值。可用 `REAL_ENV=/path/to/site.env` 指定现场配置。

动捕发布端重启导致帧号回退时，接收器等至少 0.50 s，再用两帧新数据恢复里程计。障碍锚点沿用会话内的初始位置。任务飞行中的定位过期仍由任务门禁处理，恢复任务前按场地流程重新联调与授权。

### Super-LIO 配置对照

旧值来自 LYG 工作区实机启动文件 `Livox_mid360.py` 加载的 `src/Super-LIO/src/super_lio/config/livox_360.yaml`。表格比较的是雷达定位链路。当前纯动捕模式的定位来自 LYG 里程计。

| 参数 | 旧工作区的 MID-360 实机 | 当前仿真与默认真机 LIO | 作用 |
| --- | --- | --- | --- |
| `lio.sensor.voxel_fliter_size` | 0.50 m | 0.20 m | 匹配点云的体素降采样边长 |
| `lio.hash_map.vox_resolution` | 0.50 m | 0.25 m | LIO 内部 OctVox 邻域索引分辨率 |
| `lio.sensor.filter_rate` | 3 | 1 | MID-360 扫描点的采样步长 |
| `lio.output.dense` | `true` | `true` | 输出保留预处理后、匹配降采样前的去畸变扫描点 |
| `lio.output.pub_step` | 1 | 1 | 每帧有效扫描都可发布，随扫描频率约 10 Hz |

ROG-Map 在规划侧单独建立 0.05 m 占据网格和 0.10 m 膨胀网格，`inflation_step=1`。它用输入点云更新规划地图。LIO 匹配体素和 OctVox 索引用于定位内部处理。 [规划配置](../hku_super/config/super_planner_sitl_2ms.yaml) · [点云输出链路](ARCHITECTURE.md)

### Orin NX 实时性核对

Super-LIO 论文在 Orin NX 上以原速回放。抽样步长为 3，匹配体素和地图体素均为 0.50 m。其表 III 中 MID-360 自采序列的平均单帧处理时间为 7.17 ms，七组数据的平均值为 10.47 ms。这些数字只覆盖定位模块。当前配置用步长 1、0.20 m 匹配体素和 0.25 m OctVox，并向 ROG-Map 发布密集点云。 [Super-LIO 论文，第 IV 节](https://arxiv.org/pdf/2509.05723) · [LIO 配置](../slam/config/livox_360.yaml)

真机沿用 SUPER 的 10 Hz 重规划请求、120 ms 求解预算和 150 ms 拼接前视。默认速度、加速度和 jerk 上限分别为 0.50 m/s、1.0 m/s²、2.0 m/s³，机体半径按现场填写。WSL 的 4 m/s 密柱回归记录过 705–756 ms 的重规划尾延迟。真机省去射线仿真和 SITL 动力学计算，仍有传感器、ROS 和飞控链路的延迟。当前密柱任务在 Orin NX 上的端到端时延尚未测量。 [真机配置生成](../setup/real_session.py) · [WSL 计时和失败记录](VALIDATION.md#4-ms-密柱回归)

在 WSL 的 2 m/s 择优回归（六边形，种子 `20261255`）中，轨迹采样比较的 P95 是 3.1 µs，择优准备放弃候选时的旧轨迹净空复查 P95 是 2.48 ms，最大 5.23 ms。`TRAJ-PREFERENCE` 日志分别报告两项，可以在 Orin 上复测。 [择优规则](ARCHITECTURE.md#地图过点和净空)

板上回放可使用同一份 MID-360 与 IMU 录包，记录 JetPack、功耗档、温度及启用的 CPU 核数。分别测 LIO 扫描处理、扫描到地图实际融合和重规划全过程的 P50、P95、P99 与最大耗时，并核对地图丢帧和 PVA 下发间隔。记录长尾时对应的地图、速度和障碍物，有助于判断制动前还有多少反应距离。 [NVIDIA 功耗与时钟表](https://docs.nvidia.com/jetson/archives/r36.5/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html)

## 3. 坐标、高度与 ExternalNav

`nav` 阶段加入 MAVLink 桥。填写 `FCU_LINK`（优先稳定的 `/dev/serial/by-id/...`）、所用口的 `FCU_BAUD` 和实际 `FCU_SYSID`。旧工作区有 921600 的串口记录，部署要以这台板卡和对应端口设置为准。端口使用 MAVLink 2，停掉旧 ExternalNav 发送程序，由同一个桥发 MAVLink `ODOMETRY` #331。发送循环上限 20 Hz，每个新样本最多发一次，所以实际可低于 20 Hz。导航质量字段用 0 表示未知。飞控源选择、原点和延迟保持为现场设置，在飞控上核对当前 EKF 源组和 `VISO_DELAY_MS`。无 GNSS 时分别确认 EKF 原点、Home 与任务的局部原点。 [MAVLink 桥](../bridge_nodes/mavlink/bridge_node.py) · [ArduPilot ExternalNav](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html) · [EKF 数据源](https://ardupilot.org/copter/docs/common-ekf-sources.html)

- **机体与现场坐标**。用 [标定模板](../setup/real_calibration.example.json) 写出 `REAL_CALIB`。它用 `p_W = R_WL p_L + t_WL` 把定位/规划局部系 L 换到飞控局部 ENU 系 W。两系均向上，仅标定水平旋转和三轴平移，速度及加速度只旋转。台架测正东向、正北向、升高和已知航向，核对 ODOMETRY、飞控局部位置与任务坐标。旧 LIO 的初始化朝向和动捕室的绝对轴向各自测一次。
- **规划高度**。真实 LIO 保留重力对齐，关闭 `level_with_launch_floor` 和 `track_level_floor`。地板斜、台阶、平台或观测退化时，固定水平面容易给出错误高度；真实 LIO 的 Z 仍会有漂移。动捕模式直接用刚体 Z。旧 LIO 飞控配置使用 ExternalNav 作高度源。飞控如果改用气压高度，变化发生在飞控 EKF，SUPER 与点云仍依赖定位源本身的 Z。现场用独立的测高或动捕做静置、已知升降和等高平移，分别记录原点偏差和随时间、路程变化的漂移；连续漂移需先定位，单次标定平移只能校正固定基准。
- **真实任务**。`mission` 阶段用 `WAYPOINTS` 或 `site.env` 的 `REAL_MISSION` 指定航点文件。格式与仿真一致。`mission.takeoff_alt` 在这个阶段是固定规划高度，单位 m，属于 FCU 局部 ENU，也用于判断准入悬停高度。不同航点采用同一 Z。`REAL_GROUND_L_M`、`REAL_CEILING_L_M` 属于定位 L 系，是 ROG-Map 的虚拟边界。地图以体素对齐上下界并在膨胀层额外留边，确认任务高度在有效走廊内。`REAL_ROBOT_RADIUS_M` 属于规划器机身包络，以实测旋翼外缘与误差预算填写。真机初始速度上限为 0.5 m/s，由 `REAL_SPEED_MPS` 设置。 [航点格式](../README.md#5-自定义航点) · [任务模板](../setup/real_mission.example.yaml) · [真机启动器](../setup/real_session.py)

估算机身半径时，从飞控参考点量到旋翼扫掠的最外缘。若完整外轮廓可包进以参考点为中心的 34 cm 正方形，旋翼几何半径上界为 `0.34 / √2 ≈ 0.240 m`。规划半径再计入定位、跟踪和地图离散误差，按实际机体和速度档验收。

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
