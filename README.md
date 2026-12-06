# SUPER + Super-LIO + ArduPilot

项目提供 Ubuntu/WSL2 避障仿真，以及 MID-360 LIO 和 LYG 动捕两套真机入口。SITL 默认在 2.00 m 高度飞密柱六边形，规划上限为 **4 m/s、6 m/s²、10 m/s³**。真机部署以 **2 m/s、5 m/s²、5 m/s³** 档为默认，MID-360 LIO 模式用实时雷达点云建图。 [地图与验收](docs/VALIDATION.md) · [真机调参速查](docs/HARDWARE.md#真机调参速查)

| 文档 | 内容 |
| --- | --- |
| [部署与使用（本页）](README.md) | 从克隆到构建、飞行、看图 |
| [链路与版本差异](docs/ARCHITECTURE.md) | 完整闭环图、话题、频率、重要参数及相对原始 Git 的改动 |
| [地图与验收](docs/VALIDATION.md) | 重飞与出图命令、地图生成、评分口径、实测结果 |
| [真机部署](docs/HARDWARE.md) · [真机调参速查](docs/HARDWARE.md#真机调参速查) | MID-360 和 LYG 动捕部署、现场标定、调参位置和验收 |

[飞行演示视频（MP4）](demo_video_fly.mp4)

## 仓库目录

```text
super_super_apm/
├── .github/
│   └── workflows/           GitHub Actions 检查
├── bridge_nodes/            定位、规划和飞控之间的 ROS 2 适配
│   ├── common/              坐标变换、障碍几何、航点读取与轨迹计算
│   ├── mavlink/             ExternalNav、PVA 下发和真机任务准入
│   ├── planner/             规划指令接口和其他规划器的适配代码
│   ├── supervisor/          SITL 起降和任务监督
│   └── thin/                SUPER 启动、连续航点调度和仿真辅助节点
├── calib/                   SITL 的 LIO 到任务坐标系标定
├── docs/                    架构、地图验收和真机部署
├── fcu_interface/
│   ├── msgs/                记录和适配所用的 ROS 2 消息
│   └── params/              SITL 飞控参数
├── hku_super/
│   ├── config/              SUPER 的 4 m/s 仿真默认档与 2 m/s 真机基线
│   ├── super_planner/       A*、安全走廊、MINCO 及轨迹切换
│   ├── rog_map/             局部占据图和膨胀层
│   ├── mars_uav_sim/         SUPER 所用的 ROS 2 轨迹消息
│   ├── mission_planner/     上游航点任务包和示例
│   └── patches/             SUPER 源码补丁与状态检查
├── lio_real_deploy/         MID-360 真机启动和现场配置模板
├── mocap_real_deploy/       LYG 动捕真机启动、里程计适配和障碍清单模板
├── scripts/                 SITL 启动、录包、地图生成、评分和图册
│   └── arms/                单趟和重复飞行入口
├── setup/                   依赖源码构建、运行环境和真机标定及任务模板
├── sim/
│   ├── src/                 虚拟 LiDAR/IMU、射线和仿真状态节点
│   ├── worlds/              六边形、矩形、100 m 直道和对照地图
│   ├── models/              1.63 kg SITL 机体模型
│   ├── pattern/             MID-360 仿真射线表
│   ├── patches/             ArduPilot SITL tap 与控制补丁
│   ├── rviz/                仿真和回放视图
│   └── legacy/              兼容的旧版 SITL 真值接口
├── slam/
│   ├── config/              共用的 Super-LIO 配置与 MID-360 真机覆盖项
│   ├── super_lio/           LiDAR/IMU 融合定位和去畸变点云
│   ├── livox_ros_driver2/    MID-360 ROS 2 驱动和消息定义
│   └── basic/               Super-LIO 所用的基础库
├── tests/                   配置、地图、定位接口和 MAVLink 的无飞行检查
├── Makefile                 构建、运行、验收和出图命令
├── PINS.env                 外部源码与构建输入的版本锁定
├── requirements.txt        Python 依赖
├── .editorconfig            编辑器格式规则
├── .gitignore               Git 忽略规则
├── CITATION.cff             引用信息
├── demo_video_fly.mp4       飞行演示视频
├── VERSION                  发布版本
└── README.md                部署与使用说明
```

`.build/` 和 `.runs/` 默认保存本地构建产物与飞行记录。`setup/runtime.env` 和两个真机目录中的 `site.env` 保存本地配置。这些路径均由 Git 忽略。`.git/` 存放 Git 管理的本地版本库元数据。

## 1. 准备 Ubuntu 和 ROS 2

复验环境是 WSL2 Ubuntu 24.04 x86_64 与 ROS 2 Jazzy。建议将仓库放在 WSL 的 Linux 文件系统，例如 `~/super_super_apm`，构建和录制默认写在仓库内的 `.build`、`.runs`。脚本也识别 Ubuntu 22.04 的 ROS 2 Humble，本轮部署验收使用 Jazzy。

先完成 ROS 2 的 apt 源配置，再在同一个 Bash 会话中执行。 [Jazzy 官方安装](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [Humble 官方安装](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
ros_distro=jazzy
sudo apt update
sudo apt install -y \
  "ros-${ros_distro}-ros-base" "ros-${ros_distro}-pcl-ros" \
  "ros-${ros_distro}-pcl-conversions" "ros-${ros_distro}-ament-cmake-auto" \
  "ros-${ros_distro}-rosbag2-storage-default-plugins" \
  build-essential cmake git make pkg-config python3-venv \
  python3-colcon-common-extensions libeigen3-dev libpcl-dev libyaml-cpp-dev \
  libgoogle-glog-dev libgflags-dev libdw-dev python3-dev python3-empy \
  python3-future python3-lxml python3-pexpect python3-serial
source "/opt/ros/${ros_distro}/setup.bash"
```

## 2. 克隆并部署

```bash
git clone https://github.com/wangfanxin/super_super_apm.git
cd super_super_apm
python3 -m venv --system-site-packages .build/venv
source .build/venv/bin/activate
export PYTHONNOUSERSITE=1
python3 -m pip install -r requirements.txt
make deploy
make check
```

`make deploy` 先检查依赖，再下载固定的 ArduPilot 提交和其子模块，生成原生 SITL 及本项目的 tap 版本，构建两个 ROS 工作区并执行环境核查。重跑时复用已经符合版本和补丁签名的下载与构建。ROS 工作区分别包含 SUPER/ROG-Map 和 Super-LIO，仿真用的 MID-360 射线表随仓库提供。Waf 构建环境的官方说明见 [ArduPilot Linux 构建环境](https://ardupilot.org/dev/docs/building-setup-linux.html)。

`make verify` 可以单独检查锁定版本、SITL 补丁产物、ROS 节点和静态门禁。`make check` 不起飞，两个 ROS 工作区未就绪时会明确跳过依赖它们的集成探针。

## 3. 飞行与图册

```bash
make fly TAG=hex
SUPER_CONFIG=super_planner_sitl_2ms.yaml make fly TAG=hex-2ms
make demo TAG=hex-repeat
make fly WORLD=corridor8x100_dense.yaml TAG=line
make evidence TAG=hex-01-01
```

`make fly` 默认用 4 m/s 档飞一圈六边形，`make demo` 用同一配置飞两趟。每趟在 `.runs/missionA-<tag>-NN-AA/` 保存原始记录、评分、运行时地图和规划配置。打开 `figures/index.html` 查看 11 张图。图中同时有实际下发的规划参考、实飞真值和名义航点直连。批量运行及各地图的结果见[验证文档](docs/VALIDATION.md)。

## 4. 真机入口

在新 Orin NX 上按前两节准备 ROS 2 和 Python，安装 `requirements.txt` 后选择真机模式。两种入口都可从本仓库部署。

- `make deploy MODE=real REAL_SOURCE=lio` 构建 MID-360 驱动和 Super-LIO，并自动在 `.build/real/livox-sdk2` 中构建锁定的 Livox-SDK2。复制 `lio_real_deploy/site.env.example` 为 `site.env`，填写 `LIVOX_HOST_IP` 和 `LIVOX_LIDAR_IP`。
- `make deploy MODE=real REAL_SOURCE=mocap` 构建 LYG 动捕模式，接收器与所需的 Protobuf 定义均随仓库提供。复制 `mocap_real_deploy/site.env.example` 为 `site.env`，填写 `MOCAP_HOST`。

用相同的 `MODE`、`REAL_SOURCE` 执行 `make verify` 和 `make run`。默认先做传感器联调。构建依赖、现场标定与导航任务步骤见 [真机部署](docs/HARDWARE.md)。

## 5. 自定义航点

仿真与真机共用 `WAYPOINTS`，可在 Shell 脚本中设置成航点 YAML 路径。航点按文件顺序交给 SUPER，单位为米，顺序为东、北、上。`[E,N]` 自动补任务高度，写成 `[E,N,U]` 时每个 `U` 都要等于 `takeoff_alt`。

```yaml
mission:
  takeoff_alt: 2.0
  corners:
    - [0.8, 0.0]
    - [1.0, 0.8]
```

将文件保存为 `route.yaml` 后，可在同一个启动脚本中按运行模式调用。

```bash
MODE=sim                     # sim 或 real
REAL_SOURCE=lio              # 真机可选 lio 或 mocap
WAYPOINTS="$PWD/route.yaml"
make run MODE="$MODE" REAL_SOURCE="$REAL_SOURCE" WAYPOINTS="$WAYPOINTS"
```

仿真用 `WORLD` 选地图，并把原地图的障碍、边界和新航点一起归档为 `world_used.yaml`，评分和图册读取这份快照。真机在对应 `site.env` 设 `REAL_STAGE=mission`，按飞控本地 ENU 填航点。`WAYPOINTS` 优先于 `REAL_MISSION`，本次启动的固定航点记录在 `waypoints_used.yaml`，人工悬停授权后开始发布。更新航点文件后重新启动下一趟。 [场地标定与真机授权](docs/HARDWARE.md)

## 6. 路径与排查

| 情况 | 检查方式 |
| --- | --- |
| 新终端找不到 ROS 或 Python 依赖 | 重新 source ROS 与 `.build/venv/bin/activate`，再运行 `make verify`。 |
| 需要改构建和日志位置 | 在新终端导出 `WS_SUPER`、`LIO_WS`、`ARDUPILOT_ROOT`、`LIO_LOGS`，或写入 Git 忽略的 `setup/runtime.env`。使用同一组路径执行构建与飞行。 |
| 更换 ROS 或更改编译器 | 使用新的工作区路径重新执行 `make deploy`，避免沿用旧 CMake 缓存。 |
| 下载或构建失败 | 查阅 `make deploy` 当时的报错。原生 SITL 的 waf 明细见 `$ARDUPILOT_ROOT/build/sitl-native.log`。 |
| 飞行中断或评分失败 | 保留运行目录，先看 `score.json`、`manifest.json` 与 `figures/index.html`，再看 `traj.log`、`lio.log`、`sitl.log` 和 `fcu_client.log`。 |

改动飞行链路时应执行 `make check` 并保存对应的 SITL 评分。机器本地配置、二进制、录包和飞行图进入构建或运行目录。真实飞控接入前，按照[真机部署与验收](docs/HARDWARE.md)重新验证。

## 7. 4 m/s 零接触飞行图册

密柱六边形 SITL，地图种子 `20261255`。SUPER 规划速度上限 **4.0 m/s**，加速度上限 **6.0 m/s²**，jerk 上限 **10 m/s³**。本趟完成 **8/8 个航点并着陆**，Tap 和 DataFlash 均为 **零接触**，最小真值净空 **1.88 cm**，水平均速 **1.51 m/s**。

![六边形柱林的下发规划参考与仿真真值轨迹](docs/figures/sitl-4ms-seed20261255/01-map-and-route.png)

![两个真值记录均无接触的飞行机体净空](docs/figures/sitl-4ms-seed20261255/07-clearance.png)

<details>
<summary>展开其余 9 张图</summary>

![位置与高度](docs/figures/sitl-4ms-seed20261255/02-position-and-altitude.png)

![跟踪误差](docs/figures/sitl-4ms-seed20261255/03-tracking-error.png)

![速度和 PVA](docs/figures/sitl-4ms-seed20261255/04-velocity-and-pva.png)

![LIO 与飞控 EKF](docs/figures/sitl-4ms-seed20261255/05-lio-and-ekf.png)

![航点细节](docs/figures/sitl-4ms-seed20261255/06-waypoint-detail.png)

![飞行阶段耗时](docs/figures/sitl-4ms-seed20261255/08-phase-timing.png)

![障碍与膨胀](docs/figures/sitl-4ms-seed20261255/09-obstacle-inflation.png)

![分段柱体剖面](docs/figures/sitl-4ms-seed20261255/10-pillar-sections.png)

![机头朝向与地速方向](docs/figures/sitl-4ms-seed20261255/11-heading-and-course.png)

</details>
