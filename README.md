# SUPER + Super-LIO + ArduPilot SITL

在 Ubuntu/WSL2 上运行带 LiDAR 惯性定位的多旋翼避障仿真。默认任务是 2 m/s 档、2.00 m 规划高度的密柱六边形，覆盖起飞、连续航点和降落。当前六边形同配置两次通过 8/8 航点及零接触，最小真值净空分别为 3.12 cm 和 2.21 cm。100 m 密柱直道可运行，已有两趟接触记录，验收状态见[验证文档](docs/VALIDATION.md)。

| 文档 | 内容 |
| --- | --- |
| [部署与使用（本页）](README.md) | 从克隆到构建、飞行、看图 |
| [链路与版本差异](docs/ARCHITECTURE.md) | 完整闭环图、话题、频率、重要参数及相对原始 Git 的改动 |
| [地图与验收](docs/VALIDATION.md) | 重飞与出图命令、地图生成、评分口径、实测结果 |
| [真机迁移](docs/HARDWARE.md) | 传感器标定、ExternalNav、链路延时、失效保护和分阶段验证 |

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
make demo TAG=hex-repeat
make fly WORLD=corridor8x100_dense.yaml TAG=line
make evidence TAG=hex-01-01
```

`make fly` 默认飞一圈六边形，`make demo` 用同一配置飞两趟。每趟在 `.runs/missionA-<tag>-NN-AA/` 保存原始记录、评分、运行时地图和规划配置。打开 `figures/index.html` 查看 11 张图。图中同时有实际下发的规划参考、实飞真值和名义航点直连。批量运行及各地图的结果见[验证文档](docs/VALIDATION.md)。

## 4. 路径与排查

| 情况 | 检查方式 |
| --- | --- |
| 新终端找不到 ROS 或 Python 依赖 | 重新 source ROS 与 `.build/venv/bin/activate`，再运行 `make verify`。 |
| 需要改构建和日志位置 | 在新终端导出 `WS_SUPER`、`LIO_WS`、`ARDUPILOT_ROOT`、`LIO_LOGS`，或写入 Git 忽略的 `setup/runtime.env`。使用同一组路径执行构建与飞行。 |
| 更换 ROS 或更改编译器 | 使用新的工作区路径重新执行 `make deploy`，避免沿用旧 CMake 缓存。 |
| 下载或构建失败 | 查阅 `make deploy` 当时的报错。原生 SITL 的 waf 明细见 `$ARDUPILOT_ROOT/build/sitl-native.log`。 |
| 飞行中断或评分失败 | 保留运行目录，先看 `score.json`、`manifest.json` 与 `figures/index.html`，再看 `traj.log`、`lio.log`、`sitl.log` 和 `fcu_client.log`。 |

改动飞行链路时应执行 `make check` 并保存对应的 SITL 评分。机器本地配置、二进制、录包和飞行图进入构建或运行目录。真实飞控接入前，按照[真机迁移与验收](docs/HARDWARE.md)重新验证。
