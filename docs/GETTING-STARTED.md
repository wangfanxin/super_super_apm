# 部署指南（从零到第一次飞完并出图）

目标：在一台干净的 Ubuntu 22.04（推荐 WSL2）上，把本仓库从 clone 跑到"2 趟 2 m/s PVA 交付飞行 +
验收 + 全套图"。全程不需要真机、不需要联网模型服务，只有 ArduPilot 源码由脚本联网拉取。

预计时间：依赖安装 20–40 分钟（取决于网络），构建 5–10 分钟，首次飞行约 8 分钟。

---

## 0. 术语与整体流程

```
依赖安装 → 拉 ArduPilot + 打 tap 补丁 + 构建 → 构建 SUPER / Super-LIO → 环境自检
        → 静态门禁 → 飞 2 趟 → accept.py 验收 → 出图 → 看证据
```

每一趟的原始数据都在 `LIO_LOGS`（默认 `./.runs`）里的 `missionA-<tag>-NN-AA/` 目录，**自包含可复算**。

## 1. 系统与依赖

**推荐环境**：Windows 11 + WSL2（Ubuntu 22.04），仓库放在 WSL 原生盘（`~/`），不要放 `/mnt/c`（慢且
DDS 共享内存/文件锁行为差异大）。原生 Ubuntu 22.04 亦可。

```bash
# ROS 2 Humble（官方源安装后）
sudo apt update
sudo apt install -y ros-humble-desktop ros-humble-pcl-ros ros-humble-eigen3-cmake-module \
                    ros-humble-pcl-conversions libeigen3-dev libyaml-cpp-dev libpcl-dev
sudo apt install -y build-essential cmake git python3-pip python3-colcon-common-extensions \
                    wget curl pkg-config libeigen3-dev
pip3 install -r requirements.txt        # numpy, PyYAML, pymavlink, matplotlib
```

检查：

```bash
ros2 --version || echo $ROS_DISTRO     # 期望 humble
python3 -c "import numpy, yaml, pymavlink, matplotlib; print('python deps ok')"
```

## 2. 拿到代码并载入环境

```bash
git clone <this-repo> super_super_apm
cd super_super_apm
. setup/env.sh
```

`setup/env.sh` 是**唯一**知道路径的地方（`DSH_ROOT`、`WS_SUPER`、`LIO_WS`、`ARDUPILOT_ROOT`、
`LIO_LOGS`…）；所有脚本都可以从任意目录调用，内部会自己 source 它。
需要改路径时用环境变量覆盖，例如：

```bash
export ARDUPILOT_ROOT=/data/ardupilot
export LIO_LOGS=/data/runs
```

机器本地覆盖可写到 `setup/runtime.env`（已在 `.gitignore`，不会被提交）。

## 3. ArduPilot SITL（按 PINS.env 的 commit）

```bash
bash setup/fetch_ardupilot.sh            # 只 clone + checkout（约 1.5 GB）
bash setup/fetch_ardupilot.sh --build    # 加 --build：waf configure/copter 构建 SITL
```

**默认不需要给 SITL 打补丁**：真值来自 SITL 的 `SIM_STATE`，由 `sim/src/sim_state_recv.py` 写成每趟的
`tap.csv`（`TRUTH_SRC=simstate` 是默认值）。仓库另附一个 legacy UDP-tap 补丁，只用于历史校验
（`TRUTH_SRC=tap`，需要 `arducopter.tap-patched` 二进制），一般可以忽略：

```bash
# 可选（仅历史/校验用）：bash setup/patch_ardupilot_tap.sh --build
```

验证：

```bash
ls "$ARDUPILOT_ROOT/build/sitl/bin/arducopter"                          # SITL 已构建
ls sim/src/sim_state_recv.py                                             # 默认真值源（写 tap.csv）
```

## 4. 构建 SUPER 规划器与 Super-LIO

```bash
bash setup/build.sh            # 在 .build/ 下创建并构建 ws_super 与 lio_ws（Release）
# 只重建规划器可加： bash setup/build.sh --no-lio
```

验证：

```bash
ls .build/ws_super/install/setup.bash .build/lio_ws/install/setup.bash
ls .build/ws_super/install/super_planner/lib/super_planner/fsm_node
ls .build/lio_ws/install/super_lio/lib/super_lio/super_lio_node
```

> 规划器补丁（replan 预算、PVA tail 等）由仓库内置在源码里，`bash scripts/check_static.sh` 会断言它们
> 都在；重新构建不会丢。

## 5. 环境自检 + 无飞行门禁

```bash
bash scripts/verify_install.sh      # 依赖/路径/构建产物/tap/静态门禁 一站式检查
bash tests/run_all.sh               # 全量无飞行门禁（bash -n / py_compile / 单元测试 / 标准检查）
bash scripts/check_static.sh        # 冻结地图 + SPEC + 补丁断言（不过就不允许起飞）
```

任何一项 FAIL 都不要飞。`tests/run_all.sh --only-syntax` 是快速版（只做语法检查）。

## 6. 飞第一次（2 m/s PVA 交付版本）

**飞行期间不要操作 Windows 侧**（VM 抢占会让 LiDAR 实时性 H6 失效，该趟作废）。

```bash
bash scripts/clean_harness.sh       # 清残留进程/DDS 共享内存/孤儿节点（每次飞行前必做）
make demo                           # 2 趟，tag=demo；等价于下面的手动命令
```

手动等价（交付配方，和证据里的 pva16/pva25 完全一致）：

```bash
TAG_PREFIX=demo PVA=1 SORTIES=2 \
SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml \
CORNER_SPEED=0.45 REF_MAX_MPS=2.0 \
PVA_PARMS=$PWD/fcu_interface/params/guided_limits_pva_2ms_j60.parm \
CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh
```

产物：

```
.runs/missionA-demo-01-01/   # 第 1 趟
.runs/missionA-demo-02-01/   # 第 2 趟（同会话第二趟）
```

每趟结束后 H6 标签会打印 `[PASS]/[FAIL]`；**H6 FAIL 的趟按规则丢弃**，重飞（`make demo` 会重试）。

## 7. 验收与出图

```bash
# 15 行验收（分数表 + accept.json 归档）
bash scripts/run_accept.sh demo-01-01 sim/worlds/forest_hex12.yaml 2.0

# 误差分解
python3 scripts/truth_plan_split.py --tag demo-01-01

# 全套图（13 张 + contact sheet）
python3 scripts/plot_flight_topdown.py --tag demo-01-01 --world sim/worlds/forest_hex12.yaml --out figs/demo_topdown.png
python3 scripts/plot_flight_timeseries.py --tag demo-01-01 --out-prefix figs/demo_ts-
python3 scripts/plan_exec.py --tag demo-01-01 --fig figs/demo_planexec.png
python3 scripts/handover_audit.py --tag demo-01-01 --fig figs/demo_handover.png
python3 scripts/plot_corner_details.py --tag demo-01-01 --out-prefix figs/demo_corner
python3 scripts/plot_velocity_tracking.py --tag demo-01-01 --out figs/demo_velocity.png
python3 scripts/plot_clearance_map.py --tag demo-01-01 --outdir figs --out-prefix demo_clearance
python3 scripts/make_contact_sheet.py --tag demo-01-01 --out figs/demo_sheet.png
```

（`make evidence TAG=demo-01-01` 会调用 `scripts/render_evidence.sh` 统一出图。）

## 8. 对照交付证据

仓库内已有交付对的全套图与指标，见
[`docs/evidence/hex-2ms-delivery/INDEX.md`](evidence/hex-2ms-delivery/INDEX.md)。
自己的 demo 与它同配方、同地图，指标应在同一量级（truth-plan p90 ≤0.30、trk p90 ≤0.25、loc ≤0.12）。

## 9. 常见问题

先看 [docs/TROUBLESHOOTING.md](TROUBLESHOOTING.md)。最高频三条：

| 症状 | 处理 |
|---|---|
| `[FAIL] H6 the LiDAR simulator kept its scan budget` | 主机被抢占：关闭 Windows 侧重负载，重飞；该趟作废 |
| `ABORT: THE ESTIMATOR FEED IS STALE` | LIO 采样超时（同属主机卡顿或 LIO 崩溃）：`bash scripts/clean_harness.sh` 后重飞 |
| `frozen check failed` / `check_static FAIL` | 不要飞：按输出修回冻结地图/补丁状态（见 `scripts/check_frozen.py`、`scripts/check_static.sh`） |

## 10. 卸载/清理

```bash
bash scripts/clean_harness.sh        # 清进程与 DDS 共享内存
# 产物：.build/（两个工作区+ArduPilot）、.runs/（录制）、figs/
# 只清录制：rm -rf .runs/missionA-*
```
