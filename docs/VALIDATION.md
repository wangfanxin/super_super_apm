# SITL 地图、验收与复现

交付用例是 `forest_hex20_dense.yaml` 的 **2 m/s 六边形密柱环线**。飞行入口使用同一个 SUPER 配置、1.63 kg 仿真机体和 LIO 外部导航。100 m 密柱直道是单独的避障回归用例，也生成评分和图册。

## 重飞与无飞行检查

按 [README](../README.md) 完成构建。为每个会话使用新标签，便于保留相同设置的两次结果。

```bash
make verify
make check
bash scripts/check_static.sh

make demo TAG=hex-verify
make fly WORLD=forest_hex20_dense.yaml TAG=hex-single
make fly WORLD=forest_rect14x10_dense.yaml TAG=rect-check
LEG_TIMEOUT_S=105 TIMEOUT_S=240 make fly WORLD=corridor8x100_dense.yaml TAG=line-check
```

`make demo` 在默认六边形上依次飞两趟，`make fly` 飞一趟。构建完成后重跑 `make check`，让 rosbag2 到 CSV 的无飞行探针使用已安装的 ROS 消息和工作区。静态检查会核对冻结输入、任务几何和已构建 SUPER 使用的补丁。SITL 评分另查无中止、有 LIO 与实发参考、飞行段实时因子在 **0.98–1.02** 内、LiDAR 计划扫描记录完整、单帧最长 **100 ms**、跳帧至多 **20**。落地和几何均合格才算任务通过。

## 地图与柱体

| 地图 | 用例 | 柱数 |
| --- | --- | ---: |
| `forest_hex20_dense.yaml` | 10 m 半径六边形，从中心入环，绕一圈 | 513 |
| `forest_rect14x10_dense.yaml` | 14 m × 10 m 矩形密柱 | 531 |
| `corridor8x100_dense.yaml` | 8 m 宽、100 m 航段的密柱直道 | 824 |
| `corridor8x100_dense_narrow.yaml` | 同一张密柱直道的兼容名称 | 824 |
| `corridor8x100_features.yaml` | 中心开放、侧面有分段柱的直道对照 | 191 |
| `corridor8x100.yaml` | 同柱位的开放直道对照 | 191 |

密图以 **1 m × 1 m** 单元为基础，在起飞点和任务角点各自的 **3 × 3** 格保护区之外，每个合资格格保留一根柱。种子决定柱心、朝向和分段轮廓。每根分段柱按 **0.50 m** 的高度间隔改变矩形截面，每条边使用 **0.15 m** 或 **0.25 m**。直道航段从 ENU `(0, 2, 2)` 到 `(0, 102, 2)`，中间无补点，密柱版中心线有实体障碍。地图生成器的几何检查用于确认障碍、空间连通性和旁路条件。实际飞行由在线 LiDAR 地图和 SUPER 求解。

```bash
python3 scripts/make_validation_worlds.py --world forest_hex20_dense.yaml --seed 42
make fly WORLD=forest_hex20_dense_seed42.yaml TAG=hex-seed42
```

显式指定 `--seed` 会另存 `_seed42.yaml` 等文件。省略种子按发布配置生成，已有同名文件会被改写。新密图种子需要另验，冻结地图 `forest_hex12.yaml` 是旧配置对照。

## 评分与图册

默认每个运行目录是 `.runs/missionA-<标签>-<趟次>-<尝试>/`，也能用 `LIO_LOGS` 指定输出位置。每次保留 `world_used.yaml`、`planner_used.yaml` 和带输入摘要的 `manifest.json`，复算时使用飞行实际存档的世界。重算和重新出图的命令如下。

```bash
. setup/env.sh
run="$LIO_LOGS/missionA-hex-verify-01-01"
python3 scripts/score_sitl.py --run "$run" --world "$run/world_used.yaml" \
  --body-radius 0.225 --json "$run/score.json"
python3 scripts/plot_sitl.py --run "$run" --world "$run/world_used.yaml"
```

- **航点与着陆**。按真实轨迹先后经过各任务航点的 **0.50 m** 球形范围判定，起飞点也计入任务。行程结束后还需确认 LAND 和飞控解除武装。
- **净空与接触**。使用 `tap.csv` 真值，按柱体有限高度、围墙和天花板算有符号机体净空，评分包络半径 **0.225 m**。净空小于或等于零计为一个接触样本，同一次持续接触可覆盖多个样本。同时以 `flight.BIN` 的 `SIM2` 和独立飞控时钟复核接触及航点。图上的 **0.10 m** 地图膨胀和规划器 **0.25 m** 机体检查各有用途。
- **速度**。`score.json` 的 `path.midleg_speed_descending_mps` 将真值水平速度从快到慢排序，以 `peak` 和最快 **10%／50%／90%** 样本的最低速度报告。航段两端按 `min(0.75 m, 航段长度的 20%)` 排除，垂直起飞段不计入。命令速度档 **2 m/s** 表示规划上限，惯性与跟踪过冲会让实飞个别峰值略高。
- **图册**。分段柱密图默认生成 **11 张图**，入口为 `figures/index.html`。航迹总图、角点细节和机体净空图同时显示下发参考和真值。净空图用红色标出接触，障碍膨胀图给出目标高度平面的障碍与净空分布。角点细节标记实际换点，覆盖评分命中与换点前后。普通非分段地图不产生柱体剖面图。

`score.json` 的 `status` 可为 `pass`、`fail` 或 `insufficient_data`。自动入口把两个真值记录、地图快照和运行清单都列为必要产物。有接触的趟次仍保留图册和评分，便于定位接触点。

## 发布前实测记录

以下记录使用同一 **2 m/s** 档和 **0.10 m** 地图膨胀。六边形基线是同一张 0.15／0.25 m 分段地图在角点修复前的对照，便于单独衡量角点改动。Git 原始版本的代码差异见 [系统架构](ARCHITECTURE.md)。

| 用例 | 航点 | 最小真值净空 | Tap／DataFlash 接触样本 | 起飞至交接 LAND | 航段中段最快 10%／50%／90% 的最低速度 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 六边形角点修复前 `sections15-25-hex` | 8/8 | +1.04 cm | 0／0 | 64.68 s | 1.98／1.81／0.99 m/s |
| 六边形修复后 `corner-progress` | 8/8 | **+3.12 cm** | **0／0** | 61.04 s | 1.99／1.73／1.04 m/s |
| 六边形相同设置复验 `corner-progress-repeat` | 8/8 | **+2.21 cm** | **0／0** | 69.71 s | 2.00／1.82／1.11 m/s |
| 100 m 密柱 `sections15-25-line` | 3/3 | **−5.34 cm** | 1072／357 | 83.70 s | 1.97／1.55／0.86 m/s |
| 100 m 密柱复验 `sections15-25-line-retry` | 3/3 | **−2.22 cm** | 175／59 | 84.47 s | 1.99／1.69／0.65 m/s |

六边形旧轨迹在西北角和东南角各有一个闭环，东角换点后沿下一段方向回退约 **0.106 m**。两趟修复版按实际换点时刻对齐，六个角点的实发参考和实飞轨迹均未检出闭环，换点后的实飞反向位移最多约 **1 mm**。复验西南角有一次短时保护性减速，接到通过净空检查的新参考后继续。

独立克隆部署另在 WSL2/Jazzy 下从源码构建两个 ROS 工作区和 ArduPilot SITL，依赖源使用相同锁定提交的本地缓存。首次默认飞行到达 6/8 航点，SUPER 在第 7 点前持续拒绝无法验证安全停车尾段的候选，任务超时后结束并降落，全程零接触。以相同地图、标定、机体和规划配置重飞后到达 8/8、零接触，最小真值净空 **+2.57 cm**。这个回合表明部署可运行，也记录了地图更新与重规划仍可能影响单趟完成率。

100 m 两趟是缩柱后的最近实测，使用角点修复前的软件。两趟均到终点并完成着陆。Tap 和 DataFlash 都记录了接触，该地图的零接触验收尚未通过。矩形和新随机种子也需各自飞行验收。历史图册可从旧提交查找，当前飞行图和原始录制由本地重跑生成。
