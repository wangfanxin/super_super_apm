# 故障排查（部署 + 飞行）

按"症状 → 原因 → 处理"排列。飞行相关的问题，**先 `bash scripts/clean_harness.sh` 再重飞**是通用第一步。

## 0. 快速自检

```bash
bash scripts/verify_install.sh    # 依赖/路径/构建产物/tap/静态门禁
bash scripts/clean_harness.sh
ps -eo pid,args | grep -E "arducopter|super_lio|fsm_node|fly_hex2" | grep -v grep   # 应为空
```

## 1. 环境/构建

| 症状 | 处理 |
|---|---|
| `ros2: command not found` / `ROS_DISTRO` 为空 | 安装 ROS 2 Humble 后 `. /opt/ros/humble/setup.bash`；`setup/env.sh` 只自动 source 已安装的 humble |
| `colcon: command not found` | `sudo apt install python3-colcon-common-extensions` |
| `setup/build.sh` 报找不到 `super_planner`/`super_lio` | 确认仓库完整（`hku_super/`、`slam/` 存在）；先 `bash scripts/select_ros_version.sh ROS2` |
| 构建正常但运行时找不到 `fsm_node` | `setup/build.sh` 未跑或失败；看 `$WS_SUPER/install/super_planner/lib/super_planner/fsm_node` |
| ArduPilot `waf` 报错 | 确认 `setup/fetch_ardupilot.sh` 的 commit 与 PINS.env 一致；`git -C "$ARDUPILOT_ROOT" status` |
| 没有 `tap.csv` | 默认真值源是 SIM_STATE（`sim/src/sim_state_recv.py`，`TRUTH_SRC=simstate`）：检查该进程日志；legacy tap 才需要补丁，见 [TRUTH-TAP.md](TRUTH-TAP.md) |

## 2. 起飞前被拦

| 症状 | 处理 |
|---|---|
| `frozen check failed` / `ABORT: 地图或航点变了` | 主图被改：`git checkout -- sim/worlds/forest_hex12.yaml`；不要改冻结地图 |
| `check_static FAIL` | 按输出修；常见是 SUPER 补丁未应用（`bash scripts/check_static.sh` 会列） |
| `单飞锁被占` / `my own sortie is still flying` | 上一套仿真未退干净：`bash scripts/clean_harness.sh`；必要时 `pkill -9 -f fly_hex2` |
| 端口被占用（MAVLink/UDP） | 同上清理残留；SITL 默认端口见 `scripts/run-mission.sh` 的 `TAP/MAV` 变量 |

## 3. 飞行中/后

| 症状 | 原因 | 处理 |
|---|---|---|
| `[FAIL] H6 the LiDAR simulator kept its scan budget` | 主机被抢占（WSL VM 卡 1–2 s），雷达单帧超预算 | 该趟**作废**；关闭 Windows 侧负载/更新/杀毒，重飞 |
| `ABORT: THE ESTIMATOR FEED IS STALE … 1.58 s` | LIO 采样超时（主机卡顿、LIO 崩溃或通信卡） | `clean_harness.sh` 后重飞；连续出现检查主机负载与 `super_lio` 日志 |
| `ABORT: geofence` | 真值超出 `GEOFENCE_M`（默认 13 m） | 长距离地图需显式放大 `GEOFENCE_M`；主图保持默认 |
| 参考/轨迹停住、`Path search failed with [TIME_OUT]` | A* 局部网格/地图范围不足（长腿/大图常见），或 `astar_time_limit` 太小 | 诊断图可换配置（`map_size`/`map_sliding`/`astar_time_limit`）；主图不要改，换回标准腿长 |
| `start deeply occupied` / `PlanFromRest failed` | 当前位姿在膨胀地图内（贴墙/贴柱） | 重新规划会在几步后自愈；持续出现说明参考贴柱，检查净空调速参数 |
| 航点一直不到（W1/W1b FAIL） | 到达判据/位置增益/切弯 | 检查 `ARRIVE_M`、`PASS_BY_M`、位置增益；**不要**用"过点即算"掩盖切弯 |
| 过冲（速度超过指令） | 外环位置环追赶 + PVA 前馈/限幅失配 | 见 internal/ 的过冲分析；交付参数不要随意改位置增益 |
| 任务"提前结束"但没到终点 | 历史上 leg timeout 曾被当完成（已修：默认推进语义只在旧臂；诊断臂可 retry/fail） | 看 `fcu_client.log` 的 `LEG … TIMEOUT/TOUR COMPLETE/TOUR FAILED` |

## 4. 数据/评分

| 症状 | 处理 |
|---|---|
| `accept.py` 报缺文件 | 录制不完整（该趟可能 H6 失败/中断）；重飞 |
| 指标与交付证据差一个量级 | 先确认地图/配置/参数与 [CONFIG.md](CONFIG.md) 的交付配方一致；再看 loc/trk 分解 |
| 出图脚本说 "no figures matched tag" | 先确认 `.runs/missionA-<tag>` 存在（`LIO_LOGS` 指向正确） |
| 图像字体告警 | `scripts/_figfont.py` 会处理；缺中文字体不影响数据 |

## 5. 清理

```bash
bash scripts/clean_harness.sh                 # 进程 + DDS 共享内存 + 孤儿节点
du -sh .runs .build                           # 录制/构建占用
# 交付只保留最好的数据；其余录制可删（保留策略见 docs/EVIDENCE.md）
```
