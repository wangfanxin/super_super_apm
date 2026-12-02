# 真值来源（默认 SIM_STATE；legacy UDP tap 仅历史校验）

验收与误差分解需要一个**真值基准**（`tap.csv`：位置/速度/时间戳）。本项目提供两种来源，
**默认用的是第一种，不需要给 ArduPilot 打任何补丁**。

## 1. 默认：SITL `SIM_STATE`（`TRUTH_SRC=simstate`）

- 真值由 ArduPilot SITL 的 MAVLink `SIM_STATE`（消息 108）提供，`sim/src/sim_state_recv.py`
  在飞行时订阅并写成每趟的 `tap.csv`。
- 不修改 ArduPilot 源码 → 干净的上游 SITL（PINS.env 的 commit）即可复现。
- 时间基：`sim_state_recv.py` 会同时记录仿真时间与到达墙钟（历史分析里 `δ` 偏差约 20–66 ms，
  已包含在验收口径里）。

检查：

```bash
ls sim/src/sim_state_recv.py
grep -n "TRUTH_SRC" scripts/run-mission.sh | head -3     # 默认 TRUTH_SRC=simstate
```

## 2. Legacy：SITL UDP truth-tap 补丁（`TRUTH_SRC=tap` / `LEGACY_TAP=1`）

早期版本用"给 SITL 打补丁、UDP 发真值"的方式；现在只保留用于**历史数据/回归校验**：

- 补丁文件：`hku_super/patches/apm-0001-sitl-truth-tap.patch`（`sim/legacy/` 下另有一份历史副本）；
- 需要 `$ARDUPILOT_ROOT/build/sitl/bin/arducopter.tap-patched` 二进制；
- 安装（可选）：

```bash
bash setup/patch_ardupilot_tap.sh --build     # 打补丁并重建（会生成 arducopter.tap-patched 的补丁构建）
# 或手动：git -C "$ARDUPILOT_ROOT" apply <repo>/hku_super/patches/apm-0001-sitl-truth-tap.patch
#        cd "$ARDUPILOT_ROOT" && ./waf configure --board sitl && ./waf copter
```

飞行时显式指定：`TRUTH_SRC=tap bash scripts/arms/run_session.sh ...`（或 `LEGACY_TAP=1`）。

## 3. 对照

| 项 | 默认 SIM_STATE | legacy UDP tap |
|---|---|---|
| 需要改 ArduPilot 源码 | **否** | 是（打补丁 + 重建） |
| 每趟 `tap.csv` | 有（`sim_state_recv.py` 写） | 有（补丁 UDP 发出，`sim/legacy/truth_rx.py` 收） |
| accept.py 验收 | 可完整评分 | 可完整评分 |
| 推荐程度 | **默认/部署用这个** | 只用于历史复现与交叉校验 |

## 4. 常见问题

- **没有 tap.csv**：确认 `sim/src/sim_state_recv.py` 是否随 run-mission 启动、是否报错；
  检查 `$LIO_LOGS/missionA-*/sim_state*.log`。与 ArduPilot 补丁无关（默认路径不用补丁）。
- **想用 legacy tap 但提示 binary 不存在**：`bash setup/patch_ardupilot_tap.sh --build`。
- 两种真值在历史数据上对比过的偏差与处理，见 `docs/internal/FLIGHT-ANALYSIS.md`。
