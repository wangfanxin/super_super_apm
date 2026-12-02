# 飞行指南（两趟协议 / H6 / 验收 / 出图 / 主机卫生）

本项目所有结论都来自**可复算的飞行录制**，因此飞行流程本身就是交付的一部分。照本文做即可复现。

## 1. 硬性规则

1. **只飞 SITL**，不飞真机。
2. 一次会话 = **2 趟**（`SORTIES=2`），两趟同臂同地图，验证可重复性。
3. **WARMUP=0**：不做预热飞行。
4. **H6 失效即作废**：LiDAR 仿真单帧超预算（主机被抢占 1–2 s 就会发生）的趟不计入任何结论，
   重飞即可；不要试图"修数字"。
5. **飞行期间主机静默**：Windows 侧不要跑重负载/更新/杀毒扫描；WSL 侧不要同时跑构建、出图、
   批量分析。只在等待时使用 `sleep`。
6. 冻结地图/航点禁止修改（`scripts/check_frozen.py` 会拦）。

## 2. 每次飞行前的检查清单

```bash
bash scripts/clean_harness.sh        # 清残留 arducopter/super_lio/fsm_node/DDS 共享内存
ps -eo pid,args | grep -E "arducopter|super_lio|fsm_node|fly_hex2" | grep -v grep   # 必须为空
bash scripts/check_static.sh         # 冻结+补丁+SPEC（必须 PASS）
free -g && uptime                    # 看内存与负载；负载高时不要飞
```

## 3. 2 m/s PVA 交付会话（推荐）

```bash
TAG_PREFIX=demo PVA=1 SORTIES=2 \
SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml \
CORNER_SPEED=0.45 REF_MAX_MPS=2.0 \
PVA_PARMS=$PWD/fcu_interface/params/guided_limits_pva_2ms_j60.parm \
CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh            # = make demo
```

产物：`.runs/missionA-demo-01-01/`、`.runs/missionA-demo-02-01/`（若 H6 失效会自动重试，
最终目录后缀 `-02` 等表示第几次尝试）。

## 4. 判定与评分

```bash
# 15 行验收（H1–H6, W0–W6）+ 归档 accept.json
bash scripts/run_accept.sh demo-01-01 sim/worlds/forest_hex12.yaml 2.0

# 误差分解（truth vs plan：abs/along/cross/corner/loc/trk/w2）
python3 scripts/truth_plan_split.py --tag demo-01-01

# 过冲普查（v_fcu 超过指令的事件计数/峰值）
python3 scripts/overshoot_census.py --tag demo-01-01
```

只采纳 **H6 PASS** 且**全部 15 行 PASS** 的趟；"行"的判据见 [ACCEPTANCE.md](ACCEPTANCE.md)。

## 5. 出全套图（13 张 + contact sheet）

```bash
python3 scripts/plot_flight_topdown.py    --tag demo-01-01 --world sim/worlds/forest_hex12.yaml --out figs/demo_topdown.png
python3 scripts/plot_flight_timeseries.py --tag demo-01-01 --out-prefix figs/demo_ts-
python3 scripts/plan_exec.py              --tag demo-01-01 --fig figs/demo_planexec.png
python3 scripts/handover_audit.py         --tag demo-01-01 --fig figs/demo_handover.png
python3 scripts/plot_corner_details.py    --tag demo-01-01 --out-prefix figs/demo_corner
python3 scripts/plot_velocity_tracking.py --tag demo-01-01 --out figs/demo_velocity.png
python3 scripts/plot_clearance_map.py     --tag demo-01-01 --outdir figs --out-prefix demo_clearance
python3 scripts/make_contact_sheet.py     --tag demo-01-01 --out figs/demo_sheet.png
```

`make evidence TAG=demo-01-01` 是等价的一键入口（`scripts/render_evidence.sh`）。
官方交付图集在 [`docs/evidence/hex-2ms-delivery/`](evidence/hex-2ms-delivery/)，命名与上面一致。

## 6. 结果解读（看哪些数）

| 指标 | 含义 | 好的样子 |
|---|---|---|
| W4 | 真值到柱面最小距离 | **> 0**；交付对为 +0.03…+0.09 m |
| truth-plan p90 | 真值相对规划参考的总偏差 | ≤ 0.30 m（交付对 0.24–0.30） |
| trk p90 | 控制跟踪误差 | ≤ 0.25 m（交付对 0.20–0.22） |
| loc p90 | 定位误差（真值-EKF） | ≤ 0.12 m（交付对 0.09–0.12） |
| W2 | 巡航速度 | p90 2.16–2.18 m/s |
| F1 / rest2rest / nav age | 连续性/停顿/时延 | 0 / 0 / p99 ≤50 ms |
| Q2 | 保守机身半径净空（参考行） | 交付对 −0.02…−0.07（已知残差） |

## 7. 常见失败与处理

| 现象 | 处理 |
|---|---|
| `[FAIL] H6 …` | 该趟作废；关掉 Windows 侧负载、`clean_harness.sh`、重飞 |
| `ABORT: THE ESTIMATOR FEED IS STALE` | LIO 采样 >1.5 s：主机卡顿或 LIO 异常；清理后重飞 |
| `ABORT` 的其它原因 | 看 `fcu_client.log` 的 ABORT 行（geofence/nav/姿态）；对应修配置或重飞 |
| `Path search failed` 持续 | 规划器局部地图/A* 限制（长腿/新地图常见）→ 见 [TROUBLESHOOTING.md](TROUBLESHOOTING.md) |
| 航点没到（W1/W1b FAIL） | 检查到达半径/`PASS_BY`、参考限速与位置增益；不要用"过点即算"掩盖切弯 |

## 8. 会话结束

```bash
bash scripts/clean_harness.sh
ps -eo pid,args | grep -E "arducopter|super_lio|fsm_node" | grep -v grep   # 必须为空
git status --short                                                        # 只提交需要的产物
```

录制目录很大（每趟约 50–60 MB）。交付只保留最好的趟际数据，其余可删；保留策略见
[docs/EVIDENCE.md](EVIDENCE.md)。
