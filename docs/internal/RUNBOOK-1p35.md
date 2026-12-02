# Runbook — 1.35 m/s 框架验收基线（2026-12-01）

## 结论摘要
- 最佳证据：s16-01 / s16-02（连续两趟 H6 有效、全部验收行通过）。
- 指标：truth-plan p90 **0.135 / 0.153**、角点 p90 0.174 / 0.234、loc p90 **0.071 / 0.081**、trk p90 **0.096 / 0.111**、
  F1 违规 **0**、tour rest2rest **0**；证据提交 `6668a94`（图）、`078639f`（结果）、`115e313`（F6 规则表）。

## 基线配方（原样复现）
```
WARMUP=0 HEAVY_REC=0 SORTIES=2 LAPS=1 CORNER_SPEED=0.45 \
REF_BLEND_S=0.30 REF_BLEND_DP=0.15 REF_BLEND_DV=0.08 \
BRIDGE_INTERP=1 BRIDGE_VSTEP=1 \
BRIDGE_ARGS="--ff-acc-max 6.0 --ff-vel-max 1.35 --ff-acc-slew 130" \
SUPER_CONFIG=super_planner_hex_hs_cache_c30b.yaml \   # inflation 3
EXTRA_PARMS=fcu_interface/params/guided_limits_bench5_vert_agile.parm \  # 无 PSC 微调
LIO: slam/config/livox_360.yaml = kf4 / vox0.25
LIO_LOGS=/home/fanxin/whitf_runs   # WSL 原生盘（9p 写盘会引入 stall）
```
- 每批两趟 ≈5 分钟；每批后必须核查无残留进程（`scripts/clean_harness.sh` + `ps` 检查）；
- 飞行窗口内**不要操作主机/浏览器**（WSL VM 被 Windows 抢占 1–2 s 即 H6 失效）。

## 指标口径
- `python3 scripts/framework_audit.py --tag <tag>`：F1（**墙钟**重采样 dv/a/jerk 违规）、F2（tour rest2rest）、F3（cmd 净空）、
  F4（nav age/LIO 冻结/H6）、F5（setpoint 模式）、F6（规划参数）；
- `python3 scripts/truth_plan_split.py --tag <tag>`：truth-plan abs/geo/along/cross/corner/leg/low/high/loc/trk；
- H6 失效趟一律不计证据；LIO 指标同时报 raw（SIM_STATE 真值有 ~30 ms 墙钟偏差）与 δ-aligned。

## 已知边界
- truth-plan p90 目标 0.12：当前 0.135/0.153（差 1.5–3.3 cm）；角点目标 0.15：当前 0.174/0.234；
- 已穷尽否决的跟踪杠杆见 `docs/internal/PLAN-135-FRAMEWORK.md` §8.3；剩余未试：ATC 阻尼（需静默窗口）。

## 升速（F6 规则表 §9）
- **2 m/s**：只改 `SUPER_CONFIG=super_planner_hex_hs_cache_c30b_v20.yaml` 与桥接 `--ff-vel-max 2.0`，其余不变，2 趟验证；
- **4 m/s**：同路径几何外推横向需求 p90 17.8 > 倾角极限 14 ⇒ 需要 owner 批准改地图几何（或提升机体能力），不能只调参。

## 常用命令
```
bash scripts/clean_harness.sh                          # 清残留
bash scripts/framework_audit.py --tag s16-01-01        # F1-F6 审计
python3 scripts/truth_plan_split.py --tag s16-01-01    # 跟踪-规划分解
ls docs/evidence/final | grep s16                      # 证据图
```
