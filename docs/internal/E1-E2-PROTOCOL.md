# E1 / E2 对照实验协议（2026-12-01 21:10 准备完毕；等待 owner 批准恢复飞行）

## 背景
1.35 基线的两道上限里，薄层 `REF_MAX_MPS` 默认 1.35 从未在速度实验中被覆盖（日志已核）。
已修：`TARGET_V=<v>` 会自动派生规划配置/角点速度/桥接 ff 边界，**并导出 REF_MAX_MPS=v**。
E1/E2 就是验证"规划与参考同步放开"是否恢复跟踪的决定性实验。

## E1（1.5 m/s，2 趟）
```
TAG_PREFIX=e15 SORTIES=2 TARGET_V=1.5 bash scripts/arms/run_session.sh
```
（等价手动参数：SUPER_CONFIG=…c30b_tv150.yaml、CORNER_SPEED=0.5、EXTRA_PARMS=…derived_tv150.parm、
BRIDGE_ARGS="--ff-acc-max 7.4074 --ff-vel-max 1.5 --ff-acc-slew 20.5761"、REF_MAX_MPS=1.5）

判据（按 1.5 的无量纲预算）：
- H6 2/2 有效；F1 dv 违规 0（--a-max 7.4074）；tour rest2rest 0；nav age p99 ≤50 ms；
- truth-plan p90 ≤ **0.135**；corner p90 ≤ **0.165**；loc p90 ≤ **0.100**；trk p90 ≤ **0.111**；
- 附加检查：薄层参考速度 p90 应 ≥1.45（证明双上限都放开）、W1/W1b/W4 全过、波动 ≤20%。

## E2（2.0 m/s，2 趟；仅当 E1 通过）
```
TAG_PREFIX=e20 SORTIES=2 TARGET_V=2.0 bash scripts/arms/run_session.sh
```
判据：同上按 2.0 缩放（truth 0.180 / corner 0.220 / loc 0.134 / trk 0.148），a_max=13.1687；
若出现 planner "Local start point is deeply occupied" 或真值速度异常（>2.5 m/s），立即停飞并归档。

## 分析命令（每个 tag）
```
export LIO_LOGS=/home/fanxin/whitf_runs
python3 scripts/framework_audit.py --tag <tag> --a-max <7.4074|13.1687>
python3 scripts/truth_plan_split.py --tag <tag>
python3 scripts/speed_scorecard.py --v <1.5|2.0> --tag <tag> --a-max <...>
python3 scripts/lag_estimate.py --tag <tag>
```

## 若 E1 通过而 E2 不行
记录 E2 的失败模式（跟踪 vs planner 失稳 vs LIO），据此在 A''（航段级速度决策）/ B（几何）之间选择。
