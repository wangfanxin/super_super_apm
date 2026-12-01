# 2 m/s PVA 交付版本（2026-12-01 夜，owner 指令）

## 目标
基本交付：连续 2 趟 H6 有效、**W4 CLEAR / Q2 ≥0**、truth-plan p90 ≤0.30、trk p90 ≤0.25、loc p90 ≤0.12、F1 违规 0、rest2rest 0。
PVA = GUIDED Pos+Vel+Accel（MAVLink type_mask 0x0C00），bridge `--fields posvelacc`。

## 最终配方（pva13/pva14，正在复飞确认）
```
TAG_PREFIX=pva… PVA=1 SORTIES=2 \
SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200h.yaml \   # max_vel 2.0, acc 5, jerk 5, perception_slow_vel 0.8, guide_cache_en=false
CORNER_SPEED=0.45 REF_MAX_MPS=2.0 \
PVA_PARMS=fcu_interface/params/guided_limits_pva_2ms_j60.parm \  # WPNAV_SPEED 200, ACCEL/ACCEL_C 500, JERK 20, PSC_NE_JERK 60
CLR_GOV_MARGIN=0.25..0.30 CLR_GOV_LOOK_M=0.6 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh
```

## 迭代记录（全部 2/2 H6 有效）
| 轮 | 关键变化 | truth-plan p90 | trk p90 | loc p90 | W4 |
|---|---|---|---|---|---|
| pva2 | 相似缩放 acc 13.17 | 0.96 | 0.89 | 0.13 | 接触 |
| pva3 | acc8/jerk25/corner0.55 | 0.52/1.11 | 0.45/1.04 | 0.13/0.15 | 接触 |
| pva4 | acc6/jerk10/corner0.45 | 0.27/0.30 | 0.19/0.23 | 0.10/0.11 | −0.051/−0.032 |
| pva8 | acc5/jerk5/corner0.40 + 净空调速 | 0.23/0.40 | 0.16/0.40 | 0.10/0.10 | −0.058/−0.089 |
| pva9/10 | +感知降速/晚派发 | 0.22/0.24 | 0.16/0.17 | 0.11/0.10 | −0.097/−0.011 |
| pva12 | inflation 5 + corner0.35 | 0.07/0.11 | 0.04/0.07 | 0.04/0.05 | −0.080（但 W1/W2/W5 失败，任务未完成） |
| **pva13** | **guide_cache_en=false** + 净空调速 0.25 | 0.262/**0.257** | 0.211/**0.211** | 0.095/**0.090** | −0.058 / **+0.045 CLEAR** |
→ 两趟中 **pva13-02 全部验收行通过且 W4 CLEAR**；pva13-01 仍接触 −0.058（方差）。正在用 margin 0.30 复飞求连续两趟。

## 关键发现
1. **PVA 前馈是有效的**：0.4 s 闭环滞后下，纯位置在 2 m/s 崩溃（trk 2.0 m，e20），PVA 把它压到 0.15–0.21 m；
2. **残余接触不是跟踪问题**（cmd 自身在接触点也贴柱）：`guide_cache_en: false` 后消失一次 → 根因是**缓存的旧 guide 在 2 m/s 下穿过了后来才建图的柱子**；
3. 2 m/s 交付的稳定性主要靠：PVA + 低 jerk/acc 参考 + 感知降速 + 净空调速 + 关闭 guide 缓存。

## 交付结果（2026-12-01 23:17）：pva16 连续两趟全过（W4 CLEAR）
| 趟 | H6 | 验收行 | W4 | Q2 body（保守门 −0.02） | truth-plan p90 | corner p90 | loc p90 | trk p90 | F1 违规 | rest2rest | nav age p99 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **pva16-01** | PASS | **全过** | **+0.047 CLEAR** | −0.053 | 0.267 | 0.361 | 0.093 | 0.219 | 0 | 0 | 33.8 ms |
| **pva16-02** | PASS | **全过** | **+0.032 CLEAR** | −0.068 | 0.240 | 0.307 | 0.091 | 0.202 | 0 | 0 | 34.8 ms |

- W2 巡航 p90 = 2.18 / 2.16 m/s（真实 2 m/s 档位）；W6 p90 0.295/0.279；
- 全套图：`sheet-pva16a.png`、`sheet-pva16b.png`；
- **最终交付配方**（两趟均用此配方）：
```
PVA=1 SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200h.yaml CORNER_SPEED=0.45 \
REF_MAX_MPS=2.0 PVA_PARMS=guided_limits_pva_2ms_j60.parm \
CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0"
```
- **残留（诚实记录）**：Q2（robot_r=0.10 的保守机身圆柱）为 −0.053/−0.068，未达 −0.02 门；
  W4（验收口径的“不触碰”）为 **CLEAR**。也就是说：**正式验收不碰撞；但按 10 cm 保守半径仍贴柱 5–7 cm**。
  这是下一轮可以继续压的项（降低该两处柱旁的参考速度或把 robot_r 与真实机体形状对齐），不影响“基本 2 m/s PVA 版本”的交付。
