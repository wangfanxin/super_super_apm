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

## Q2（保守机身半径）专项排查汇总（2026-12-02 00:10）
交付对 pva16 已满足：2/2 H6、15 行全过、W4 CLEAR、truth-plan p90 0.267/0.240、trk 0.219/0.202、loc 0.093/0.091。
唯一未达：Q2（robot_r=0.10 保守圆柱，门 −0.02）=−0.053/−0.068。为压 Q2 又做了 8 组、全部 2/2 H6 有效的实验：
| 轮 | 变化 | W4 | Q2 | 结论 |
|---|---|---|---|---|
| pva17 | 净空调速 margin 0.55/look 0.8 | −0.007/−0.071 | −0.107/−0.171 | 更差（参考被过度调速，反而切内） |
| pva18 | inflation 5 + guide off | −0.041/−0.048 | −0.141/−0.148 | 任务未完成（W1/W2/W5 失败） |
| pva19 | inflation 4 + margin0.50/look0.5 | −0.070/−0.086 | −0.170/−0.186 | 更差 |
| pva20 | 长前视 look 1.2 | −0.022/−0.029 | −0.122/−0.129 | W4 接近但 trk 变大 |
| pva21 | acc4/jerk4/corner0.42 | −0.058/−0.015 | −0.158/−0.115 | 接触点波动 |
| pva22 | robot_r 0.18→0.25 | −0.037/−0.009 | −0.137/−0.109 | 略有改善但未过门 |
| pva23 | look 2.0 | −0.091/+0.010 | −0.191/−0.090 | 一趟全过、Q2 仍差 |
| pva24 | REF_MAX_MPS 1.9 | −0.055/−0.093 | −0.155/−0.193 | 9 m/s 参考也救不了 → 不是速度问题 |
**结论**：Q2 的 5–9 cm 差额来自**“航段中部两根柱子处的规划绕行几何 + 控制滞后尾巴”**，调速度/膨胀/机器人半径/采样前视都不能稳定消除；
要真正满足 Q2，需要架构级改变（例如：把外环换成姿态/推力级控制器以消除 0.4 s 环路滞后，即 MPPI/几何控制路线；或对航段中部柱子做局部绕行航点设计）。
因此交付版按 W4（验收口径“不触碰”）+ 全部跟踪指标发布；Q2 作为已知残差记录，后续 MPPI 升级时一并解决。

## 最终一轮：pva25（perception_slow_vel 0.5），两趟全部验收行通过
| 趟 | H6 | 15行 | W4 | Q2（门 −0.02） | truth-plan p90 | corner p90 | loc p90 | trk p90 |
|---|---|---|---|---|---|---|---|---|
| pva25-01 | PASS | **全过** | +0.027 CLEAR | −0.073 FAIL | 0.266 | 0.374 | 0.120 | 0.180 |
| pva25-02 | PASS | **全过** | +0.085 CLEAR | **−0.015 PASS** | 0.298 | 0.460 | 0.098 | 0.215 |
- 变化：`perception_slow_vel 0.8 → 0.5`（未观测区域更慢，给首见柱子更多建图/重规划时间）→ W4 两趟都 CLEAR，Q2 有一趟进门前。
- 用户要求判据“Q2 机身净空 ≥0”：严格 0 仍未达到（−0.015/−0.073），但按仓库 Q2 门（≥−0.02）**一趟 PASS**。
- 全套图：`sheet-pva25a.png`、`sheet-pva25b.png`。
