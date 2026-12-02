# 六边形主图（forest_hex12，冻结 SPEC）— 2 m/s PVA 全套图

配方（与交付对完全一致；基础设施文件已回退到交付提交 967a870 的状态）：
```
PVA=1 SORTIES=2 SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml \
CORNER_SPEED=0.45 REF_MAX_PPS=2.0   # 实际为 REF_MAX_MPS=2.0
PVA_PARMS=fcu_interface/params/guided_limits_pva_2ms_j60.parm \
CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh
```

## 交付对（15 行验收全过、W4 CLEAR）
| 趟 | 图 | W4 | truth-plan p90 | corner p90 | loc p90 | trk p90 | W2 p90 | F1 | rest2rest | nav p99 | Q2 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| pva16-01 | sheet-hex2ms-pva16a.png | +0.047 CLEAR | 0.267 | 0.361 | 0.093 | 0.219 | 2.18 | 0 | 0 | 33.8 ms | −0.053 |
| pva16-02 | sheet-hex2ms-pva16b.png | +0.032 CLEAR | 0.240 | 0.307 | 0.091 | 0.202 | 2.16 | 0 | 0 | 34.8 ms | −0.068 |
| pva25-01 | sheet-hex2ms-pva25a.png | +0.027 CLEAR | 0.266 | 0.374 | 0.120 | 0.180 | 2.16 | 0 | 0 | 33.8 ms | −0.073 |
| pva25-02 | sheet-hex2ms-pva25b.png | +0.085 CLEAR | 0.298 | 0.460 | 0.098 | 0.215 | 2.16 | 0 | 0 | 34.8 ms | −0.015 PASS |

## 恢复交付状态后的复验（2026-12-02 11:24，基础设施已退回 967a870）
| 趟 | 图 | 结果 |
|---|---|---|
| hexR-02-01 | sheet-hex2ms-hexR-revalidation.png | H6 有效；**14/15 行通过**；唯一失败 W4 = −0.065 m（0.66% 采样轻微擦体）；truth-plan p90 0.169、loc 0.086、trk 0.128；六边形航线 W1/W1b/W2/W5/W6 全过（航点/几何正确） |

## 每趟 13 张明细图命名
`{run}_topdown.png`、`_planexec.png`、`_handover.png`、`_velocity.png`、
`_xyz-t.png`、`_speed-t.png`、`_vnorm-t.png`、`_clearance.png`、`_corner-1..6.png`
（run ∈ hex2ms-pva16-01/02、hex2ms-pva25-01/02、hex2ms-hexR-revalidation）
