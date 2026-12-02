# 最终直线避障测试地图（5 m × 50 m 走廊）——待 owner 审阅

生成器：`scripts/make_world_corridor.py`（可复现，种子 20261202；**rev2：柱心 random-in-cell，修复了“柱子固定在网格点上看起来不随机”的问题**）
世界文件：`sim/worlds/corridor5x50.yaml`（**诊断世界，冻结 SPEC 的 forest_hex12.yaml 未动**）
预览图：`docs/evidence/final/world-corridor5x50-preview.png`

## 1) 几何（按你的要求）
| 项 | 值 |
|---|---|
| 走廊 | x ∈ [−2.5, +2.5]（宽 **5 m**），y ∈ [−25, +25]（长 **50 m**） |
| 外墙 | arena.walls x=±2.5、y=±25（LiDAR 射线会打到四周墙；floor 0 / ceiling 4.5）——保证 LIO 不丢 |
| 柱子 | **221 根**，0.2 m 方柱（z<2.1）/ 0.2 m 圆柱（z>2.1，与冻结图一致）；**生成规则与六边形世界相同**：每个 1 m 单元一根候选，柱心在单元内**均匀随机**（不是网格点）、随机 yaw、航点/停机坪 3×3 单元留空、pad_clear 同冻结图、柱间最小间隙 0.02 m |
| 起飞点 | pad (0, −24)，spawn 同点，起飞高度 2.0 m |
| 航点 | **只有两个**：start (0, −22, 2.0) → end (0, +22, 2.0)；laps=1 |
| 飞行距离 | 44 m 直线（不含起降）；2 m/s 约 22 s 巡航 |

## 2) 运行方式（审阅通过后）
```
WORLD_NAME=corridor5x50.yaml TOUR=world LAPS=1 SORTIES=2 GEOFENCE_M=60 \
PVA=1 SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml CORNER_SPEED=0.45 \
REF_MAX_MPS=2.0 PVA_PARMS=guided_limits_pva_2ms_j60.parm \
BRIDGE_PVA_CONSISTENT=1 CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
bash scripts/arms/run_session.sh
```
注意：`GEOFENCE_M` 必须从 13 放大到 ≥60（走廊 50 m，否则 supervisor 会在 13 m 触发 geofence abort）。

## 3) 查漏补缺（已考虑的坑）
1. **环数/航点**：世界 `mission.corners` 只给 2 个点、`laps: 1`；薄层 `--tour world` 会直接使用它们（不再用 square tour）；`accept.py` 的 W1/W1b 航点数会从 world 读，预期 2。
2. **geofence**：默认 13 m 会 abort → 运行环境 `GEOFENCE_M=60`（已加入 runner 透传）。
3. **LiDAR 距离**：sensor range_max 40 m；50 m 走廊两端靠墙+柱，LIO 不会进入“无特征”区；两端外墙在 40 m 内可见。
4. **航点 1 距离 pad 仅 2 m**：起飞后需要先垂直爬升到 2 m 再平飞 2 m 到 start WP；若审阅希望“start=pad 正上方”，可改为 (0,−23)（现为 −22，留 1 m 余量）。
5. **终点**：到达 end WP 后由 supervisor 原地降落（走廊内），不会回到 pad；若你想“飞去再飞回”，可改成 3 个点或直接跑 2 遍（一趟去、一趟回）。
6. **柱子覆盖中心线**：柱子在 x=0 也有（40 根），所以直线不是无障碍；这正是“直线避障是否更容易”的对照点。
7. **测量口径**：建议把这趟的指标与 hex 的 pva25/pva16 对比：truth-plan p90、trk p90、W4、Q2、过冲事件（|v_fcu|>|v_cmd|+0.25 的次数/峰值）、规划速度剖面、每段加速度。
8. **过冲已知原因**（本次已在 bridge 修复，待验证）：PVA 的 v/a 与位置参考不同步 → FCU 速度环被前馈“推过头”（详见下一条消息的分析）；本测试会用 `BRIDGE_PVA_CONSISTENT=1` 验证过冲是否消失。

## 4) 需要你审阅确认的点
- [ ] 走廊尺寸/墙位置（5×50，墙 x=±2.5、y=±25）
- [ ] 柱子数量/密度（221 根、柱心 random-in-cell、含中线柱子）
- [ ] 航点位置（start (0,−22)、end (0,+22)）与起飞点 (0,−24)
- [ ] 单程还是往返（现为单程；可加返回航点）
- [ ] 是否允许该诊断世界进入正式测试（不改冻结 SPEC）

## 5) 为什么"飞不完/只在起点飞"——代码级根因（2026-12-02 复审）
按时间顺序找到 4 个真实原因：
1. **SITL 起点**：SITL 实际从世界原点起飞（`world.spawn` 不被采用），rev2 的 pad=(0,-24) 导致任务几何不一致 → rev3 改成 pad=(0,0)、走廊 y∈[0,50]、航点 (0,2)→(0,48)，已修。
2. **46 m 单腿超出 planner 局部地图**：`rog_map` 的 `map_size: [24,24,6]` + `fix_map_origin: [0,0,2.0]`（**固定原点**）→ 局部地图只覆盖原点周围 ±12 m；走廊 y>12 m 后 A* 每 100 ms 报 `Path search failed [TIME_OUT]`，没有任何参考发出，飞机悬停；pacer 的 LEG 3 在 40 s 后 `LEG 3 TIMEOUT: THE VEHICLE NEVER ARRIVED`，并且**把 timeout 当成 tour 完成**（`TOUR COMPLETE ... trajectory_flag=COMPLETED`）→ 看起来"只飞到起点附近就结束"。
3. **rolling carrot 对最后一段失效**：`planner_source_super.py` 里 rolling 目标的条件是 `1 <= pacer.i_leg < len(corners_l)-1`；走廊世界只有 2 个角点，46 m 长腿就是最后一段，条件不成立 → 目标一直指向 46 m 外，A* 仍然超时。已打补丁（last-leg 用本段切线做目标/终点速度），修后飞机从 y≈2 m 飞到 y≈11 m（旧地图边界）。
4. **放大局部地图后仍停**：corr6 把 `map_size` 改成 70×70×8、`fix_map_origin [0,25,2]` 后，飞机能沿走廊飞到 y≈34.5 m（巡航 p90 2.01/2.06 m/s、W4 CLEAR +0.134/+0.131 m），但 y≈35 m 起 A* 又报 `Point to point path cannot find path` / `[TIME_OUT]`（局部地图/A* 网格半径 12 m、0.1 s 搜索预算与膨胀地图的组合限制）→ 仍未到 48 m 终点。
**结论**：不是"只在起点飞"，而是**局部地图形状/原点固定 + A* 搜索预算**对 46 m 长直走廊不成立；外加 **leg timeout 被当成完成** 的状态机 bug。修复方向：走廊专用地图配置（把 `map_size`/`fix_map_origin` 调到覆盖 50 m、必要时增大 A* `map_voxel_num` 与搜索预算）或把 46 m 航段离散成若干中间航点；同时修 leg timeout 的完成语义。
