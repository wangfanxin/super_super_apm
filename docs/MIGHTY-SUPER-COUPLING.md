# MIGHTY × SUPER 子模块级耦合分析（2026-12-02，待 owner 审阅）

> 目的：不用"二选一"，而是从两边**每个内部子模块**的角度说清楚能不能、怎么紧密耦合。
> 依据：MIGHTY 论文 arXiv:2511.10822（RA-L 2026）、官方仓库 mit-acl/mighty（README/config/代码树，2026-12-02 抓取）；
> SUPER 的本地代码（hku_super/rog_map、hku_super/super_planner，以及我们已接的 PVA 薄层）+ SUPER 论文 Sci. Robotics 2025。

## 0. 结论先行
1. **可以紧耦合，而且应该是紧耦合**：两者是同一类"软约束轨迹优化器"，但子模块切分不同：
   - SUPER = **ROG-Map（滚动占据栅格）+ A*/CIRI + 安全走廊(SFC) + MINCO（形状+时间联合）+ 探索/备份双轨迹 + FSM**
   - MIGHTY = **局部 voxel 地图 + A*_heat（heat map 动态障碍全局搜索）+ DecompROS2 安全走廊 + quintic Hermite（p,v,a+时长联合，闭式梯度 L-BFGS）+ 动态障碍预测/热管 + term_goal 任务接口**
2. 建议分工（按"谁最擅长"）：
   - **地图唯一真相源 = SUPER 的 ROG-Map**（已和 FAST-LIO/我们的 LIO 接通、有 unk_inflation/净空调速调参）；
   - **全局任务/全局时间最优/安全备份 = SUPER**（双轨迹是它不可替代的强项）；
   - **高频局部重规划 + 航点插入 + 动态障碍 = MIGHTY Hermite**（局部高阶导数可控、加 knot 即插航点、L-BFGS 快、动态障碍栈完整）；
   - **跟踪层 = 我们已建的 PVA 一致性层**（后续 MPPI）。
3. 三种耦合级别：**L2（条件接管，最小改动，先做）→ L1（并行双后端，共用地图/走廊）→ L3（全量替换，不建议现在做）**。

## 1. 子模块逐项对照与耦合建议

| 子模块 | SUPER（本地事实/参数） | MIGHTY（论文/仓库事实/参数） | 结论/耦合方式 |
|---|---|---|---|
| 点云/地图 | `rog_map_ros2.hpp: class ROGMapROS : public ROGMap`；滚动占据栅格、raycast 更新、z-split 柱（box<2.1/cyl>） | 局部 voxel 地图 `mighty_map_res 0.15 m`、窗口 `initial_wdx/wdy/wdz=20/20/3 m` 居中滑动；多机用 `acl-mapping` 共享地图；`hgp/map_util.hpp` 是地图接口 | **保留 ROG-Map 为唯一 map owner**，给 MIGHTY 提供 0.15 m 局部 voxel/ESDF 快照；不让两边各自维护地图（会漂移） |
| 未知区 | `unk_inflation_en`（可开）；薄层还有净空调速/感知降速 | `w_unknown`（默认0）、`static_heat_apply_on_unknown=false`、`sfc_use_unknown_as_obstacle=false`、`use_free_start` 等 | 可把 MIGHTY 的 unknown 代价字段接到 ROG-Map 的 unknown 栅格上；默认沿用 SUPER 的 unk_inflation（我们验证过） |
| 全局搜索 | `super_core/astar.cpp` + `ciri.cpp`；`replan_rate: 10 Hz`、`receding_dis 1.0`、`replan_forward_dt 0.1`、`guide_cache_en` 可关 | `global_planner: astar_heat`（可选 sjps）；`inflation_hgp 0.45 m`；**heat map**：静态边界热 + 动态障碍 reachability blob/轨迹热管（`heat_alpha0/1`、`heat_Hmax`、`heat_tau_ratio`）；LoS 捷径 + Laplacian 平滑（`smooth_iterations 50`） | 两者功能重叠。**全局路由仍由 SUPER 拥有**（A*+CIRI+SFC 已验证），MIGHTY 的 heat 作为"动态障碍代价插件"或局部层；若要换全局，需重接 SFC/走廊 |
| 安全走廊 | `CorridorGenerator`+`CIRI`（SFC）→ MINCO 的硬/软约束 | DecompROS2 生成 SFC；`local_box_size [3,3,3]`、`use_shrunk_box`、`sfc_use_unknown_as_obstacle` | 可共用同一走廊生成器；**建议以 SUPER 的 SFC 为主**（已验证），把走廊框传给 MIGHTY 局部器（需适配其 corridor 输入） |
| 轨迹表示 | MINCO：多段多项式，waypoint 位置+每段时长联合优化；系数由带式线性系统全局耦合（"waypoint propagation"） | **quintic Hermite**：knot 上 (p,v,a) + 每段时长都是决策变量；段间 C² 自动连续；可选 Bézier 评估提高求值效率 | **MIGHTY 的 Hermite 天生适合"插航点/局部改形"**（加 knot 不传播到其他段）；SUPER 的 MINCO 更适合"全局时间最优"。→ 全局/备份=MINCO，局部/插点=Hermite |
| 优化器 | L-BFGS（自研），走廊/动力学多为**硬约束**或罚函数 | L-BFGS（参考 GCOPTER 实现），**软约束 hinge 惩罚**（`dyn_constr_vel/acc/jerk_weight`、`dynamic_weight`、`stat_weight`、`time_weight`） | 求解器可共享/统一权重调度；但"硬 vs 软"语义不同 → 切换必须加外层安全认证（见 SafetyArbiter） |
| 动态障碍 | 无预测/无热管（静态图 + unknown inflate，必要时降速） | 完整：聚类 + 自适应 KF（`use_adaptive_kf`）+ 预测（`prediction_horizon 3 s`）+ heat tube（`dyn_heat_tube_radius_m`、`dyn_base_inflation_m`、`dynamic_as_occupied_current`）+ `dynus_interfaces` | MIGHTY 的动态障碍栈可直接作为 SUPER 的"插件层"（未来人群/多机场景） |
| 重规划触发 | 固定 10 Hz（`replan_rate`），每次带 `replan_forward_dt 0.1`；`replan_time_limit 0.35 s`；`guide_cache` 可关 | 节点内 replan 循环 + `horizon 15 m`、`goal_seen_radius 5 m`；多机场景"约每秒重规划"（README）；`num_replanning_before_adapt`、k 值自适应 | SUPER 10 Hz 的间隙正是我们"首见柱子贴柱（W4/Q2 残差）"的原因；**MIGHTY 高频局部器可补这个间隙** |
| 航点/任务 | `mission_planner` + `Fsm`（`fsm.cpp`）；薄层 pacer 从 world/mission 读航点（`world_tour`），支持 goal PVA/via、PASS_BY/角点速度列表等 | `flight_mode: terminal_goal`；goal 回调（RViz/term_goal）随时换目标；`relocate_occupied_goal`（目标在障碍里自动挪到最近自由格）；**`use_free_start`（起点被占时释放起点 voxel）**；探索模式还有 frontier manager | **航点插入能力用 MIGHTY**：把 pacer 的航点/临时绕行点以 MIGHTY term_goal 注入；`use_free_start` 正好解决我们 SUPER 的 `PlanFromRest: start deeply occupied` |
| 安全/备份 | **双轨迹**：探索轨 + backup 轨（切换时刻 ts 也优化）；`handover_policy` | 单轨迹 + 每周期重规划 + SFC；无显式 backup | **保留 SUPER backup 作为最后防线**；MIGHTY 候选轨迹先过 SUPER 的 collision/feasibility 认证，失败则回退 committed/backup |
| 控制器接口 | 输出 position_cmd(p,v,a,yaw)（我们已接 PVA 薄层 → 固件） | 输出轨迹/MPC path（UAV 依赖 PX4 低层；地面有 20 Hz MPC 跟踪器） | 两者输出都**统一采样成 PVA**（现有一致性投影 `BRIDGE_PVA_CONSISTENT`），未来统一换 MPPI |
| 多机 | 单机 | `peer_tracker`、`/trajs` 去冲突、acl-mapping 地图共享、formation 代价、ground 编队 | 未来多机可直接借 MIGHTY 的 peer/traj 通道 |
| 计算/平台 | NUC i7 + OMMPC（控制闭源）；10 Hz 规划 + 0.35 s 预算 | NUC13 + Livox Mid-360 + DLIO；Hermite 求解比基线快 9.3%、行程时间少 13.1%；全栈开源 | MIGHTY 适合做"高频局部层"；SUPER 保留全局 + 备份 |
| 开源/可控性 | 只有规划器开源（控制模块 TODO/不开源） | 规划器 + 仿真 + 多机 + 地面控制全开源（RA-L code） | 长期升级（MPPI/几何控制）MIGHTY 生态更可控 |

## 2. 三种耦合架构（含工作项与风险）

### L2（推荐先做：条件接管，改动最小）
- **架构**：SUPER 继续做主规划 + 备份；MIGHTY 作为"局部快速重规划器"，仅在触发条件成立时接管：
  触发 = ①guide 陈旧（>0.2 s）或 ②SUPER 重规划失败（start occupied / timeout）或 ③窗口内出现新障碍（ROG-Map 新占据体素）或 ④跟踪误差超阈值（PVA 层可测）。
- **改动**：MapAdapter（ROG-Map → MIGHTY local voxel/occ，0.15 m）+ TrajBridge（Hermite 采样 100 Hz 成 PVA）+ TriggerManager + SafetyArbiter（外层 clearance/动力学检查，失败回退 SUPER committed/backup）。
- **收益**：直接打我们两个痛点——首见柱子贴柱（W4/Q2）与 `start deeply occupied`；**航点插入**也走 MIGHTY term_goal。
- **风险**：触发/接管抖动；两套轨迹切换时 F1 连续性（需加淡入/保持时间）。

### L1（中期：并行双后端，共用地图与走廊）
- **架构**：ROG-Map 唯一地图 → SUPER A*/SFC 出走廊 → **两个后端并行**：MINCO（全局/备份）+ Hermite（局部/高频）；仲裁器按 clearance、jerk、时间最优、稳定性选发布。
- **改动**：SfcBridge（把 SUPER 走廊框喂给 MIGHTY 的软/硬约束）、统一权重/时间基、仲裁状态机。
- **收益**：同时拿到 SUPER 的时间最优+备份与 MIGHTY 的局部控制/效率；动态障碍可插。
- **风险**：计算预算翻倍、两后端的约束语义（硬 vs 软）需要统一的安全认证。

### L3（不建议现在做：全量替换）
- 用 MIGHTY 的 `hgp + Hermite` 全栈替掉 SUPER：失去 SUPER 的 backup 安全网与已调好的 ROG-Map/unknown 行为；需要重做任务/验收/地图接口。
- 若只在**新地图（走廊/森林）**上做对比实验可以试，但不能作为交付主路径。

## 3. 代码级接口清单（可行性证据）
- SUPER（本地）：`rog_map_ros2.hpp:ROIGMapROS`、`super_core/super_planner.cpp:PlanFromRest/generateExpTraj`、`corridor_generator.h`、`astar.h`、`ciri.h`、`fsm.cpp`（`replan_rate:10`、`replan_forward_dt:0.1`、`receding_dis:1.0`、`handover_policy:defer`）。
- MIGHTY（仓库）：`src/hgp/graph_search.cpp` + `hgp_manager.cpp`（全局 A*_heat/heat map）、`src/mighty/mighty.cpp`（Hermite L-BFGS）、`src/mighty/mighty_node.cpp`（goal/term_goal/replan）、`hgp/map_util.hpp`（地图接口）、`esdf_grid_2d.hpp`/`occ_grid_2d.hpp`、`lbfgs_solver`；关键参数见 `config/mighty.yaml`（v_max 2.0、a_max 5.0、j_max 10.0、horizon 15、planner_Co 0.1、planner_Cw 1.3、inflation_hgp 0.45、use_free_start、relocate_occupied_goal）。
- 适配层建议文件（未来实现）：`bridge_nodes/thin` 或新增 `bridge_nodes/hybrid/`：`map_adapter.py/cc`、`traj_bridge`、`safety_arbiter`、`trigger_manager`。

## 4. 对 owner 直觉的回应
- "MIGHTY 规划效率高、能插入航点"：**成立**——Hermite 的 knot 就是决策变量，加航点=加 knot；L-BFGS 闭式梯度快；仓库有 term_goal 接口与 `use_free_start`/`relocate_occupied_goal`。
- "SUPER 点云处理架构和双轨迹好"：**成立**——ROG-Map 的滚动增量栅格/未知区处理/与 LIO 的对接，以及探索+备份双轨迹，是 MIGHTY 没有的（MIGHTY 用更简单的局部 voxel + SFC）。
- **最佳结合方式就是 L2→L1**：ROG-Map 做地图真相源，SUPER 管全局与安全，MIGHTY 管局部高频与航点插入，PVA/MPPI 做统一跟踪层。

## 5. 风险与验证计划（审阅通过后）
- 先在**走廊地图**做 L2 的 A/B：SUPER-only vs SUPER+MIGHTY 接管（指标：W4/Q2、truth-plan p90、overshoot 次数、规划耗时、接管次数/抖动）。
- 若接管有利：扩到 L1 并行双后端并测 2 m/s、hex 地图；动态障碍留到后续。
- 硬前提：**单一地图 owner（ROG-Map）**、**统一 LIO 时间基**、**外层安全认证（不用软约束信任）**、**fallback 必须可用**。
