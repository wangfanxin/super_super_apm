# 文档目录

全部文档按"**部署者需要什么**"组织：先看 Getting Started，再按需查其它。

## 入门（部署必读）

| 文档 | 内容 |
|---|---|
| [GETTING-STARTED.md](GETTING-STARTED.md) | 从零部署：依赖 → ArduPilot/tap → 构建 → 环境自检 → 首次飞行 → 验收/出图 |
| [TROUBLESHOOTING.md](TROUBLESHOOTING.md) | 常见故障（H6、LIO stale、geofence、构建/端口/锁等） |

## 原理与配置（理解系统）

| 文档 | 内容 |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | 进程/话题/坐标系/数据流/控制律/门禁 |
| [CONFIG.md](CONFIG.md) | 环境变量、世界、规划器配置、飞控参数、验收阈值速查 |
| [WORLDS.md](WORLDS.md) | 地图目录（冻结主图/台架/诊断图）与 world YAML 格式、冻结规则 |
| [TRUTH-TAP.md](TRUTH-TAP.md) | 真值 tap 补丁：作用/安装/没有时的影响 |
| [PIPELINE.md](PIPELINE.md) | 更长的链路细节（历史沉淀，排障时当参考手册） |

## 飞行与验收

| 文档 | 内容 |
|---|---|
| [FLIGHT-GUIDE.md](FLIGHT-GUIDE.md) | 两趟协议、H6 政策、交付配方、验收/出图流程、主机卫生 |
| [ACCEPTANCE.md](ACCEPTANCE.md) | 15 行验收（H1–H6、W0–W6）判据与政策 |
| [PLAN-2MS-PVA.md](PLAN-2MS-PVA.md) | 2 m/s PVA 交付版本的工程记录（配方、A/B、残差） |
| [WORLDS-DELIVERY.md](WORLDS-DELIVERY.md) | 两张地图的交付状态与证据（含诊断走廊现状） |

## 证据

| 路径 | 内容 |
|---|---|
| [evidence/hex-2ms-delivery/](evidence/hex-2ms-delivery/) | **六边形 2 m/s PVA 交付图集**：4 趟交付对 + 复验，每趟 13 张图 + contact sheet + INDEX |
| [evidence/INDEX.txt](evidence/INDEX.txt) | 全量证据索引（历史轮次） |
| [evidence/final/](evidence/final/) | 历史图片（只保留被索引/文档引用的） |

## 历史研究记录（非部署必读）

[docs/internal/](internal/) 保存速度阶梯、实验日志、控制调参、走廊复盘等**历史研究记录**。
它们解释"为什么现在的配置是这样"，但部署不需要读；其中过时的结论不要当现状。

## 文档维护约定

- 部署相关文档（本目录顶层的 8 篇）随代码同步更新；实验历史发到 `internal/`。
- 所有命令必须能在干净环境执行；路径一律相对仓库根，不写死机器路径。
- 任何数字都应能由 `scripts/accept.py`/`truth_plan_split.py` 从未提交的录制里复算。
