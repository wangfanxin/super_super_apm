# internal/ — 历史研究记录（非部署必读）

这个目录放**研究过程**：速度阶梯实验、控制调参、规划器对比、走廊诊断复盘、每轮的飞行分析。
它们是"为什么现在交付配置长这样"的审计材料，**部署和复现交付不需要读**；其中部分结论
（尤其是早期 1.35 m/s 时代的数字）已经被后来的交付版本取代，不要当作现状。

当前状态与交付证据请以仓库根 [README.md](../../README.md)、[docs/WORLDS-DELIVERY.md](../WORLDS-DELIVERY.md)、
[docs/evidence/hex-2ms-delivery/](../evidence/hex-2ms-delivery/) 为准。

| 文件 | 内容 |
|---|---|
| `FLIGHT-ANALYSIS.md` | 历史飞行分析/实验日志（1.35 m/s 时代为主） |
| `SPEED-LADDER.md` / `SPEED-PROFILE-PLAN.md` | 速度阶梯与参考速度剖面的实验 |
| `PLAN-135-FRAMEWORK.md` / `RUNBOOK-1p35.md` | 1.35 m/s 框架与运行手册（历史） |
| `PLAN-CONTROL-TUNING.md` / `PLAN-GEOMETRY-B.md` | 控制/几何实验计划 |
| `E1-E2-PROTOCOL.md` | 早期协议的 A/B 记录 |
| `MIGHTY-SUPER-COUPLING.md` | 与 MIT MIGHTY 规划器的子模块级耦合分析（未来升级参考） |
| `CORRIDOR-TEST-REVIEW.md` | 大直道走廊诊断的代码级复盘（含后来已修的框架 bug） |
| `hex-2ms-delivery` 相关旧记录 | 见 `docs/evidence/` |

新增研究记录请继续放这里；**部署相关文档（docs 顶层 8 篇 + ACCEPTANCE/PIPELINE/PLAN-2MS-PVA/WORLDS-DELIVERY）**
才随代码同步维护。


> **2026-12-02 仓库瘦身**：git 历史已重写，移除了所有历史图片（882 张 PNG）与旧的大文件；当前树只保留
> 交付证据（`docs/evidence/hex-2ms-delivery/`）与链路自检必需的 5 张图。历史图片/原始数据保存在仓库外的
> 本地备份（`~/backup/` 下 mirror 与 evidence tar），不再随仓库分发；因此本目录中旧文档引用的历史图
> 在仓库里已不存在，属于预期。
