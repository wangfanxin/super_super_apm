# 证据（evidence）：目录约定与复现方式

本仓库的每个结论都对应一次可复算的飞行录制。证据分两类：

1. **图片/图集**（可提交）：`docs/evidence/`；
2. **原始录制**（不提交，体积大）：`LIO_LOGS`（默认 `.runs/missionA-*`），交付只保留最好的几趟。

## 1. 当前交付图集

```
docs/evidence/hex-2ms-delivery/
├── INDEX.md                       # 配方 + 指标表 + 每趟 13 张图命名
├── sheet-hex2ms-pva16a.png        # 交付对 A1（pva16-01，15 行全过）
├── sheet-hex2ms-pva16b.png        # 交付对 A2（pva16-02）
├── sheet-hex2ms-pva25a.png        # 交付对 B1（pva25-01）
├── sheet-hex2ms-pva25b.png        # 交付对 B2（pva25-02）
├── sheet-hex2ms-hexR-revalidation.png  # 恢复态复验（hexR-02-01）
└── hex2ms-<run>_*.png             # 每趟 13 张明细（topdown/planexec/handover/velocity/
                                   #   xyz-t/speed-t/vnorm-t/clearance/corner-1..6）
```

指标口径见 [INDEX.md](evidence/hex-2ms-delivery/INDEX.md) 与 [ACCEPTANCE.md](ACCEPTANCE.md)。

## 2. 历史证据

- `docs/evidence/INDEX.txt`：全量索引（每条一行，含轮次/指标/结论）。
- `docs/evidence/final/`：历史图片，只保留被 INDEX 或文档引用的副本（去重后）。

## 3. 从录制复现一组图/指标

```bash
# 假定录制在 .runs/missionA-demo-01-01（或 LIO_LOGS 指定目录）
bash scripts/run_accept.sh demo-01-01 sim/worlds/forest_hex12.yaml 2.0
python3 scripts/truth_plan_split.py --tag demo-01-01
python3 scripts/make_contact_sheet.py --tag demo-01-01 --out figs/demo_sheet.png
```

逐图命令见 [FLIGHT-GUIDE.md](FLIGHT-GUIDE.md) §5。所有脚本只读录制 + 世界文件，
不依赖当时的 Windows 主机状态。

## 4. 录制保留策略（本地）

- 原始录制每趟约 50–60 MB；一次会话 2 趟。
- **交付只保留**：全行通过且 H6 有效的交付对录制（当前为 `missionA-pva16-01-01`、
  `pva16-02-01`、`pva25-01-01`、`pva25-02-01`）。
- 其余录制在确认其图/指标已归档后可删除；删除前先保证 `docs/evidence/` 有对应图片与 INDEX 记录。
- 删除示例（谨慎）：`rm -rf .runs/missionA-<tag>-*`，不要误删交付对。

## 5. 提交什么

- 提交：文档、图集、`INDEX`、脚本产物中较小的 JSON/CSV（如 `accept.json` 摘要）。
- 不提交：`tap.csv`/`setpoints.csv`/点云等大文件（`.gitignore` 已覆盖）。
- 图片去重：同一张图不要在多处重复提交（历史上曾因此膨胀，已清理）。
