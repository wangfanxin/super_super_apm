# 原始飞行数据（RAW-DATA）保留清单

本文件记录**本地保留的原始飞行录制**（仓库外，默认 `LIO_LOGS` 指向的目录）。图片/指标证据已提交在
`docs/evidence/`，原始录制只保留交付对，用于随时复算/追查。

保留策略（owner 2026-12-02）：**只保留最好的 2 m/s 交付数据**（15 行验收全过、W4 CLEAR、H6 有效），
其余录制按需删除。

## 保留的录制

| 录制 | 用途 | H6 | 验收 | W4 | truth-plan p90 | loc p90 | trk p90 |
|---|---|---|---|---|---|---|---|
| `missionA-pva16-01-01` | 交付对 A1 | PASS | 15 行全过 | +0.047 CLEAR | 0.267 | 0.093 | 0.219 |
| `missionA-pva16-02-01` | 交付对 A2 | PASS | 15 行全过 | +0.032 CLEAR | 0.240 | 0.091 | 0.202 |
| `missionA-pva25-01-01` | 交付对 B1 | PASS | 15 行全过 | +0.027 CLEAR | 0.266 | 0.120 | 0.180 |
| `missionA-pva25-02-01` | 交付对 B2 | PASS | 15 行全过 | +0.085 CLEAR | 0.298 | 0.098 | 0.215 |

- 配方：见 [docs/CONFIG.md](../CONFIG.md) §3（2 m/s PVA 交付配方）；图集见
  [docs/evidence/hex-2ms-delivery/](hex-2ms-delivery/)。
- 位置：`/home/fanxin/whitf_runs/missionA-<run>/`（`LIO_LOGS` 可覆盖）。
- 每趟约 55–60 MB；四个合计约 230 MB。

## 已删除

2026-12-02 清理：删除其余全部原始录制（约 13.8 GB，含历史实验与作废趟）。所有正式结论的图片与
指标已在 `docs/evidence/` 归档；如需重算历史趟，可从 git 历史/备份仓库找回（见仓库外备份说明）。

## 复算

```bash
export LIO_LOGS=/home/fanxin/whitf_runs
python3 scripts/truth_plan_split.py --tag pva25-02-01
bash scripts/run_accept.sh pva25-02-01 sim/worlds/forest_hex12.yaml 2.0
```
