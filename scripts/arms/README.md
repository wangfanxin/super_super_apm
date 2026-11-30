# arms/
`run_session.sh` = 标准“单会话两趟”启动器（2026-12-01 框架基线配方，环境变量可覆盖）：
- TAG_PREFIX=xx SORTIES=2 bash scripts/arms/run_session.sh
- 已内置：无预热（WARMUP=0）、HEAVY_REC=0、WSL 原生盘记录、clean_harness、单会话两趟；
- 基线默认：kf4/vox0.25 LIO、c30b（inflation 3）、REF_BLEND 0.30/0.15/0.08、BRIDGE_INTERP/VSTEP、
  ff bounds a≤6/v≤1.35/slew130、无 PSC、nav lead 0.06；
- 2 m/s：SUPER_CONFIG=super_planner_hex_hs_cache_c30b_v20.yaml BRIDGE_ARGS="--ff-acc-max 6.0 --ff-vel-max 2.0 --ff-acc-slew 130"
- ATC 阻尼 A/B：EXTRA_PARMS=$PWD/fcu_interface/params/guided_limits_atc1.parm
- 飞行期间主机必须静默（WSL VM 被 Windows 抢占 1–2 s 即 H6 失效）；每批后 `bash scripts/clean_harness.sh` + `ps` 核查残留。
