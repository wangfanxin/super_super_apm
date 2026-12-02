# One-line entry points; each target just calls the script that owns the logic.
.PHONY: help verify check build demo fly evidence clean

help:
	@echo "make verify   环境自检（ROS/依赖/ArduPilot/tap/构建/静态门禁）"
	@echo "make build    构建两个 colcon 工作区（setup/build.sh）"
	@echo "make check    无飞行门禁（tests/run_all.sh）"
	@echo "make demo     2 趟 2 m/s PVA 交付会话（scripts/arms/run_session.sh，最接近交付证据）"
	@echo "make fly      2 趟六边形任务（默认飞行臂，setup/run_hex.sh TAG 2 2）"
	@echo "make evidence TAG=demo-01-01   出全套图（scripts/render_evidence.sh）"
	@echo "make clean    删除 .build/.runs（会删两个工作区与录制，谨慎）"

verify:
	bash scripts/verify_install.sh

check:
	bash tests/run_all.sh

build:
	bash setup/build.sh

# 2 m/s PVA delivery recipe -- keep in sync with docs/CONFIG.md §3 and docs/evidence/hex-2ms-delivery/INDEX.md
demo:
	TAG_PREFIX=$(or $(TAG),demo) PVA=1 SORTIES=2 \
	SUPER_CONFIG=super_planner_hex_hs_cache_c30b_tv200m.yaml \
	CORNER_SPEED=0.45 REF_MAX_MPS=2.0 \
	PVA_PARMS=$(CURDIR)/fcu_interface/params/guided_limits_pva_2ms_j60.parm \
	CLR_GOV_MARGIN=0.45 CLR_GOV_LOOK_M=0.8 \
	BRIDGE_ARGS="--fields posvelacc --ff-acc-max 5.0 --ff-vel-max 2.0 --ff-acc-slew 5.0" \
	bash scripts/arms/run_session.sh

fly:
	bash setup/run_hex.sh "$(or $(TAG),kx7)" 2 2

evidence:
	bash scripts/render_evidence.sh "$(or $(TAG),demo-01-01)"

clean:
	rm -rf .build .runs
