# One-line entry points; each target just calls the script that owns the logic.
.PHONY: help verify check build demo fly evidence clean

help:
	@echo "make verify   环境自检（ROS/依赖/ArduPilot/tap/构建/静态门禁）"
	@echo "make build    构建两个 colcon 工作区（setup/build.sh）"
	@echo "make check    无飞行门禁（tests/run_all.sh）"
	@echo "make demo     同一配置跑两趟六边形 SITL"
	@echo "make fly      跑一趟 SITL，可传 WORLD=corridor8x100_dense.yaml"
	@echo "make evidence TAG=demo-01-01   出全套图（scripts/render_evidence.sh）"
	@echo "make clean    删除 .build/.runs（会删两个工作区与录制，谨慎）"

verify:
	bash scripts/verify_install.sh

check:
	bash tests/run_all.sh

build:
	bash setup/build.sh

demo:
	TAG_PREFIX=$(or $(TAG),demo) SORTIES=2 bash scripts/arms/run_session.sh

fly:
	WORLD_NAME=$(or $(WORLD),forest_hex20_dense.yaml) TAG_PREFIX=$(or $(TAG),sitl) bash scripts/arms/run_session.sh

evidence:
	bash scripts/render_evidence.sh "$(or $(TAG),demo-01-01)"

clean:
	rm -rf .build .runs
