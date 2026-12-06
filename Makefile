# One-line entry points; each target just calls the script that owns the logic.
.PHONY: help deploy verify check build demo run fly evidence clean

MODE ?= sim
REAL_SOURCE ?= lio
ifeq ($(MODE),sim)
else ifneq ($(MODE),real)
$(error MODE must be sim or real)
endif
ifeq ($(REAL_SOURCE),lio)
else ifneq ($(REAL_SOURCE),mocap)
$(error REAL_SOURCE must be lio or mocap)
endif

help:
	@echo "make deploy   检查依赖，构建锁定版本的 SITL 和两个 ROS 工作区，再验收环境"
	@echo "make deploy MODE=real REAL_SOURCE=lio|mocap   构建真机工作区"
	@echo "make run MODE=real REAL_SOURCE=lio|mocap     读取对应实机现场配置启动"
	@echo "make verify   环境自检（ROS/依赖/ArduPilot/tap/构建/静态门禁）"
	@echo "make build    构建两个 colcon 工作区（setup/build.sh）"
	@echo "make check    无飞行门禁（tests/run_all.sh）"
	@echo "make demo     同一配置跑两趟六边形 SITL"
	@echo "make fly      默认 4 m/s 跑一趟 SITL，可传 WORLD=corridor8x100_dense.yaml"
	@echo "WAYPOINTS=/path/to/route.yaml   为仿真或真机指定同格式的航点文件"
	@echo "make evidence TAG=demo-01-01   从一次录制重建图册"
	@echo "make clean    删除 .build/.runs（会删两个工作区与录制，谨慎）"

verify:
ifeq ($(MODE),real)
	REAL_ENV="$(REAL_ENV)" WAYPOINTS="$(WAYPOINTS)" bash $(REAL_SOURCE)_real_deploy/run.sh --check
else
	bash scripts/verify_install.sh
endif

deploy:
ifeq ($(MODE),real)
	MODE=real REAL_SOURCE="$(REAL_SOURCE)" bash setup/build.sh
else
	bash scripts/verify_install.sh --dependencies
	bash setup/fetch_ardupilot.sh --build
	@if ! bash setup/patch_ardupilot_tap.sh --check; then bash setup/patch_ardupilot_tap.sh --build; fi
	bash setup/build.sh
	bash scripts/verify_install.sh
endif

check:
	bash tests/run_all.sh

build:
	MODE="$(MODE)" REAL_SOURCE="$(REAL_SOURCE)" bash setup/build.sh

demo:
	MODE=sim WAYPOINTS="$(WAYPOINTS)" TAG_PREFIX=$(or $(TAG),demo) SORTIES=2 bash scripts/arms/run_session.sh

run fly:
ifeq ($(MODE),real)
	REAL_ENV="$(REAL_ENV)" WAYPOINTS="$(WAYPOINTS)" bash $(REAL_SOURCE)_real_deploy/run.sh
else
	MODE=sim WAYPOINTS="$(WAYPOINTS)" WORLD_NAME=$(or $(WORLD),forest_hex20_dense.yaml) TAG_PREFIX=$(or $(TAG),sitl) bash scripts/arms/run_session.sh
endif

evidence:
	bash scripts/render_evidence.sh "$(or $(TAG),demo-01-01)"

clean:
	rm -rf .build .runs
