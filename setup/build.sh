#!/usr/bin/env bash
# =============================================================================
#  setup/build.sh -- create the two colcon workspaces inside .build/ and build them.
#
#  What it does (idempotent):
#    1. .build/ws_super/src/{super_planner,rog_map,mars_quadrotor_msgs}
#         -> symlinks into hku_super/...              (the planner we integrate)
#    2. .build/lio_ws/src/{super_lio,basic,livox_ros_driver2,quadrotor_msgs}
#         -> symlinks into slam/... + fcu_interface/msgs/quadrotor_msgs
#    3. colcon build (Release) in both workspaces
#
#  ArduPilot SITL is NOT built here -- it is a 1.5 GB checkout.  Run setup/fetch_ardupilot.sh first
#  (or point ARDUPILOT_ROOT at an existing checkout); this script only reports whether it is present.
#
#    bash setup/build.sh [--no-lio]
# =============================================================================
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
. "$HERE/env.sh"
set +u
if [ -z "${ROS_DISTRO:-}" ]; then
  echo 'Source ROS 2 Humble or Jazzy before building.' >&2
  exit 2
fi
build_jobs=${CMAKE_BUILD_PARALLEL_LEVEL:-${JOBS:-2}}
if [[ ! "$build_jobs" =~ ^[1-9][0-9]*$ ]]; then
  echo "Expected a positive build job count, got '$build_jobs'." >&2
  exit 2
fi
export CMAKE_BUILD_PARALLEL_LEVEL="$build_jobs"
# colcon-cmake supplies its own Make job count unless MAKEFLAGS sets one.
export MAKEFLAGS="-j$build_jobs"

BUILD_LIO=1
[ "${1:-}" = "--no-lio" ] && BUILD_LIO=0

echo "==================== release build"
dsh_env_summary
echo

# ---- 1/2. super workspace -------------------------------------------------------
echo "== linking the planner into $WS_SUPER"
mkdir -p "$WS_SUPER/src"
for p in super_planner rog_map mars_uav_sim/mars_quadrotor_msgs; do
  ln -sfn "$SUPER_PLANNER_ROOT/$p" "$WS_SUPER/src/$(basename "$p")"
done
ls -l "$WS_SUPER/src" | sed 's/^/   /'

echo "== colcon build (super_planner)"
# TWO PHASES on purpose: `super_planner/CMakeLists.txt` calls find_package(mars_quadrotor_msgs) but its
# package.xml does NOT declare that dependency, so colcon is free to configure super_planner before the
# message package is installed -- measured: "Could not find a package configuration file provided by
# mars_quadrotor_msgs".  Phase 1 builds the dependencies, phase 2 (with their install/ sourced) builds
# the planner.  The ordered build is what a human does by hand the second time.
set +u
( cd "$WS_SUPER" && colcon build --executor sequential --packages-select mars_quadrotor_msgs rog_map \
      --cmake-args -DCMAKE_BUILD_TYPE=Release ) 2>&1 | tail -4
# shellcheck disable=SC1091
. "$WS_SUPER/install/setup.bash"
( cd "$WS_SUPER" && colcon build --executor sequential --packages-select super_planner \
      --cmake-args -DCMAKE_BUILD_TYPE=Release ) 2>&1 | tail -6
set -u
if [ -x "$WS_SUPER/install/super_planner/lib/super_planner/fsm_node" ]; then
  echo "   fsm_node: $(ls -l "$WS_SUPER/install/super_planner/lib/super_planner/fsm_node" | awk '{print $5, $6, $7, $8}')"
else
  echo "   !! fsm_node was not produced -- see the build log above" >&2
  exit 1
fi

# ---- 3/4. lio workspace ---------------------------------------------------------
if [ "$BUILD_LIO" -eq 1 ]; then
  echo
  echo "== linking Super-LIO into $LIO_WS"
  mkdir -p "$LIO_WS/src"
  for p in super_lio basic; do
    ln -sfn "$SLAM_ROOT/$p" "$LIO_WS/src/$p"
  done
  if ! cmp -s "$SLAM_ROOT/livox_ros_driver2/package_ROS2.xml" "$SLAM_ROOT/livox_ros_driver2/package.xml"; then
    cp "$SLAM_ROOT/livox_ros_driver2/package_ROS2.xml" "$SLAM_ROOT/livox_ros_driver2/package.xml"
  fi
  ln -sfn "$SLAM_ROOT/livox_ros_driver2" "$LIO_WS/src/livox_ros_driver2"
  ln -sfn "$ARDUPILOT_DIR/msgs/quadrotor_msgs" "$LIO_WS/src/quadrotor_msgs"
  ls -l "$LIO_WS/src" | sed 's/^/   /'

  echo "== colcon build (lio: super_lio + livox driver + msgs)"
  set +u
  ( cd "$LIO_WS" && colcon build --executor sequential --packages-select basic livox_ros_driver2 quadrotor_msgs super_lio \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DDISTRO_ROS="$ROS_DISTRO" -DROS_EDITION=ROS2 \
      -DLIVOX_MESSAGES_ONLY=ON ) 2>&1 | tail -12
  set -u
fi

echo
echo "== ArduPilot SITL"
if [ -x "$ARDUPILOT_ROOT/build/sitl/bin/arducopter" ]; then
  echo "   found: $ARDUPILOT_ROOT/build/sitl/bin/arducopter"
  if [ -x "$ARDUPILOT_ROOT/build/sitl/bin/arducopter.tap-patched" ]; then
    echo "   native-state SITL also present: arducopter.tap-patched"
  fi
  echo "   make fly builds the native-state SITL automatically when needed."
else
  echo "   NOT built.  Run:  bash setup/fetch_ardupilot.sh --build"
  echo "   or:               ARDUPILOT_ROOT=/existing/ardupilot bash setup/run_hex.sh <tag>"
fi
echo
echo "BUILD: done"
