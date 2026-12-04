#!/usr/bin/env python3
"""Assemble a real session from site inputs and supervise its ROS processes."""

import argparse
from datetime import datetime
from importlib import import_module
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "bridge_nodes"), str(ROOT)]
from common.waypoints import read_waypoints

SIM_CALIB = ROOT / "calib/calib.json"
SIM_PLANNER = ROOT / "hku_super/config/super_planner_sitl_2ms.yaml"
LIO_BASE = ROOT / "slam/config/livox_360.yaml"
MID360_NETWORK = ROOT / "slam/livox_ros_driver2/config/MID360_config.json"
MOCAP_ODOM = "/real/mocap/odom"
MOCAP_CLOUD = "/real/mocap/cloud"
REAL_PVA = "/real/plan/cmd"
REAL_TRIGGER = "/real/plan/trigger"


def setting(key):
    value = os.environ.get(key, "").strip()
    if not value:
        raise ValueError(f"Set {key} in the deployment's site.env")
    return value


def file_setting(key, default=None):
    path = Path(os.environ.get(key) or default or setting(key)).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"{key} is not a file: {path}")
    return path


def number(key, default=None, *, positive=False):
    value = float(os.environ.get(key) or (setting(key) if default is None else default))
    if not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"{key} must be finite" + (" and positive" if positive else ""))
    return value


def load_calibration():
    path = file_setting("REAL_CALIB")
    if path.samefile(SIM_CALIB):
        raise ValueError("REAL_CALIB must align this site's planning frame with the FCU local ENU frame")
    data = json.loads(path.read_text())
    rotation, translation = np.asarray(data["R_WL"], float), np.asarray(data["t_WL"], float)
    if (rotation.shape != (3, 3) or translation.shape != (3,)
            or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5)
            or not np.allclose(rotation[:, 2], [0, 0, 1], atol=1e-5)):
        raise ValueError("REAL_CALIB must be a proper yaw-only rotation and a finite ENU translation")
    return path, translation


def planner_profile(source, altitude_l):
    ground = number("REAL_GROUND_L_M")
    ceiling = number("REAL_CEILING_L_M")
    radius = number("REAL_ROBOT_RADIUS_M", positive=True)
    speed = number("REAL_SPEED_MPS", 0.5, positive=True)
    if not ground + radius < altitude_l < ceiling - radius:
        raise ValueError("Mission height in the planning frame must clear both virtual planes by the robot radius")
    config = yaml.safe_load(SIM_PLANNER.read_text())
    config["super_planner"].update(robot_r=radius, emergency_max_jerk=5.0)
    config["traj_opt"]["boundary"].update(max_vel=speed, max_acc=1.0, max_jerk=2.0)
    rog = config["rog_map"]
    rog.update(virtual_ground_height=ground, virtual_ceil_height=ceiling)
    if source == "mocap":
        rog["ros_callback"].update(
            cloud_topic=MOCAP_CLOUD, odom_topic=MOCAP_ODOM, ray_origin_odom_topic="")
        rog["raycasting"].update(enable=False, ray_range=[0.0, 100.0])
    return config, speed


def lio_profile():
    override = file_setting("REAL_LIO_CONFIG", ROOT / "slam/config/livox_360_real.yaml")
    config = yaml.safe_load(LIO_BASE.read_text())
    params = config["/**"]["ros__parameters"]
    params.update(yaml.safe_load(override.read_text())["/**"]["ros__parameters"])
    if (params["lio.sensor.lidar_type"] != 1
            or params["lio.kf.level_with_launch_floor"]
            or params["lio.kf.track_level_floor"]):
        raise ValueError("Real Super-LIO needs MID-360 CustomMsg and both simulation floor options disabled")
    return config


def mid360_network():
    if os.environ.get("LIVOX_CONFIG"):
        data = json.loads(file_setting("LIVOX_CONFIG").read_text(encoding="utf-8"))
        if "MID360" not in data:
            raise ValueError("LIVOX_CONFIG needs a MID360 driver network configuration")
        return data
    host = ipaddress.IPv4Address(setting("LIVOX_HOST_IP"))
    lidar = ipaddress.IPv4Address(setting("LIVOX_LIDAR_IP"))
    if host == lidar or any(p.is_unspecified or p.is_loopback or p.is_multicast for p in (host, lidar)):
        raise ValueError("Supply distinct unicast IPv4 addresses for the Orin Ethernet port and MID-360")
    data = json.loads(MID360_NETWORK.read_text(encoding="utf-8"))
    network = data["MID360"]["host_net_info"]
    for field in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
        network[field] = str(host)
    data["lidar_configs"][0]["ip"] = str(lidar)
    return data


def mocap_host():
    host = setting("MOCAP_HOST")
    if host.startswith("[") and host.endswith("]"):
        host = host[1:-1]
    try:
        return str(ipaddress.ip_address(host))
    except ValueError:
        label = r"[a-zA-Z0-9](?:[a-zA-Z0-9-]{0,61}[a-zA-Z0-9])?"
        if len(host) > 254 or not re.fullmatch(rf"{label}(?:\.{label})*\.?", host):
            raise ValueError("MOCAP_HOST must be an IP address or hostname, without a port") from None
        return host


def verify_runtime(source, stage):
    modules = ["rclpy", "nav_msgs.msg"]
    if source == "mocap":
        modules += ["builtin_interfaces.msg", "sensor_msgs.msg", "zmq", "google.protobuf.message_factory"]
    if stage != "sensor":
        modules += ["pymavlink.mavutil", "quadrotor_msgs.msg", "std_msgs.msg", "geometry_msgs.msg"]
    if stage == "mission":
        modules += ["mars_quadrotor_msgs.msg", "std_srvs.srv"]
    for module in modules:
        try:
            import_module(module)
        except ImportError as exc:
            raise ValueError(f"Cannot import {module}: {exc}. Activate the ROS Python venv, install "
                             f"requirements.txt, and build with make deploy MODE=real REAL_SOURCE={source}.") from exc
    if source == "mocap":
        from mocap_real_deploy.lyg_odometry import lyg_frame_type
        try:
            lyg_frame_type()
        except (AttributeError, ImportError, TypeError) as exc:
            raise ValueError(f"Cannot load the LYG Protobuf decoder: {exc}. Install requirements.txt in this venv.") from exc


def sensor_commands(source, stage, out):
    if source == "lio":
        configs = {"lio_real.yaml": lio_profile(), "mid360_used.json": mid360_network()}
        install = Path(setting("LIO_WS")) / "install"
        executable = install / "super_lio/lib/super_lio/super_lio_node"
        driver_node = install / "livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
        driver_launch = install / "livox_ros_driver2/share/livox_ros_driver2/launch_ROS2/mid360_real_launch.py"
        if not (os.access(executable, os.X_OK) and os.access(driver_node, os.X_OK) and driver_launch.is_file()):
            raise ValueError("Build the full driver and Super-LIO with make deploy MODE=real REAL_SOURCE=lio")
        commands = {
            "mid360": ["ros2", "launch", "livox_ros_driver2", "mid360_real_launch.py",
                       f"config:={out / 'mid360_used.json'}"],
            "super_lio": [str(executable), "--ros-args", "--params-file", str(out / "lio_real.yaml")],
        }
        return commands, "/lio/robo/odom", configs

    host = mocap_host()
    port = int(os.environ.get("MOCAP_PORT", "6868"))
    rigid_id = int(os.environ.get("MOCAP_RIGID_ID", "0"))
    if not 1 <= port <= 65535 or not 0 <= rigid_id <= 0xFFFFFFFF:
        raise ValueError("Choose a valid mocap port and an unsigned 32-bit rigid ID")
    cmd = [sys.executable, str(ROOT / "mocap_real_deploy/lyg_odometry.py"),
           "--host", host, "--port", str(port),
           "--rigid-id", str(rigid_id), "--odom-topic", MOCAP_ODOM, "--cloud-topic", MOCAP_CLOUD]
    if stage == "mission" or os.environ.get("MOCAP_OBSTACLES"):
        obstacle_path = file_setting("MOCAP_OBSTACLES")
        from mocap_real_deploy.lyg_odometry import read_obstacles
        read_obstacles(obstacle_path, rigid_id)
        cmd += ["--obstacles", str(obstacle_path)]
    return {"lyg_odometry": cmd}, MOCAP_ODOM, {}


def assemble(source, stage, out):
    commands, odom, configs = sensor_commands(source, stage, out)
    if stage == "sensor":
        return commands, configs

    calib, translation = load_calibration()
    link = setting("FCU_LINK")
    sysid = int(setting("FCU_SYSID"))
    if not 1 <= sysid <= 255:
        raise ValueError("FCU_SYSID must be the intended vehicle's MAVLink system ID")
    if not link.startswith(("/dev/", "tcp:", "udpin:", "udpout:")):
        raise ValueError("FCU_LINK must select the actual serial device or a MAVLink router endpoint")
    if link.startswith("/dev/"):
        if not Path(link).exists():
            raise ValueError(f"FCU serial device does not exist: {link}")
        if not os.access(link, os.R_OK | os.W_OK):
            raise ValueError(f"Cannot read and write FCU serial device {link}; check its permissions and group membership")
    bridge = [sys.executable, str(ROOT / "bridge_nodes/mavlink/bridge_node.py"),
              "--real-stage", stage, "--real-target-system", str(sysid),
              "--mav", link, "--calib-file", str(calib), "--lio-topic", odom,
              "--cmd-topic", REAL_PVA, "--trigger-topic", REAL_TRIGGER,
              "--nav-hz", "20", "--nav-quality", "0", "--wire-hz", "20",
              "--nav-max-age-s", "0.25", "--silence-abort-s", "0.25",
              "--fields", "posvelacc", "--fcu-odom-topic", "/fcu/odom",
              "--nav-log", str(out / "nav.csv"), "--wire-log", str(out / "wire.csv"),
              "--setpoint-log", str(out / "setpoints.csv")]
    if link.startswith("/dev/"):
        baud = int(setting("FCU_BAUD"))
        if baud <= 0:
            raise ValueError("FCU_BAUD must match the actual serial port")
        bridge += ["--real-baud", str(baud)]
    if stage == "mission":
        planner = Path(setting("WS_SUPER")) / "install/super_planner/lib/super_planner/fsm_node"
        if not os.access(planner, os.X_OK):
            raise ValueError(f"Build SUPER with make deploy MODE=real REAL_SOURCE={source}")
        route = read_waypoints(file_setting("WAYPOINTS" if os.environ.get("WAYPOINTS") else "REAL_MISSION"))
        altitude_w = route["takeoff_alt"]
        configs["waypoints_used.yaml"] = {"mission": route}
        effective_config, speed = planner_profile(source, altitude_w - translation[2])
        configs["planner_real.yaml"] = effective_config
        bridge += ["--real-mission-z", str(altitude_w)]
        commands["super"] = [
            sys.executable, str(ROOT / "bridge_nodes/thin/planner_source_super.py"),
            "--world", str(out / "waypoints_used.yaml"), "--calib-file", str(calib),
            "--odom", odom, "--airborne-start", "--fcu-altitude",
            "--trigger-topic", REAL_TRIGGER, "--cmd-topic", REAL_PVA,
            "--flight-speed", str(speed), "--super-config-dir", str(out),
            "--super-config", "planner_real.yaml",
        ]
    commands["fcu_bridge"] = bridge
    return commands, configs


def supervise(commands, out):
    children = {}

    def signal_children(signum):
        for process in children.values():
            try:
                os.killpg(process.pid, signum)
            except ProcessLookupError:
                pass

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        for name, argv in commands.items():
            with (out / f"{name}.log").open("wb") as stream:
                children[name] = subprocess.Popen(
                    argv, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        print(f"Logs: {out}", flush=True)
        print("For a manually flown GUIDED hover, call /real/start_mission only in mission stage.", flush=True)
        while True:
            for name, child in children.items():
                if child.poll() is not None:
                    print(f"{name} exited; see {out / (name + '.log')}", file=sys.stderr)
                    return child.returncode or 1
            time.sleep(0.1)
    except KeyboardInterrupt:
        return 130
    finally:
        signal_children(signal.SIGINT)
        deadline = time.monotonic() + 4
        for child in children.values():
            try:
                child.wait(timeout=max(0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        if any(child.poll() is None for child in children.values()):
            signal_children(signal.SIGTERM)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", choices=("lio", "mocap"))
    parser.add_argument("--check", action="store_true", help="validate configuration without starting processes")
    args = parser.parse_args()
    stage = os.environ.get("REAL_STAGE", "sensor")
    if stage not in ("sensor", "nav", "mission"):
        parser.error("REAL_STAGE must be sensor, nav or mission")
    name = f"{args.source}-{datetime.now():%Y%m%d-%H%M%S-%f}"
    out = Path(setting("LIO_LOGS")).expanduser().resolve() / name
    try:
        commands, configs = assemble(args.source, stage, out)
        verify_runtime(args.source, stage)
    except (OSError, ValueError, KeyError, TypeError, ImportError, yaml.YAMLError) as error:
        parser.error(str(error))
    print(f"Real source={args.source}, stage={stage}; processes: {', '.join(commands)}")
    if args.check:
        return 0
    out.mkdir(parents=True)
    for name, config in configs.items():
        contents = json.dumps(config, indent=2) + "\n" if name.endswith(".json") else yaml.safe_dump(config, sort_keys=False)
        (out / name).write_text(contents, encoding="utf-8")
    return supervise(commands, out)


if __name__ == "__main__":
    raise SystemExit(main())
