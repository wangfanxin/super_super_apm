#!/usr/bin/env python3
"""Dispatch mission waypoints to SUPER and forward its native PVA samples."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "bridge_nodes"))

from common import frames  # noqa: E402
from planner import cmd_stream  # noqa: E402


def world_tour(world_path, laps, z=None, verbose=True):
    """Read ordered world-frame waypoints, clamping requests to recorded laps."""
    with Path(world_path).open(encoding="utf-8") as stream:
        mission = yaml.safe_load(stream)["mission"]
    corners = np.asarray(mission["corners"], dtype=float)
    if corners.ndim != 2 or corners.shape[1] not in (2, 3) or not np.isfinite(corners).all():
        raise ValueError("mission.corners must contain finite [x,y] or [x,y,z] waypoints")

    declared = int(mission.get("laps", 0))
    per_lap = len(corners) // declared if declared and len(corners) % declared == 0 else 0
    selected = corners[:min(declared, laps) * per_lap] if per_lap else corners
    if z is not None or selected.shape[1] == 2:
        altitude = float(mission.get("takeoff_alt", 2.0) if z is None else z)
        selected = np.column_stack((selected[:, :2], np.full(len(selected), altitude)))
    if verbose:
        print(f"World mission: {len(selected)} waypoints from {world_path}", flush=True)
    return selected, {
        "declared_laps": declared, "corners_in_world": len(corners), "corners_per_lap": per_lap,
        "laps_requested": laps, "corners_flown": len(selected), "truncated": len(selected) < len(corners),
    }


def square_tour(side_m, laps, z, cx=0.0, cy=0.0, first_hold_s=3.0, vertical_first_m=None):
    h = side_m / 2.0
    ring = np.array([[-h, -h, z], [h, -h, z], [h, h, z], [-h, h, z]])
    ring[:, :2] += [cx, cy]
    corners = np.tile(ring, (max(1, laps), 1))
    if vertical_first_m is not None:
        corners = np.vstack(([cx, cy, vertical_first_m], corners))
    return corners, first_hold_s


def waypoint_velocity(route, i, turn_speed, cruise_speed):
    """Terminal velocity for a pass-through goal. The last goal is a stop."""
    if i == 0 or i == len(route) - 1:
        return np.zeros(3)
    incoming, outgoing = route[i] - route[i - 1], route[i + 1] - route[i]
    a, b = np.linalg.norm(incoming), np.linalg.norm(outgoing)
    if min(a, b) < 1e-6:
        return np.zeros(3)
    u, v = incoming / a, outgoing / b
    cosine = float(np.clip(u @ v, -1.0, 1.0))
    if cosine <= -1.0 + 1e-6:
        return np.zeros(3)
    speed = min(cruise_speed * 0.8, turn_speed / max(0.1, math.sqrt((1.0 - cosine) / 2.0)))
    # Give the passage positive progress along both legs so the splice can
    # continue the turn while the previous trajectory is still active.
    tangent = u + v
    return tangent * (speed / np.linalg.norm(tangent))



def apply_super_reference(msg, ref, calib):
    """Copy native PVA in L and convert the native yaw to the wire compass heading."""
    msg.header.stamp = ref.header.stamp
    msg.position = ref.position
    msg.velocity = ref.velocity
    msg.acceleration = ref.acceleration
    if math.isfinite(ref.yaw):
        yaw = frames.l_to_wire_yaw(ref.yaw, calib)
        if math.isfinite(yaw):
            msg.yaw = yaw
    return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path)
    parser.add_argument("--tour", choices=("world", "square"), default="world")
    parser.add_argument("--square-m", type=float, default=15.0)
    parser.add_argument("--laps", type=int, default=1)
    parser.add_argument("--z", type=float, default=2.0)
    parser.add_argument("--vertical-first-m", type=float)
    parser.add_argument("--first-hold-s", "--vertical-hold-s", type=float, default=3.0)
    parser.add_argument("--hold-s", type=float, default=0.0)
    parser.add_argument("--arrive-m", type=float, default=0.36)
    parser.add_argument("--final-arrive-m", type=float, default=0.38)
    parser.add_argument("--settle-speed", type=float, default=0.28)
    parser.add_argument("--settle-s", type=float, default=0.6)
    parser.add_argument("--leg-timeout-s", type=float, default=35.0)
    parser.add_argument("--flight-speed", type=float, default=2.0)
    parser.add_argument("--corner-speed", type=float, default=0.45)
    parser.add_argument("--pass-by-m", type=float, default=0.34)
    parser.add_argument("--pass-by-long-m", type=float, default=0.55)
    parser.add_argument("--calib-file", type=Path)
    parser.add_argument("--airborne-start", action="store_true",
                        help="wait for the airborne trigger before issuing any command, and settle at the last goal")
    parser.add_argument("--trigger-topic", default="/plan/trigger")
    parser.add_argument("--fcu-altitude", action="store_true",
                        help="use the flight controller's altitude for waypoint arrival")
    parser.add_argument("--super-config", default="super_planner_sitl_2ms.yaml")
    parser.add_argument("--super-config-dir", type=Path, default=ROOT / "hku_super/config")
    parser.add_argument("--odom", default="/lio/robo/odom")
    parser.add_argument("--goal-topic", default="/planning/click_goal")
    parser.add_argument("--super-cmd-topic", default="/planning/pos_cmd")
    parser.add_argument("--cmd-topic", default="/plan/cmd")
    parser.add_argument("--no-super", action="store_true")
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args()

    if args.selftest:
        route = square_tour(15, 1, 2)[0]
        assert len(route) == 4 and np.linalg.norm(waypoint_velocity(route, 1, 0.48, 2.0)) > 0
        assert np.allclose(waypoint_velocity(route, 3, 0.48, 2.0), 0)
        turn = np.array([[0., 0., 2.], [2., 0., 2.], [2., 2., 2.]])
        assert np.allclose(waypoint_velocity(turn, 1, 0.48, 2.0), [0.48, 0.48, 0.])
        turn[2] = [1., math.sqrt(3.), 2.]
        sharp_velocity = waypoint_velocity(turn, 1, 0.48, 2.0)
        assert sharp_velocity @ (turn[1] - turn[0]) > 0
        assert sharp_velocity @ (turn[2] - turn[1]) > 0
        turn[2] = turn[0]
        assert np.allclose(waypoint_velocity(turn, 1, 0.48, 2.0), 0)
        straight = np.array([[0., 0., 2.], [2., 2., 2.], [102., 102., 2.]])
        assert math.isclose(np.linalg.norm(waypoint_velocity(straight, 1, 0.48, 2.0)), 1.6)
        print("SELFTEST PASS")
        return 0
    if args.laps < 1 or args.flight_speed <= 0.0:
        parser.error("--laps and --flight-speed must be positive")
    if args.airborne_start and (args.vertical_first_m is not None or args.calib_file is None):
        parser.error("--airborne-start requires a calibration and a mission without a takeoff leg")
    if args.tour == "world":
        if args.world is None:
            parser.error("--world is required for a world mission")
        route, _ = world_tour(args.world, args.laps)
    else:
        route, _ = square_tour(args.square_m, args.laps, args.z)
    if args.vertical_first_m is not None:
        # SITL's local origin is the physical launch point.
        route = np.vstack(([0.0, 0.0, args.vertical_first_m], route))

    if args.calib_file:
        with args.calib_file.open(encoding="utf-8") as stream:
            calibration = json.load(stream)
        calib = frames.Calib(np.asarray(calibration["R_WL"]), np.asarray(calibration["t_WL"]))
    else:
        calib = frames.Calib.predicted(spawn_heading_deg=0.0, world_axes="body")
    route_l = (calib.R_WL.T @ (route - calib.t_WL).T).T
    passage_velocities = np.zeros_like(route)
    if args.hold_s == 0.0:
        for i in range(len(route)):
            passage_velocities[i] = waypoint_velocity(route, i, args.corner_speed, args.flight_speed)
    print("MISSION_TARGETS " + json.dumps(route.tolist()), flush=True)
    last_start_xy = route[-2, :2] if len(route) > 1 else np.zeros(2)
    final_pass = (not args.airborne_start and args.pass_by_m > 0 and args.hold_s == 0.0
                  and np.any(np.abs(route[-1, :2] - last_start_xy) >= args.arrive_m / 10))
    print("MISSION_FINAL_MODE " + ("pass" if final_pass else "settle"), flush=True)
    print(f"calib L to W: {calib.summary()}", flush=True)

    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import PoseStamped
    from mars_quadrotor_msgs.msg import PositionCommand as Goal
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand as Command
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    def log(line):
        print(line, flush=True)

    def xyz(msg):
        return np.array([msg.x, msg.y, msg.z])

    def put(msg, value):
        msg.x, msg.y, msg.z = map(float, value)

    rclpy.init(args=[])
    node = Node("planner_source_super")
    odom_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
    wire_qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    command_pub = node.create_publisher(Command, args.cmd_topic, wire_qos)
    goal_pub = node.create_publisher(Goal, args.goal_topic + "_pva", 10)
    state = {"position": None, "speed": 0.0, "odom_at": 0.0, "odom_n": 0,
             "ref_at": 0.0, "ref_n": 0, "goal": None, "goal_at": 0.0,
             "horizontal_at": None, "yaw": 0.0,
             "hold_l": None, "failure": None, "started": False, "fcu_alt": None}
    climb = args.vertical_first_m is not None

    def leg_length(i):
        return float(np.linalg.norm(route[i] - (route[i - 1] if i else np.zeros(3))))

    pacer = cmd_stream.TourPacer(
        route, args.hold_s, args.arrive_m, args.settle_speed, args.settle_s,
        args.leg_timeout_s, time.monotonic(), log=log, seg_len_w=leg_length,
        odom_label=args.odom, leg_speed=args.flight_speed, entry_hold_s=args.first_hold_s,
        holds=[args.first_hold_s if climb else args.hold_s, *([args.hold_s] * (len(route) - 1))],
        pass_by_m=args.pass_by_m, pass_by_long_m=args.pass_by_long_m,
        final_arrive_m=args.final_arrive_m, scale_leg_timeout=True,
        final_settle_speed_mps=args.settle_speed, arrival_3d=True, final_pass_by=final_pass,
        arm_above_m=-math.inf if args.airborne_start else 0.50,
        passage_velocities_w=passage_velocities,
    )

    def on_odom(msg):
        orientation = msg.pose.pose.orientation
        rotation = frames.R_from_q([orientation.w, orientation.x, orientation.y, orientation.z])
        position = calib.R_WL @ xyz(msg.pose.pose.position) + calib.t_WL
        velocity = calib.R_WL @ rotation @ xyz(msg.twist.twist.linear)
        if np.isfinite(position).all() and np.isfinite(velocity).all():
            state.update(position=position, velocity=velocity,
                         odom_at=time.monotonic(), odom_n=state["odom_n"] + 1)
            if state["odom_n"] == 1:
                state["yaw"] = frames.l_to_wire_yaw(frames.yaw_from_R(rotation), calib)

    def on_fcu_odom(msg):
        altitude, climb_rate = msg.pose.pose.position.z, msg.twist.twist.linear.z
        if math.isfinite(altitude) and math.isfinite(climb_rate):
            state["fcu_alt"] = altitude, climb_rate, time.monotonic()

    def command():
        msg = Command()
        msg.header.frame_id = cmd_stream.FRAME_L
        msg.trajectory_id = pacer.i_leg + 1
        msg.trajectory_flag = pacer.trajectory_flag
        if state["failure"]:
            msg.trajectory_flag = cmd_stream.TRAJECTROY_STATUS_ABORT
        msg.yaw = state["yaw"]
        return msg

    def on_ref(ref):
        if args.airborne_start and not state["started"]:
            return
        state["ref_at"], state["ref_n"] = time.monotonic(), state["ref_n"] + 1
        if pacer.done or pacer.failed or state["failure"] or (climb and pacer.i_leg == 0):
            return
        msg = apply_super_reference(command(), ref, calib)
        state["yaw"] = msg.yaw
        state["hold_l"] = xyz(ref.position)
        command_pub.publish(msg)

    def publish_hold():
        msg = command()
        msg.header.stamp = node.get_clock().now().to_msg()
        hold = route_l[pacer.i_leg]
        if not pacer.done and not (climb and pacer.i_leg == 0) and state["position"] is not None:
            if state["hold_l"] is None:
                start_hold = state["position"].copy()
                start_hold[2] = route[pacer.i_leg, 2]
                state["hold_l"] = calib.R_WL.T @ (start_hold - calib.t_WL)
            hold = state["hold_l"]
        put(msg.position, hold)
        command_pub.publish(msg)

    def dispatch(now):
        i = pacer.i_leg
        if i == state["goal"] and (now - state["ref_at"] < 0.5 or now - state["goal_at"] < 0.8):
            return
        if goal_pub.get_subscription_count() == 0:
            return
        msg = Goal()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = cmd_stream.FRAME_L
        put(msg.position, route_l[i])
        put(msg.velocity, calib.R_WL.T @ passage_velocities[i])
        msg.trajectory_id = i + 1
        msg.trajectory_flag = cmd_stream.TRAJECTORY_STATUS_READY
        goal_pub.publish(msg)
        state.update(goal=i, goal_at=now)
        log(f"GOAL {i + 1}/{len(route)} → SUPER [PVA] L-frame "
            f"v_out ({msg.velocity.x:.3f}, {msg.velocity.y:.3f}) vz={msg.velocity.z:.3f} "
            f"a=({msg.acceleration.x:.3f},{msg.acceleration.y:.3f},{msg.acceleration.z:.3f})")

    child = None
    if not args.no_super:
        config = args.super_config_dir / args.super_config
        if not config.is_file():
            parser.error(f"SUPER config missing: {config}")
        executable = Path(get_package_prefix("super_planner")) / "lib/super_planner/fsm_node"
        launch = [str(executable), "--ros-args", "-p", f"config_name:={config.resolve()}"]
        if args.airborne_start:
            launch += ["-p", "publish_map_updates:=true"]
        child = subprocess.Popen(launch)

    def fail(reason):
        if state["failure"] is None:
            state["failure"] = reason
            log(f"MISSION FAILED: {reason}")

    def tick():
        now = time.monotonic()
        if child is not None and child.poll() is not None:
            fail(f"SUPER exited with return code {child.returncode}")
        if not state["started"]:
            if not args.airborne_start:
                publish_hold()
            return
        if not pacer.failed and not pacer.done and not state["failure"]:
            if now - state["odom_at"] < 0.4 and state["position"] is not None:
                p_w, v_w = state["position"], state["velocity"]
                if args.fcu_altitude:
                    altitude = state["fcu_alt"]
                    if altitude is not None and now - altitude[2] < 0.4:
                        p_w = np.array([p_w[0], p_w[1], altitude[0]])
                        v_w = np.array([v_w[0], v_w[1], altitude[1]])
                    else:
                        p_w = None
                if p_w is not None:
                    pacer.step(p_w, float(np.linalg.norm(v_w)), now)
            if not (climb and pacer.i_leg == 0) and state["position"] is not None:
                if state["horizontal_at"] is None:
                    state["horizontal_at"] = now
                dispatch(now)
                last_reference = max(state["ref_at"], state["horizontal_at"])
                if now - last_reference > 8.0:
                    fail("SUPER stopped providing trajectory samples")
                elif now - state["odom_at"] > 1.0:
                    fail("LIO odometry stopped")
        if (pacer.done or pacer.failed or state["failure"] or (climb and pacer.i_leg == 0)
                or (not args.airborne_start and now - state["ref_at"] > 0.25)):
            publish_hold()

    def status():
        log(f"[status] odom {state['odom_n']}, SUPER ref {state['ref_n']}, "
            f"leg {pacer.i_leg + 1}/{len(route)}, done={pacer.done}, failed={pacer.failed or bool(state['failure'])}")

    node.create_subscription(Odometry, args.odom, on_odom, odom_qos)
    if args.fcu_altitude:
        node.create_subscription(Odometry, "/fcu/odom", on_fcu_odom, odom_qos)
    node.create_subscription(Goal, args.super_cmd_topic, on_ref, odom_qos)
    trigger_qos = QoSProfile(depth=1) if args.airborne_start else wire_qos
    node.create_subscription(PoseStamped, args.trigger_topic, lambda _: state.update(started=True), trigger_qos)
    node.create_timer(0.02, tick)
    node.create_timer(2.0, status)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                child.terminate()
                try:
                    child.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if pacer.failed or state["failure"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
