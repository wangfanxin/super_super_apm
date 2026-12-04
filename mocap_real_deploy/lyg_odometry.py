#!/usr/bin/env python3
"""Publish LYG rigid-body odometry and an optional fixed marker obstacle cloud."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import NamedTuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge_nodes"))

from common import frames


_GRID_M = 0.05
_MAX_GRID_CELLS = 500_000
_MARKER_MOVEMENT_M = 0.05
_MIN_VELOCITY_DT_S = 0.003
_MAX_VELOCITY_DT_S = 0.20
_MAX_STEP_SPEED_MPS = 5.0
_CLOUD_INTERVAL_S = 0.10
_FRAME_RESTART_GAP_S = 0.50


class OdometrySample(NamedTuple):
    position: np.ndarray
    orientation_wxyz: np.ndarray
    velocity_flu: np.ndarray


def position_enu(rigid):
    return np.array((rigid.X, rigid.Y, rigid.Z), dtype=float) / 1000.0


def rotation_enu_flu(rigid):
    """Apply the legacy sender's Euler convention, then convert NED/FRD to ENU/FLU."""
    if not rigid.HasField("eulerAngle"):
        return None
    euler = rigid.eulerAngle
    roll, pitch, yaw = map(math.radians, (euler.Y, euler.X, -euler.Z))
    if not all(math.isfinite(component) for component in (roll, pitch, yaw)):
        return None
    c, s = math.cos(roll), math.sin(roll)
    roll_matrix = np.array(((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c)))
    ned_frd = frames.R_z(yaw) @ frames.R_y(pitch) @ roll_matrix
    return frames.P_NED_ENU @ ned_frd @ frames.F_FRD_FLU


def read_obstacles(path, rigid_id):
    if path is None:
        return {}
    with Path(path).open(encoding="utf-8") as source:
        entries = json.load(source)
    if not isinstance(entries, list) or not entries:
        raise ValueError("Obstacle file must contain a nonempty JSON list")
    obstacles = {}
    grid_cells = 0
    for entry in entries:
        if not isinstance(entry, dict) or set(entry) != {"id", "radius_m"}:
            raise ValueError("Each obstacle must have id and radius_m")
        marker, radius = entry["id"], entry["radius_m"]
        if type(marker) is not int or not 0 <= marker <= 0xFFFFFFFF or marker == rigid_id or marker in obstacles:
            raise ValueError(f"Invalid or duplicate obstacle ID: {marker!r}")
        if type(radius) not in (float, int) or not 0 < radius <= _GRID_M * _MAX_GRID_CELLS ** (1 / 3):
            raise ValueError(f"Invalid obstacle radius for marker {marker}: {radius!r}")
        grid_cells += (2 * math.ceil(radius / _GRID_M) + 1) ** 3
        if grid_cells > _MAX_GRID_CELLS:
            raise ValueError("Obstacle geometry exceeds the bounded 5 cm cloud resolution")
        obstacles[marker] = float(radius)
    return obstacles


def sphere_points(center, radius):
    """Represent the occupied volume and the six extrema in metres."""
    n = math.ceil(radius / _GRID_M)
    axis = np.linspace(-radius, radius, 2 * n + 1)
    x, y, z = np.meshgrid(axis, axis, axis, indexing="ij")
    inside = x * x + y * y + z * z <= radius * radius
    return np.column_stack((x[inside], y[inside], z[inside])) + center


class LygTracker:
    def __init__(self, rigid_id, obstacles):
        self.rigid_id = rigid_id
        self.obstacles = obstacles
        self.required = {rigid_id, *obstacles}
        self.last_frame = -1
        self.last_frame_time = None
        self.previous = None
        self.centers = {}
        self.points = None
        self.fault = None

    def _observed(self, frame):
        tracked = {}
        for rigid in frame.rigidBodys:
            marker = rigid.Id
            if not rigid.IsTrack or marker not in self.required:
                continue
            if marker in tracked:
                return {}
            position = position_enu(rigid)
            if np.isfinite(position).all():
                tracked[marker] = (rigid, position)
        return tracked

    def update(self, frame, now):
        """Withhold data until pose, velocity and every declared marker are valid."""
        if self.fault or frame.FrameId == self.last_frame:
            return None
        if frame.FrameId < self.last_frame:
            # A restarted publisher can reuse smaller IDs. Give the bridge's
            # 0.25 s staleness check time to see the gap, and never reuse the
            # preceding velocity sample or reset the obstacle anchors.
            if now - self.last_frame_time < _FRAME_RESTART_GAP_S:
                return None
            self.previous = None
        self.last_frame = frame.FrameId
        self.last_frame_time = now
        tracked = self._observed(frame)
        for marker, center in self.centers.items():
            if marker in tracked and np.linalg.norm(tracked[marker][1] - center) > _MARKER_MOVEMENT_M:
                self.fault = f"Obstacle marker {marker} moved; check the room and restart"
                return None
        if tracked.keys() != self.required:
            self.previous = None
            return None

        rigid, position = tracked[self.rigid_id]
        rotation = rotation_enu_flu(rigid)
        if rotation is None:
            self.previous = None
            return None
        if self.obstacles and not self.centers:
            self.centers = {marker: tracked[marker][1] for marker in self.obstacles}
            self.points = np.concatenate([
                sphere_points(center, self.obstacles[marker]) for marker, center in self.centers.items()
            ])

        previous = self.previous
        self.previous = (now, position)
        if previous is None:
            return None
        delta_t = now - previous[0]
        if not _MIN_VELOCITY_DT_S <= delta_t <= _MAX_VELOCITY_DT_S:
            return None
        velocity = (position - previous[1]) / delta_t
        if np.linalg.norm(velocity) > _MAX_STEP_SPEED_MPS:
            self.previous = None
            return None

        return OdometrySample(position, frames.q_from_R(rotation), rotation.T @ velocity)


def lyg_frame_type():
    """Declare the subset of LYG wire fields consumed by the adapter."""
    from google.protobuf import descriptor_pb2, message_factory

    schema = descriptor_pb2.FileDescriptorProto(
        name="lyg_receiver.proto", package="lyg_receiver", syntax="proto3"
    )
    field = descriptor_pb2.FieldDescriptorProto
    euler = schema.message_type.add(name="Euler")
    rigid = schema.message_type.add(name="Rigid")
    frame = schema.message_type.add(name="Frame")
    for vector, first_tag in ((euler, 1), (rigid, 3)):
        for tag, axis in enumerate("XYZ", start=first_tag):
            vector.field.add(name=axis, number=tag, type=field.TYPE_FLOAT)
    rigid.field.add(name="Id", number=1, type=field.TYPE_UINT32)
    rigid.field.add(name="IsTrack", number=10, type=field.TYPE_BOOL)
    rigid.field.add(name="eulerAngle", number=14, type=field.TYPE_MESSAGE, type_name=".lyg_receiver.Euler")
    frame.field.add(name="FrameId", number=1, type=field.TYPE_UINT32)
    frame.field.add(
        name="rigidBodys", number=4, type=field.TYPE_MESSAGE, type_name=".lyg_receiver.Rigid",
        label=field.LABEL_REPEATED,
    )
    return message_factory.GetMessages([schema])["lyg_receiver.Frame"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="LYG motion capture hostname or IP")
    parser.add_argument("--port", type=int, default=6868)
    parser.add_argument("--rigid-id", type=int, default=0)
    parser.add_argument("--obstacles", type=Path, help="JSON file of fixed obstacle marker IDs and radii")
    parser.add_argument("--odom-topic", default="/real/mocap/odom")
    parser.add_argument("--cloud-topic", default="/real/mocap/cloud")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 0 <= args.rigid_id <= 0xFFFFFFFF:
        parser.error("Invalid port or rigid body ID")
    try:
        tracker = LygTracker(args.rigid_id, read_obstacles(args.obstacles, args.rigid_id))
        frame_type = lyg_frame_type()
    except (ImportError, OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))

    from builtin_interfaces.msg import Time
    from google.protobuf.message import DecodeError
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField
    import zmq

    rclpy.init(args=[])
    node = rclpy.create_node("lyg_odometry")
    odom_pub = node.create_publisher(Odometry, args.odom_topic, qos_profile_sensor_data)
    cloud_pub = node.create_publisher(PointCloud2, args.cloud_topic, qos_profile_sensor_data) if tracker.obstacles else None
    with zmq.Context() as context, context.socket(zmq.SUB) as subscription:
        subscription.setsockopt(zmq.LINGER, 0)
        subscription.setsockopt(zmq.CONFLATE, 1)
        subscription.setsockopt(zmq.SUBSCRIBE, b"")
        host = args.host
        if ":" in host:
            subscription.setsockopt(zmq.IPV6, 1)
            host = f"[{host.strip('[]')}]"
        subscription.connect(f"tcp://{host}:{args.port}")
        next_cloud_s = 0.0
        cloud = None
        fault_logged = False

        def read_frame():
            nonlocal next_cloud_s, cloud, fault_logged
            try:
                data = subscription.recv(zmq.DONTWAIT)
            except zmq.Again:
                return
            now = time.monotonic()
            # The camera's clock is not synchronized to the ROS host.
            seconds, nanoseconds = divmod(time.time_ns(), 1_000_000_000)
            frame = frame_type()
            try:
                frame.ParseFromString(data)
            except DecodeError:
                tracker.previous = None
                return
            sample = tracker.update(frame, now)
            if tracker.fault and not fault_logged:
                node.get_logger().error(tracker.fault)
                fault_logged = True
            if sample is None:
                return

            stamp = Time(sec=seconds, nanosec=nanoseconds)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "world"
            odom.child_frame_id = "base_link"
            p, q, v = (tuple(map(float, component)) for component in sample)
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = p
            orientation = odom.pose.pose.orientation
            orientation.w, orientation.x, orientation.y, orientation.z = q
            odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = v
            odom_pub.publish(odom)

            if cloud_pub is not None and now >= next_cloud_s:
                if cloud is None:
                    cloud = PointCloud2()
                    cloud.header.frame_id = "world"
                    cloud.height, cloud.width = 1, len(tracker.points)
                    cloud.fields = [
                        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(("x", "y", "z", "intensity"))
                    ]
                    cloud.point_step, cloud.row_step = 16, 16 * cloud.width
                    cloud.is_dense = True
                    points = np.empty((cloud.width, 4), dtype="<f4")
                    points[:, :3] = tracker.points
                    points[:, 3] = 50.0
                    cloud.data = points.tobytes()
                cloud.header.stamp = stamp
                cloud_pub.publish(cloud)
                next_cloud_s = now + _CLOUD_INTERVAL_S

        node.create_timer(0.005, read_frame)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except RuntimeError:
            # SIGTERM can invalidate the ROS wait set between executor checks.
            if rclpy.ok():
                raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
