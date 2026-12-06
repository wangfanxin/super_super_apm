#!/usr/bin/env python3
"""从一次 SITL 记录核验真实航点、机体净空、路径长度和跟踪。"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

import _paths
from accept import load_csv, pct, read_log

sys.path.insert(0, _paths.SIM_SRC)
from raycast import World  # noqa: E402


def mission_targets(path):
    matches = read_log(path, r"^\s*MISSION_TARGETS\s+(\[.*\])\s*$")
    if len(matches) != 1:
        raise ValueError(f"{path.name}: expected one MISSION_TARGETS record, got {len(matches)}")
    route = np.asarray(json.loads(matches[0][0]), dtype=float)
    if route.ndim != 2 or route.shape[0] < 1 or route.shape[1] != 3 or not np.isfinite(route).all():
        raise ValueError("MISSION_TARGETS must contain finite W-frame [x,y,z] waypoints")
    return route


def phase_records(path):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if not {"t_sim_us", "phase"}.issubset(reader.fieldnames or ()):
            raise ValueError("phase.csv lacks t_sim_us or phase")
        records = []
        for row in reader:
            sim = float(row["t_sim_us"]) * 1e-6
            wall = float(row.get("t_wall") or "nan")
            if np.isfinite(sim) and sim > 0:
                records.append((row["phase"], sim, wall))
    start = next((t for name, t, _ in records if name == "takeoff"), None)
    end = next(((name, t) for name, t, _ in records if name in ("abort", "land")
                and start is not None and t >= start), None)
    if not end or end[1] <= start:
        raise ValueError("phase.csv has no complete takeoff-to-land/abort window")
    done = next((t for name, t, _ in records if name == "done" and t > end[1]), None)
    return records, start, end[1], end[0], done


def truth_samples(path):
    got, error = load_csv(path, ["t_sim_us", "pe", "pn", "pd", "ve", "vn", "vd"])
    if got is None:
        raise ValueError(error)
    values, col, _ = got
    values = values[:, [col[name] for name in ("t_sim_us", "pe", "pn", "pd", "ve", "vn", "vd")]]
    values = values[np.isfinite(values).all(axis=1)]
    if len(values) < 2 or np.any(np.diff(values[:, 0]) <= 0):
        raise ValueError("tap.csv lacks enough strictly increasing truth timestamps")
    return values[:, 0] * 1e-6, values[:, 1:4] * [1, 1, -1], values[:, 4:7] * [1, 1, -1]


def truth_window(time, start, end):
    mask = (time >= start) & (time <= end)
    selected = time[mask]
    if (len(selected) < 2 or selected[0] - start > .20 or end - selected[-1] > .20
            or np.diff(selected).max() > .20):
        raise ValueError("tap.csv does not continuously cover the phase window (maximum gap 0.20 s)")
    return mask


def landing_result(run, done, time, position, velocity, ground_z, speed_limit):
    result = {"status": "unverified", "time_s": done}
    if done is None:
        return result
    # A supervisor 'done' row can also be emitted after a LAND timeout.
    # Confirm the FCU actually disarmed and that independent truth is back on the ground.
    for log in ("fcu_client.log", "supervisor.log"):
        states = read_log(run / log, r"^\[\s*[\d.]+\]\s+landed: armed=(True|False) mode=(\S+)")
        if states:
            break
    if len(states) != 1:
        return result
    armed, mode = states[0]
    height = float(abs(position[-1, 2] - ground_z))
    speed = float(np.linalg.norm(velocity[-1]))
    completed = armed == "False" and mode == "LAND" and height <= .15 and speed <= speed_limit
    return dict(status="completed" if completed else "incomplete", time_s=done,
                truth_time_s=float(time[-1]), fcu_armed=armed == "True", fcu_mode=mode,
                abs_height_change_m=height, max_height_error_m=.15, speed_mps=speed,
                speed_limit_mps=speed_limit)


def percentiles(values):
    return {"p50": pct(values, 50), "p90": pct(values, 90)} if len(values) else None


def descending_speed_summary(values):
    if not len(values):
        return None
    ranked = np.sort(values)[::-1]
    summary = {"peak": float(ranked[0])}
    for percent in (10, 50, 90):
        rank = (percent * len(ranked) + 99) // 100
        summary[f"top{percent}_min"] = float(ranked[rank - 1])
    return summary


def horizontal_speed_summary(time, position, velocity, phases, route, start, end):
    first_position = position[np.searchsorted(time, start), :2]
    goals = np.vstack((first_position, route[:, :2]))
    horizontal = {f"leg{index + 1}" for index, distance in
                  enumerate(np.linalg.norm(np.diff(goals, axis=0), axis=1)) if distance > 0.05}
    begin = next((stamp for name, stamp, _ in phases if name in horizontal and start <= stamp < end), None)
    if begin is None:
        return None
    timestamps = np.r_[begin, time[(time > begin) & (time < end)], end]
    speed = np.interp(timestamps, time, np.linalg.norm(velocity[:, :2], axis=1))
    distance = float(np.dot(np.diff(timestamps), (speed[:-1] + speed[1:]) * 0.5))
    return {"window_s": [begin, end], "duration_s": end - begin,
            "distance_m": distance, "mean_mps": distance / (end - begin)}


def ordered_hits(t, position, route, radius):
    hits, cursor = [], 0
    for target in route:
        distances = np.linalg.norm(position[cursor:] - target, axis=1)
        inside = np.flatnonzero(distances <= radius)
        if not len(inside):
            break
        # 用第一次进入后的连续区间，回头再次经过的点不改写原来的航段分界。
        end = np.flatnonzero(distances[inside[0]:] > radius)
        stop = int(inside[0] + end[0]) if len(end) else len(distances)
        nearest = int(inside[0] + np.argmin(distances[inside[0]:stop]))
        index = cursor + nearest
        hits.append({"index": index, "time_s": float(t[index]), "error_m": float(distances[nearest])})
        cursor = index + 1
    return hits


def path_metrics(position, velocity, route, hits):
    legs, horizontal, cross_track, altitude = [], [], [], []
    length, nominal, reverse = 0.0, 0.0, 0.0
    start = 0
    targets = np.vstack((position[0], route))
    for i, target in enumerate(route):
        complete = i < len(hits)
        end = hits[i]["index"] if complete and i != len(route) - 1 else len(position) - 1
        points = position[start:end + 1]
        delta = target - targets[i]
        direct = float(np.linalg.norm(delta))
        flown = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
        span = float(np.linalg.norm(delta[:2]))
        backed = 0.0
        speed, lateral_error, height_error = np.empty(0), np.empty(0), np.empty(0)
        if span > 0.1:
            offset = points[:, :2] - targets[i, :2]
            tangent = delta[:2] / span
            along = offset @ tangent
            trim = min(0.75, 0.20 * span)
            mid = (along >= trim) & (along <= span - trim)
            mid_pair = mid[:-1] & mid[1:]
            backed = float(np.maximum(-np.diff(along)[mid_pair], 0.0).sum())
            speed = np.linalg.norm(velocity[start:end + 1, :2][mid], axis=1)
            lateral_error = np.abs(offset[mid] @ [-tangent[1], tangent[0]])
            height_error = np.abs(points[mid, 2] - (targets[i, 2] + delta[2] * along[mid] / span))
            horizontal.append(speed)
            cross_track.append(lateral_error)
            altitude.append(height_error)
        legs.append({"waypoint": i + 1, "reached": complete, "direct_m": direct, "flown_m": flown,
                     "path_ratio": flown / direct if complete and direct > 0 else None,
                     "midleg_reverse_m": backed, "midleg_speed_mps": percentiles(speed),
                     "midleg_speed_descending_mps": descending_speed_summary(speed),
                     "cross_track_m": percentiles(lateral_error),
                     "altitude_error_m": percentiles(height_error)})
        reverse += backed
        length += flown
        nominal += direct
        if not complete:
            break
        start = end
    midleg_speeds = np.concatenate(horizontal) if horizontal else np.empty(0)
    return {"flown_m": length, "nominal_m": nominal,
            "path_ratio": length / nominal if len(hits) == len(route) and nominal > 0 else None,
            "midleg_reverse_m": reverse,
            "midleg_speed_mps": percentiles(midleg_speeds),
            "midleg_speed_descending_mps": descending_speed_summary(midleg_speeds),
            "cross_track_m": percentiles(np.concatenate(cross_track)) if cross_track else None,
            "altitude_error_m": percentiles(np.concatenate(altitude)) if altitude else None,
            "legs": legs}


def clearance_samples(position, world, radius):
    """逐样本有符号机体净空，复用仿真中的有限高度障碍和围墙。"""
    trunk = np.full(len(position), np.inf)
    shapes = ((world.obbs, True), (world.boxes, True), (world.pillars, False),
              (getattr(world, "rect_prisms", ()), True))
    for first in range(0, len(position), 128):
        region = slice(first, first + 128)
        points = position[region]
        low_xy, high_xy = points[:, :2].min(axis=0), points[:, :2].max(axis=0)
        x, y, z = points.T[:, :, None]
        for obstacles, is_box in shapes:
            if not len(obstacles):
                continue
            if len(obstacles) > 64:
                # A single point inside one solid bounds the nearest signed distance
                # from above. Solids outside the expanded XY box cannot attain it.
                centers = np.column_stack((obstacles[:, :2], obstacles[:, -2:].mean(axis=1)))
                anchor = centers[np.argmin(np.linalg.norm(centers - points[len(points)//2], axis=1))]
                bound = np.max(np.linalg.norm(points - anchor, axis=1))
                half_x = obstacles[:, 2]
                half_y = obstacles[:, 3] if obstacles.shape[1] == 7 else half_x
                reach = np.hypot(half_x, half_y) if is_box else half_x
                near = ((centers[:, :2] + reach[:, None] >= low_xy - bound) &
                        (centers[:, :2] - reach[:, None] <= high_xy + bound)).all(axis=1)
                obstacles = obstacles[near]
            px, py, size = obstacles[:, :3].T
            dx, dy = x - px, y - py
            low, high = obstacles[:, -2:].T
            dz = np.maximum(low - z, z - high)
            if is_box:
                if obstacles.shape[1] == 7:
                    half_y, yaw = obstacles[:, 3:5].T
                else:
                    half_y = size
                    yaw = obstacles[:, 3] if obstacles.shape[1] == 6 else 0.0
                c, s = np.cos(yaw), np.sin(yaw)
                xx = np.abs(c * dx + s * dy) - size
                yy = np.abs(-s * dx + c * dy) - half_y
                outside = np.hypot(np.maximum(xx, 0), np.maximum(yy, 0))
                inside = np.maximum(xx, yy)
            else:
                inside = np.hypot(dx, dy) - size
                outside = np.maximum(inside, 0)
            sdf = np.hypot(outside, np.maximum(dz, 0)) + np.minimum(np.maximum(inside, dz), 0)
            trunk[region] = np.minimum(trunk[region], sdf.min(axis=1))
    wall = np.full(len(position), np.inf)
    if world.walls:
        (xmin, xmax), (ymin, ymax) = world.walls["x"], world.walls["y"]
        x, y = position[:, :2].T
        wall = np.minimum.reduce([x - xmin, xmax - x, y - ymin, ymax - y])
    if world.ceiling_z is not None:
        wall = np.minimum(wall, world.ceiling_z - position[:, 2])
    return trunk - radius, wall - radius


def clearance(position, world, radius):
    """统计保守球形机体在真值时间窗口内的最小净空。"""
    trunk, wall = clearance_samples(position, world, radius)
    margin = np.minimum(trunk, wall)
    worst = int(np.argmin(margin))
    chord_lower_bound = None
    if len(position) > 1 and np.isfinite(margin[worst]):
        # Signed clearance changes by at most the distance traveled. Combining the
        # two endpoint bounds certifies the whole straight segment between samples.
        chord_length = np.linalg.norm(np.diff(position, axis=0), axis=1)
        chord_lower_bound = float(np.min((margin[:-1] + margin[1:] - chord_length) * .5))
    return {"body_radius_m": radius, "minimum_m": float(margin[worst]) if np.isfinite(margin[worst]) else None,
            "linear_interpolation_lower_bound_m": chord_lower_bound,
            "trunk_minimum_m": float(trunk.min()) if np.isfinite(trunk.min()) else None,
            "walls_ceiling_minimum_m": float(wall.min()) if np.isfinite(wall.min()) else None,
            "worst_xyz_m": position[worst].tolist(),
            "contact_samples": int((margin <= 0).sum()), "sample_count": len(position)}


def direct_leg_obstructions(route, world, radius):
    """用任务航点直连做对照，标出机体包络本来就无法直穿的航段。"""
    blocked = []
    for to_index, (start, end) in enumerate(zip(route, route[1:]), start=2):
        steps = max(2, int(np.ceil(np.linalg.norm(end - start) / .025)) + 1)
        points = np.linspace(start, end, steps)
        trunk, _ = clearance_samples(points, world, radius)
        worst = int(np.argmin(trunk))
        if trunk[worst] <= 0.:
            blocked.append({"from": to_index - 1, "to": to_index,
                            "minimum_trunk_clearance_m": float(trunk[worst]),
                            "xyz_m": points[worst].tolist()})
    return blocked


def native_truth_check(run, world, radius, route, waypoint_radius):
    """Independently score the SITL dynamics state on its own DataFlash clock."""
    binary = run / "flight.BIN"
    if not binary.is_file():
        return None
    from pymavlink import mavutil

    records = []
    log = mavutil.mavlink_connection(str(binary))
    try:
        while (msg := log.recv_match(type="SIM2")) is not None:
            records.append((msg.TimeUS * 1e-6, msg.PE, msg.PN, -msg.PD))
    finally:
        log.close()
    values = np.asarray(records)
    if len(values) < 2 or not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) <= 0):
        raise ValueError("flight.BIN lacks a strictly increasing SIM2 position history")
    time, xyz = values[:, 0], values[:, 1:]
    result = clearance(xyz, world, radius)
    result["source"] = "DataFlash SIM2.PE/PN/-PD, complete on-board recording"
    result["clock"] = "DataFlash TimeUS"
    result["time_range_s"] = [float(time[0]), float(time[-1])]
    result["max_sample_gap_s"] = float(np.diff(time).max())
    result["waypoints_reached"] = len(ordered_hits(time, xyz, route, waypoint_radius))
    return result


def tracking(run, phase, time, position, start, end):
    got, error = load_csv(run / "setpoints.csv", ["cmd_x", "cmd_y", "cmd_z"])
    if got is None:
        return {"error": error}
    samples, col, _ = got
    target = samples[:, [col[name] for name in ("cmd_x", "cmd_y", "cmd_z")]]
    phase_pairs = np.array([(wall, sim) for _, sim, wall in phase if np.isfinite(wall)])
    if ("wire_tx_mono_us" in col and len(phase_pairs) >= 2
            and np.all(np.diff(phase_pairs[:, 0]) > 0) and np.all(np.diff(phase_pairs[:, 1]) >= 0)):
        stamp = samples[:, col["wire_tx_mono_us"]] * 1e-6
        sent = np.interp(stamp, phase_pairs[:, 0], phase_pairs[:, 1], left=np.nan, right=np.nan)
        source = "setpoints.wire_tx_mono_us via phase.t_wall/t_sim_us"
    elif "t_sim_us" in col:
        sent = samples[:, col["t_sim_us"]] * 1e-6
        source = "setpoints.t_sim_us (latest LIO sample)"
    else:
        return {"error": "setpoints.csv has no usable timestamp"}
    valid = ((sent >= max(start, time[0])) & (sent <= min(end, time[-1]))
             & np.isfinite(target).all(axis=1))
    sent = sent[valid]
    if len(sent) < 2 or float(np.ptp(sent)) <= 0.0:
        return {"error": "setpoints.csv has fewer than two distinct timestamps in the truth window",
                "timestamp": source}
    truth = np.column_stack([np.interp(sent, time, axis) for axis in position.T])
    err = truth - target[valid]
    return {"timestamp": source, "samples": len(sent), "window_s": [float(sent.min()), float(sent.max())],
            "xyz_m": percentiles(np.linalg.norm(err, axis=1)),
            "horizontal_m": percentiles(np.linalg.norm(err[:, :2], axis=1)),
            "abs_vertical_m": percentiles(np.abs(err[:, 2]))}


def score(run, world_path, body_radius, waypoint_radius, terminal_speed):
    manifest_path = run / "manifest.json"
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        expected = manifest.get("world", {}).get("sha256")
        if not expected:
            raise ValueError("manifest lacks the recorded world SHA-256")
        if hashlib.sha256(world_path.read_bytes()).hexdigest() != expected:
            raise ValueError("world YAML differs from the recorded sortie")
    route = mission_targets(run / "traj.log")
    phases, start, end, ended_with, done = phase_records(run / "phase.csv")
    t, position, velocity = truth_samples(run / "tap.csv")
    window = truth_window(t, start, end)
    time, truth, speed = t[window], position[window], velocity[window]
    clearance_end = done if done is not None else end
    full_window = truth_window(t, start, clearance_end) if clearance_end != end else window
    landing = landing_result(run, done, t[full_window], position[full_window], velocity[full_window],
                             truth[0, 2], terminal_speed)
    hits = ordered_hits(time, truth, route, waypoint_radius)
    final_error = float(np.linalg.norm(truth[-1] - route[-1]))
    final_speed = float(np.linalg.norm(speed[-1]))
    modes = read_log(run / "traj.log", r"^MISSION_FINAL_MODE (\S+)\s*$")
    if modes and modes not in ([("pass",)], [("settle",)]):
        raise ValueError("invalid or ambiguous MISSION_FINAL_MODE")
    mode = modes[0][0] if modes else "settle"
    terminal = {"mode": mode, "error_m": final_error, "speed_mps": final_speed,
                "speed_limit_mps": terminal_speed if mode == "settle" else None,
                "ok": final_error <= waypoint_radius and (mode == "pass" or final_speed <= terminal_speed)}
    world = World.load(str(world_path))
    margins = clearance(position[full_window], world, body_radius)
    direct_blocks = direct_leg_obstructions(route, world, body_radius)
    followed = tracking(run, phases, t, position, start, end)
    landed = landing["status"] == "completed"
    native = native_truth_check(run, world, body_radius, route, waypoint_radius)
    native_ok = native is None or (native["contact_samples"] == 0
                                   and native["waypoints_reached"] == len(route))
    success = (ended_with == "land" and landed and len(hits) == len(route) and terminal["ok"]
               and margins["contact_samples"] == 0 and margins["minimum_m"] is not None and native_ok)
    status = "pass" if success else "fail"
    if ended_with == "land" and (landing["status"] == "unverified" or "error" in followed):
        status = "insufficient_data"
    return {"status": status, "window_s": [start, end], "clearance_window_s": [start, clearance_end],
            "phase_end": ended_with, "land_phase_done": landed, "landing": landing,
            "waypoints": {"reached": len(hits), "expected": len(route), "radius_m": waypoint_radius,
                          "targets_xyz_m": route.tolist(), "hits": hits},
            "terminal": terminal, "clearance": margins, "native_truth": native,
            "path": path_metrics(truth, speed, route, hits),
            "horizontal_speed": horizontal_speed_summary(t, position, velocity, phases, route, start, end),
            "avoidance": {"blocked_direct_legs": direct_blocks},
            "tracking": followed}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--body-radius", type=float, default=0.18)
    parser.add_argument("--waypoint-radius", type=float, default=0.50)
    parser.add_argument("--terminal-speed", type=float, default=0.40)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    if not all(np.isfinite(value) and value > 0 for value in
               (args.body_radius, args.waypoint_radius, args.terminal_speed)):
        parser.error("radius and speed limits must be positive")
    try:
        result = score(args.run, args.world, args.body_radius, args.waypoint_radius, args.terminal_speed)
    except (OSError, ValueError, KeyError) as error:
        result = {"status": "insufficient_data", "error": str(error)}
    result.update({"run": str(args.run), "world": str(args.world)})
    content = json.dumps(result, indent=2, allow_nan=False)
    print(content)
    if args.json:
        args.json.write_text(content + "\n", encoding="utf-8")
    return {"pass": 0, "fail": 1, "insufficient_data": 2}[result["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
