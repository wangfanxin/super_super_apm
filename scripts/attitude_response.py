#!/usr/bin/env python3
"""Measure horizontal acceleration and tilt response on the ArduPilot DataFlash clock.

    python3 scripts/attitude_response.py /path/to/old/run /path/to/new/flight.BIN

Requires numpy and pymavlink. Input is the logged PSCN/PSCE horizontal acceleration
target, including position/velocity feedback. ANG contains the attitude target after
input shaping and the measured attitude. For comparison, each tilt is expressed as
a horizontal acceleration using AC_PosControl::get_thrust_vector()'s vertical -g.
This equivalent acceleration describes thrust direction. When SIM2 is present,
its native simulated velocity provides an independent acceleration measurement
by a centered time derivative. A positive fitted lag means the output follows
the input. Subsample lag estimates depend on linear interpolation.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from pymavlink import mavutil


LAGS_S = np.arange(-250, 351, 5) / 1000
FIELDS = {
    "PSCN": ("DVN", "TAN"),
    "PSCE": ("DVE", "TAE"),
    "ANG": ("DesRoll", "DesPitch", "DesYaw", "Roll", "Pitch", "Yaw"),
    "SIM2": ("VN", "VE"),
}


def read_channels(path, fields=FIELDS):
    rows = {name: [] for name in fields}
    input_tc = None
    log = mavutil.mavlink_connection(str(path))
    try:
        while (message := log.recv_match(type=[*fields, "PARM"])) is not None:
            name = message.get_type()
            if name == "PARM":
                if message.Name == "ATC_INPUT_TC":
                    input_tc = float(message.Value)
                continue
            rows[name].append([message.TimeUS * 1e-6,
                               *(getattr(message, key) for key in fields[name])])
    finally:
        log.close()
    channels = {}
    for name, values in rows.items():
        if name == "SIM2" and not values:
            continue
        if len(values) < 3:
            raise ValueError(f"missing or insufficient {name} samples")
        data = np.asarray(values)
        data = data[np.isfinite(data).all(axis=1)]
        if len(data) < 3 or np.any(np.diff(data[:, 0]) <= 0):
            raise ValueError(f"invalid {name} timestamps or values")
        channels[name] = data
    return channels, input_tc


def tilt_acceleration(roll_deg, pitch_deg, yaw_deg):
    """Horizontal projection of -body-Z scaled to a vertical acceleration of -g."""
    roll, pitch, yaw = np.deg2rad([roll_deg, pitch_deg, yaw_deg])
    longitudinal = -np.tan(pitch)
    lateral = np.tan(roll) / np.cos(pitch)
    return 9.80665 * np.column_stack((
        longitudinal * np.cos(yaw) - lateral * np.sin(yaw),
        longitudinal * np.sin(yaw) + lateral * np.cos(yaw),
    ))


def interpolate(t, values, query):
    return np.column_stack([np.interp(query, t, axis) for axis in values.T])


def best_lag(input_t, input_xy, output_t, output_xy):
    if np.linalg.norm(np.std(interpolate(input_t, input_xy, output_t), axis=0)) < 0.05:
        raise ValueError("insufficient horizontal acceleration variation to identify a delay")
    errors = np.array([
        np.sqrt(np.mean((output_xy - interpolate(input_t, input_xy, output_t - lag)) ** 2))
        for lag in LAGS_S
    ])
    best = int(np.argmin(errors))
    return {
        "lag_ms": round(1000 * LAGS_S[best]),
        "rms_zero_mss": float(errors[LAGS_S == 0].item()),
        "rms_best_mss": float(errors[best]),
        "at_search_limit": best in (0, len(errors) - 1),
    }


def fit_drag(channels, times, acceleration):
    """Reconstruct thrust along true body −Z with vertical acceleration accounted for."""
    sim = channels["SIM"]
    q = sim[:, 1:5]
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    body_z = np.column_stack((2 * (x*z + w*y), 2 * (y*z - w*x), 1 - 2 * (x*x + y*y)))
    z_axis = interpolate(sim[:, 0], body_z, times)
    if np.any(z_axis[:, 2] < 0.1):
        raise ValueError("drag fit requires upright flight")
    thrust_ne = (acceleration[:, 2:] - 9.80665) * z_axis[:, :2] / z_axis[:, 2:]
    force = thrust_ne - acceleration[:, :2]
    truth = channels["SIM2"]
    velocity = interpolate(truth[:, 0], truth[:, 1:3], times)
    selected = np.linalg.norm(velocity, axis=1) > 0.4
    force, velocity = force[selected], velocity[selected]
    if len(velocity) < 20:
        raise ValueError("insufficient actual speed to fit horizontal drag")
    k = float(np.sum(velocity * force) / np.sum(velocity**2))
    slopes, *_ = np.linalg.lstsq(np.column_stack((velocity, np.ones(len(velocity)))), force, rcond=None)
    pid = np.column_stack([np.interp(times[selected], channels[axis][:, 0], channels[axis][:, 1])
                           for axis in ("PIDN", "PIDE")])
    yaw_true = np.unwrap(np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)))
    ang = channels["ANG"]
    yaw_est = np.interp(times[selected], ang[:, 0], np.unwrap(np.radians(ang[:, -1])))
    error = (np.degrees(yaw_est - np.interp(times[selected], sim[:, 0], yaw_true)) + 180) % 360 - 180
    return {"n": len(velocity), "k_per_s": k, "fit_matrix_rows_vN_vE_intercept_cols_aN_aE": slopes.tolist(),
            "rms_zero_mss": float(np.sqrt(np.mean(force**2))),
            "rms_fit_mss": float(np.sqrt(np.mean((force-k*velocity)**2))),
            "integral_share_along_velocity": float(np.sum(pid*velocity) / np.sum(force*velocity)),
            "yaw_estimate_minus_truth_deg_p10_p50_p90": np.percentile(error, [10, 50, 90]).tolist()}


def analyze(path, min_speed, include_drag=False):
    path = path / "flight.BIN" if path.is_dir() else path
    fields = dict(FIELDS)
    if include_drag:
        fields.update(SIM=("Q1", "Q2", "Q3", "Q4"), SIM2=("VN", "VE", "VD"), PIDN=("I",), PIDE=("I",))
    channels, input_tc = read_channels(path, fields)
    north, east, attitude = (channels[key] for key in ("PSCN", "PSCE", "ANG"))
    t, ang_t = north[:, 0], attitude[:, 0]
    east_at_north = interpolate(east[:, 0], east[:, 1:], t)
    speed = np.hypot(north[:, 1], east_at_north[:, 0])
    target = np.column_stack((north[:, 2], east_at_north[:, 1]))
    target_tilt = tilt_acceleration(*attitude[:, 1:4].T)
    measured_tilt = tilt_acceleration(*attitude[:, 4:7].T)

    # Use identical moving samples at every tested lag. Exclude the start/end and
    # any interior logger outage so interpolation cannot bridge missing data.
    keep = speed > min_speed
    for times in (t, east[:, 0], ang_t):
        keep &= (t >= times[0] + LAGS_S[-1]) & (t <= times[-1] + LAGS_S[0])
        for gap in np.flatnonzero(np.diff(times) > 3 * np.median(np.diff(times))):
            keep &= (t < times[gap] + LAGS_S[0]) | (t > times[gap + 1] + LAGS_S[-1])
    if keep.sum() < 20:
        raise ValueError(f"only {keep.sum()} moving samples above {min_speed:g} m/s")
    out_t = t[keep]
    tilt_out = interpolate(ang_t, target_tilt, out_t)
    actual_out = interpolate(ang_t, measured_tilt, out_t)
    stages = {
        "accel target -> tilt target": best_lag(t, target, out_t, tilt_out),
        "tilt target -> measured tilt": best_lag(ang_t, target_tilt, out_t, actual_out),
    }
    sim_hz, drag = None, None
    if "SIM2" in channels:
        truth = channels["SIM2"]
        sim_t = truth[:, 0]
        # Symmetric differences suppress frame-to-frame velocity quantization.
        # Drop edge or outage windows instead of inventing a velocity sample.
        half = 0.035
        valid = (out_t >= sim_t[0] + half) & (out_t <= sim_t[-1] - half)
        for gap in np.flatnonzero(np.diff(sim_t) > max(half, 3 * np.median(np.diff(sim_t)))):
            valid &= (out_t < sim_t[gap] - half) | (out_t > sim_t[gap + 1] + half)
        at = out_t[valid]
        if len(at) >= 20:
            v_before = interpolate(sim_t, truth[:, 1:], at - half)
            v_after = interpolate(sim_t, truth[:, 1:], at + half)
            accel = (v_after - v_before) / (2 * half)
            stages["accel target -> SIM2 dV/dt"] = best_lag(t, target, at, accel[:, :2])
            if include_drag:
                drag = fit_drag(channels, at, accel)
        sim_hz = float(1 / np.median(np.diff(sim_t)))
    return {
        "file": str(path), "samples": int(keep.sum()), "min_speed_mps": min_speed,
        "psc_hz": float(1 / np.median(np.diff(t))),
        "ang_hz": float(1 / np.median(np.diff(ang_t))), "atc_input_tc_s": input_tc,
        "sim2_hz": sim_hz, "stages": stages, **({"drag": drag} if include_drag else {}),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="+", type=Path, help="run directories or individual DataFlash .BIN files")
    parser.add_argument("--min-speed", type=float, default=0.45, help="minimum desired horizontal speed in m/s")
    parser.add_argument("--json", action="store_true", help="emit machine-readable per-run results")
    parser.add_argument("--drag", action="store_true", help="fit SITL drag and integral contributions from SIM/SIM2/PIDN/PIDE")
    args = parser.parse_args()
    results = []
    for path in args.logs:
        try:
            results.append(analyze(path, args.min_speed, args.drag))
        except (OSError, ValueError, AttributeError) as error:
            parser.exit(1, f"{path}: {error}\n")
    if args.json:
        print(json.dumps(results, indent=2))
        return
    for run in results:
        input_tc = run['atc_input_tc_s']
        tc_label = f"{input_tc:.3f} s" if input_tc is not None else "unlogged"
        rates = f"PSC/ANG {run['psc_hz']:.1f}/{run['ang_hz']:.1f} Hz"
        if run['sim2_hz'] is not None:
            rates += f", SIM2 {run['sim2_hz']:.1f} Hz centered 70 ms dV/dt"
        print(f"{run['file']}  |  ATC_INPUT_TC={tc_label}, {run['samples']} moving samples, {rates}")
        print(f"{'stage':32} {'lag (ms)':>8}  {'RMSE at 0 / best (m/s²)':>25}")
        for stage, fit in run["stages"].items():
            boundary = "  (search boundary)" if fit['at_search_limit'] else ""
            print(f"{stage:32} {fit['lag_ms']:8}  {fit['rms_zero_mss']:14.3f} / {fit['rms_best_mss']:.3f}{boundary}")
        if run.get("drag"):
            fit = run["drag"]
            print(f"Horizontal drag k={fit['k_per_s']:.3f} /s, per-axis RMS {fit['rms_zero_mss']:.3f} -> "
                  f"{fit['rms_fit_mss']:.3f} m/s², integral share {fit['integral_share_along_velocity']:.1%}")


if __name__ == "__main__":
    main()
