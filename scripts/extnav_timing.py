#!/usr/bin/env python3
"""Compare flight-controller timestamps to the IMU-stamped LIO sample for each VISP packet.

    python3 scripts/extnav_timing.py /path/to/old/run /path/to/new/run [--json]

All differences are in milliseconds relative to source measurement time. First fit
the FCU clock to the simulator clock using native SIM2 and tap horizontal velocity. Then
match VISP.RTimeUS exactly to the bridge's nav.csv t_feed_us to recover the
original LIO t_us. Positive differences mean later than this source sample.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from pymavlink import mavutil


def read_flight(path):
    sim_rows, visual_rows, params = [], [], {}
    log = mavutil.mavlink_connection(str(path))
    try:
        while (m := log.recv_match(type=["SIM2", "VISP", "PARM"])) is not None:
            if m.get_type() == "SIM2":
                sim_rows.append((m.TimeUS * 1e-6, m.PN, m.PE, m.VN, m.VE))
            elif m.get_type() == "VISP":
                visual_rows.append((m.RTimeUS, m.TimeUS, m.CTimeMS))
            elif m.Name in ("VISO_DELAY_MS", "SERIAL0_BAUD", "ATC_INPUT_TC"):
                params[m.Name] = float(m.Value)
    finally:
        log.close()
    if not sim_rows or not visual_rows or "VISO_DELAY_MS" not in params:
        raise ValueError("requires SIM2, VISP, and logged VISO_DELAY_MS")
    return np.asarray(sim_rows), visual_rows, params


def fit_clock(sim, tap_t, tap_ne, tap_vel, event=None, hint=None):
    moving = sim[np.hypot(sim[:, 3], sim[:, 4]) > 0.45]
    tap_moving = tap_t[np.linalg.norm(tap_vel, axis=1) > 0.45]
    if len(moving) < 20 or len(tap_moving) < 20:
        raise ValueError("insufficient horizontal motion to register clocks")
    guess = np.median(moving[:, 0]) - np.median(tap_moving) if hint is None else hint
    if event is not None:
        moving = moving[np.abs(moving[:, 0] - guess - event) <= 5]
    # Both streams record the same physical trajectory. Use moving times where
    # the full search interval is covered so the candidate fits are comparable.
    moving = moving[(moving[:, 0] - guess > tap_t[0] + 2) & (moving[:, 0] - guess < tap_t[-1] - 2)]
    if len(moving) < 20 or np.linalg.norm(np.std(moving[:, 3:5], axis=0)) < 0.07:
        raise ValueError("too few overlapping truth samples to register clocks")

    def difference(offset, reference, values):
        query = moving[:, 0] - offset
        interp = np.column_stack([np.interp(query, tap_t, axis) for axis in reference.T])
        return np.linalg.norm(values - interp, axis=1)

    def velocity_loss(offset):
        # Direct SIM_STATE velocity avoids accumulated tap position error after
        # missing packets. Cap the influence of isolated, mistimed TCP bursts.
        return np.mean(np.minimum(difference(offset, tap_vel, moving[:, 3:5]), 0.12) ** 2)

    for radius, step in ((2, 0.05), (0.05, 0.001), (0.001, 0.00005)):
        grid = np.arange(guess - radius, guess + radius + 0.5 * step, step)
        losses = [velocity_loss(offset) for offset in grid]
        index = int(np.argmin(losses))
        if radius == 2 and index in (0, len(grid) - 1):
            raise ValueError("clock fit reached the search boundary")
        guess = float(grid[index])
    xy_error = difference(guess, tap_ne, moving[:, 1:3])
    return guess, float(np.sqrt(np.mean(xy_error ** 2)))


def timing_stats(residual, selection):
    if not selection.any():
        return None
    return {"n": int(selection.sum()), **{
        key: dict(zip(("p10", "median", "p90"), np.percentile(value[selection], (10, 50, 90))))
        for key, value in residual.items()
    }}


def analyze(run, event_s):
    sim, vision, params = read_flight(run / "flight.BIN")
    tap_path = run / "tap.csv"
    with tap_path.open() as stream:
        clock = "t_sim_us" if "t_sim_us" in next(csv.reader(stream)) else "t_us"
    tap = np.genfromtxt(tap_path, delimiter=",", names=True,
                       usecols=(clock, "pn", "pe", "pd", "vn", "ve"))
    tap_t = tap[clock] * 1e-6
    tap_ne = np.column_stack((tap["pn"], tap["pe"]))
    tap_vel = np.column_stack((tap["vn"], tap["ve"]))
    offset, fit_rms = fit_clock(sim, tap_t, tap_ne, tap_vel)
    with (run / "nav.csv").open() as stream:
        source = {int(row["t_feed_us"]): int(row["t_us"]) for row in csv.DictReader(stream)
                  if int(row["refused"]) == 0 and int(row["t_feed_us"]) > 0}
    pairs = [(source[remote], rx, corrected) for remote, rx, corrected in vision if remote in source]
    if not pairs:
        raise ValueError("no VISP.RTimeUS matches nav.csv t_feed_us")
    stamp, rx, corrected = np.array(pairs, dtype=np.int64).T
    sim_s = stamp * 1e-6
    def residual(clock_offset):
        source_ms = stamp * 1e-3 + clock_offset * 1000
        return {"rx_ms": rx * 1e-3 - source_ms, "corrected_ms": corrected - source_ms,
                "minus_viso_ms": corrected - params["VISO_DELAY_MS"] - source_ms}
    score = json.loads((run / "score.json").read_text())
    window = score["window_s"]
    flight = (sim_s >= window[0]) & (sim_s <= window[1])
    if event_s is None:
        # score.json stores the coordinates of the worst actual sample, rounded.
        # Restrict matching to the same clearance-scoring interval.
        clearance_window = score.get("clearance_window_s", window)
        idx = np.flatnonzero((tap_t >= clearance_window[0]) & (tap_t <= clearance_window[1]))
        truth_enu = np.column_stack((tap_ne[:, 1], tap_ne[:, 0], -tap["pd"]))
        worst = score["clearance"]["worst_xyz_m"]
        distances = np.linalg.norm(truth_enu[idx] - worst, axis=1)
        if distances.min() > 0.002:
            raise ValueError("could not locate the scored closest sample in tap.csv")
        event_s = float(tap_t[idx[np.argmin(distances)]])
    try:
        event_offset, event_rms = fit_clock(sim, tap_t, tap_ne, tap_vel, event=event_s, hint=offset)
    except ValueError:
        # A stationary hover cannot identify a local time shift.
        event_offset, event_rms = offset, None
    return {
        "run": run.name, "params": params, "clock_offset_s": offset, "clock_fit_xy_rms_m": fit_rms,
        "event_clock_offset_s": event_offset, "event_clock_fit_xy_rms_m": event_rms,
        "visp_samples": len(vision), "matched_samples": len(pairs), "flight_window_s": window,
        "score_min_clearance_m": score["clearance"]["minimum_m"], "event_s": event_s,
        "event_half_window_s": 2, "flight": timing_stats(residual(offset), flight),
        "event": timing_stats(residual(event_offset), np.abs(sim_s - event_s) <= 2),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", type=Path, help="archived sortie directories")
    parser.add_argument("--event-s", type=float, help="simulator time (s); defaults to minimum truth clearance")
    parser.add_argument("--json", action="store_true", help="include 10th/50th/90th percentiles in JSON")
    args = parser.parse_args()
    results = []
    for run in args.runs:
        try:
            results.append(analyze(run, args.event_s))
        except (OSError, ValueError, KeyError) as error:
            parser.exit(1, f"{run}: {error}\n")
    if args.json:
        print(json.dumps(results, indent=2, allow_nan=False))
        return
    for result in results:
        print(f"{result['run']}  VISP matches {result['matched_samples']}/{result['visp_samples']}  "
              f"FCU minus simulator {result['clock_offset_s']:.6f} s  XY RMS {1000 * result['clock_fit_xy_rms_m']:.1f} mm")
        print(f"Parameters {result['params']}, event {result['event_s']:.3f} s")
        print("window         samples  receive     corrected     corrected minus VISO_DELAY (median ms from source)")
        for name in ("flight", "event"):
            group = result[name]
            if group is not None:
                print(f"{name:12} {group['n']:8d}  {group['rx_ms']['median']:7.1f}  "
                      f"{group['corrected_ms']['median']:12.1f}  {group['minus_viso_ms']['median']:12.1f}")


if __name__ == "__main__":
    main()
