#!/usr/bin/env python3
"""Check every simulated LiDAR scan scheduled between takeoff and LAND/abort.

The producer records successful casts, empty casts, and each skipped tick in
scans.csv. Periodic console reports sample just the most recent cast and are
available for legacy archives when a log file is explicitly passed.
"""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import statistics
import sys


def parse(path):
    """Legacy periodic-log diagnostic, also used by the original accept.py."""
    cast, skip = [], []
    with open(path, encoding="utf-8", errors="replace") as stream:
        for line in stream:
            match = re.search(r"cloud ([\d.]+) Hz.*?cast ([\d.]+) ms, skipped (\d+)", line)
            if match:
                cast.append(float(match[2]))
                skip.append(int(match[3]))
    if not cast:
        return None
    # The first console report may be a startup sample.
    costs = cast[1:] if len(cast) > 2 else cast
    return dict(cast_max=max(costs), cast_p50=statistics.median(costs), skipped=skip[-1], n=len(cast))


def scan_report(path, start_us, end_us, period_us):
    # lidar_imu.py timestamps each window at the exact scheduled start tick.
    first = ((start_us + period_us - 1) // period_us) * period_us
    last = (end_us // period_us) * period_us
    expected = (last - first) // period_us + 1
    if expected <= 0:
        raise ValueError("the flight phase contains no scheduled scan ticks")

    costs = []
    seen = set()
    skipped = 0
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if not {"t_start_us", "cast_ms", "points", "reason"}.issubset(reader.fieldnames or ()):
            raise ValueError("scans.csv lacks t_start_us, cast_ms, points or reason")
        for row in reader:
            stamp = int(row["t_start_us"])
            if not start_us <= stamp <= end_us:
                continue
            if stamp % period_us or stamp in seen:
                raise ValueError(f"scans.csv has an off-grid or duplicate tick at {stamp} us")
            seen.add(stamp)
            reason = row["reason"]
            cost, points = float(row["cast_ms"]), int(row["points"])
            if reason in ("ok", "empty"):
                if not math.isfinite(cost) or cost < 0 or points < 0 or (points == 0) != (reason == "empty"):
                    raise ValueError(f"scans.csv has an invalid cast at {stamp} us")
                costs.append(cost)
            elif reason not in ("behind", "truth_hole") or cost != -1 or points != 0:
                raise ValueError(f"scans.csv has an invalid skip at {stamp} us")
            skipped += reason != "ok"

    return {
        "cast_p50_ms": statistics.median(costs) if costs else None,
        "cast_max_ms": max(costs) if costs else None,
        "skipped": skipped,
        "expected_ticks": expected,
        "recorded_ticks": len(seen),
        "source": "scans.csv",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--scan-hz", type=float, default=10.0)
    parser.add_argument("--cast-max-ms", type=float, default=100.0)
    parser.add_argument("--skip-max", type=int, default=20)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.scan_hz) or not 0 < args.scan_hz <= 1e6:
        parser.error("--scan-hz must be positive and no greater than 1000000")

    try:
        if args.run.is_dir():
            from score_sitl import phase_records

            _, start, end, _, _ = phase_records(args.run / "phase.csv")
            result = scan_report(args.run / "scans.csv", round(start * 1e6), round(end * 1e6),
                                 int(1e6 / args.scan_hz))
            coverage_ok = result["recorded_ticks"] == result["expected_ticks"]
            if not coverage_ok:
                result["error"] = "scans.csv is missing scheduled scan ticks in the flight phase"
        else:
            legacy = parse(args.run)
            if legacy is None:
                raise ValueError("no periodic LiDAR report in the supplied log")
            result = {"cast_p50_ms": legacy["cast_p50"], "cast_max_ms": legacy["cast_max"],
                      "skipped": legacy["skipped"], "source": "periodic_log"}
            coverage_ok = True
    except (OSError, TypeError, ValueError) as error:
        result = {"error": str(error)}
        coverage_ok = False

    max_cost = result.get("cast_max_ms")
    if coverage_ok and max_cost is None:
        result["error"] = "no casts recorded in the flight phase"
    ok = (coverage_ok and max_cost is not None and max_cost <= args.cast_max_ms
          and result["skipped"] <= args.skip_max)
    result["ok"] = ok
    if args.json:
        print(json.dumps(result, allow_nan=False))
    else:
        p50 = result.get("cast_p50_ms")
        parts = []
        if p50 is not None:
            parts += [f"cast_p50_ms={p50:.3f}", f"cast_max_ms={max_cost:.3f}"]
        if "skipped" in result:
            parts.append(f"skipped={result['skipped']}")
        if "expected_ticks" in result:
            parts.append(f"coverage={result['recorded_ticks']}/{result['expected_ticks']} ticks")
        if "error" in result:
            parts.append(result["error"])
        print(" ".join(parts))
    return 0 if ok else 2 if "error" in result else 1


if __name__ == "__main__":
    sys.exit(main())
