"""Read a fixed-height route shared by the simulator and the real launcher."""

from pathlib import Path

import numpy as np
import yaml


def read_waypoints(path):
    mission = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["mission"]
    altitude = float(mission["takeoff_alt"])
    points = np.asarray(mission["corners"], dtype=float)
    if (points.ndim != 2 or not len(points) or points.shape[1] not in (2, 3)
            or not np.isfinite(points).all() or not np.isfinite(altitude)):
        raise ValueError("Waypoints need a finite mission.takeoff_alt and finite [E,N] or [E,N,U] corners")
    if points.shape[1] == 3 and not np.allclose(points[:, 2], altitude, atol=1e-6, rtol=0):
        raise ValueError("All waypoints must have the same height as mission.takeoff_alt")
    return {"takeoff_alt": altitude,
            "corners": [[float(e), float(n), altitude] for e, n in points[:, :2]]}
