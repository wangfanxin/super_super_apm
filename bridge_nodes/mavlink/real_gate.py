"""Read-only checks for enabling and continuing a real Guided mission."""

from dataclasses import dataclass
import math


# MAVLink EKF_STATUS_FLAGS and MAV_LANDED_STATE values.
_EKF_ATTITUDE = 1 << 0
_EKF_VELOCITY_HORIZ = 1 << 1
_EKF_POS_HORIZ_REL = 1 << 3
_EKF_POS_HORIZ_ABS = 1 << 4
_EKF_POS_VERT_ABS = 1 << 5
_EKF_CONST_POS_MODE = 1 << 7
_EKF_UNINITIALIZED = 1 << 10
_EKF_REQUIRED = _EKF_ATTITUDE | _EKF_VELOCITY_HORIZ | _EKF_POS_VERT_ABS
_EKF_HORIZONTAL = _EKF_POS_HORIZ_REL | _EKF_POS_HORIZ_ABS
_EKF_INVALID = _EKF_CONST_POS_MODE | _EKF_UNINITIALIZED
_LANDED_STATE_IN_AIR = 2


def _fresh(now, stamp_us, max_age):
    return stamp_us > 0 and 0 <= now - stamp_us / 1_000_000.0 <= max_age


def _finite_xyz(values):
    try:
        if isinstance(values, (str, bytes)):
            return None
        x, y, z = values
        xyz = (float(x), float(y), float(z))
    except (TypeError, ValueError, OverflowError):
        return None
    return xyz if all(math.isfinite(value) for value in xyz) else None


@dataclass(frozen=True)
class RealMissionGate:
    """Compare FCU and external-navigation states in the same calibrated world frame."""

    mission_z: float
    max_xy_error: float = 0.50
    max_z_error: float = 0.25
    start_z_tolerance: float = 0.30
    max_start_speed: float = 0.30
    max_heartbeat_age: float = 2.5
    max_position_age: float = 0.30
    max_ekf_age: float = 1.0
    max_landed_age: float = 1.0

    def __post_init__(self):
        if not math.isfinite(self.mission_z):
            raise ValueError("Mission altitude must be finite")
        for name in (
            "max_xy_error", "max_z_error", "start_z_tolerance", "max_start_speed",
            "max_heartbeat_age", "max_position_age", "max_ekf_age", "max_landed_age",
        ):
            limit = getattr(self, name)
            if not math.isfinite(limit) or limit <= 0:
                raise ValueError(f"{name} must be finite and greater than zero")

    def readiness(self, state, now, nav_ok, lio_position_w, *, start=False):
        """Return the first failure reason, or None when all checks pass."""
        if not _fresh(now, state.last_heartbeat_us, self.max_heartbeat_age):
            return "FCU heartbeat is missing or stale"
        if not state.armed or state.mode != "GUIDED":
            return "FCU must be armed and in GUIDED"
        if not _fresh(now, state.last_landed_us, self.max_landed_age):
            return "FCU landed state is missing or stale"
        if state.landed_state != _LANDED_STATE_IN_AIR:
            return "FCU must report IN_AIR"
        if not _fresh(now, state.last_ekf_us, self.max_ekf_age):
            return "FCU EKF status is missing or stale"
        flags = state.ekf_flags
        required_ok = (flags & _EKF_REQUIRED) == _EKF_REQUIRED
        if (flags & _EKF_INVALID) or not required_ok or not (flags & _EKF_HORIZONTAL):
            return "FCU EKF does not report valid attitude, horizontal position and velocity, and vertical position"
        if not _fresh(now, state.last_position_us, self.max_position_age):
            return "FCU local position is missing or stale"
        if not nav_ok:
            return "No fresh accepted external odometry"
        fcu_position = _finite_xyz(state.pos)
        fcu_velocity = _finite_xyz(state.vel)
        lio_position = _finite_xyz(lio_position_w)
        if fcu_position is None or fcu_velocity is None or lio_position is None:
            return "FCU or external navigation position/velocity is invalid"

        xy_error = math.hypot(fcu_position[0] - lio_position[0], fcu_position[1] - lio_position[1])
        if xy_error > self.max_xy_error:
            return f"FCU/external navigation horizontal mismatch {xy_error:.2f} m exceeds {self.max_xy_error:.2f} m"
        z_error = abs(fcu_position[2] - lio_position[2])
        if z_error > self.max_z_error:
            return f"FCU/external navigation altitude mismatch {z_error:.2f} m exceeds {self.max_z_error:.2f} m"
        if start and abs(fcu_position[2] - self.mission_z) > self.start_z_tolerance:
            return f"Hover within {self.start_z_tolerance:.2f} m of mission altitude {self.mission_z:.2f} m"
        if start and math.hypot(*fcu_velocity) > self.max_start_speed:
            return f"Hover at or below {self.max_start_speed:.2f} m/s before starting"
        return None
