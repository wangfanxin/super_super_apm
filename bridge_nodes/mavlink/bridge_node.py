#!/usr/bin/env python3
"""The BRIDGE's ROS-facing half: it consumes the PLAN box's command stream and drives MAVLink 84.

THE ARROW THIS FILE IS.  `_stage/refactor-bridge-plan.md` section 5, change 2: until F1 the thing that
streamed message 84 was the FSM (`fsm/mission_fsm.py::pump`, 50 Hz, from a `nav_msgs/Path` it had walked
itself).  F1 moves that to the transport, and the input is not a Path but the plan box's own command
stream: `/plan/cmd`, `quadrotor_msgs/msg/PositionCommand`, in L.  Nothing about the WIRE changes -- the
wire rate stays 50 Hz, because 50 Hz is what every mission-A sortie flew and `ARCHITECTURE.md:251-258`
explains that 50 is the firmware's own ceiling -- but the PUBLISHER may run faster, and the plan box's
does (100 Hz, its own timer).

WHY A RELAY AND NOT A SUBSCRIPTION THAT WRITES ON ARRIVAL.  Two independent numbers, deliberately:

  * the PUBLISHER owns its content rate (ego's `traj_server` is a 10 ms timer; `rectangle_source.py`'s
    stream is a 10 ms timer too);
  * the WIRE owns its rate, and it is 50 Hz.

A subscriber that wrote a setpoint per message would put the wire rate under the plan box's control -- so
a plan box that decided to publish at 400 Hz would quadruple the FCU's setpoint load, and one that
published at 4 Hz (which is exactly what the S3 shadow stream did, `_stage/refactor-S3-frames-and-discrepancies.txt`
section 1.3) would starve the position loop.  `tick()` therefore sends at most ONE setpoint per due tick,
taken from the NEWEST sample, and the achieved rate is counted here.

WHAT IT ALSO OWNS: the liveness of the stream it is carrying.  "The plan box has stopped talking" and "the
plan box says COMPLETED" are two different facts, and until F1 they were the SAME fact to the consumer
(`_await_next_leg` returned "no more legs" on a timeout, `legs()` returned `None` -- not an error -- and
the mission landed; `_stage/refactor-bridge-plan.md` section 2(e)).  The relay counts the samples, and
`stalled_reason()` turns silence into a NAMED abort the mission can act on.  It is **not** the supervisor:
the authority to abort is not the transport's (section 8 item 4), so this file reports and the mission
decides.

usage: imported by `fsm/mission_fsm.py` (F1: in the mission's process, one MAVLink link, one writer) and by
       `bridge/bridge_node.py`'s own main() (F2: its own process, its own endpoint)
"""
from __future__ import annotations

import json
import math
import os
import sys

# the explicit external-nav refusal table (module-level so it is unit-testable without ROS/MAVLink)
from mavlink import nav_gates
import time

import numpy as np

# THE REPO ROOT ON THE PATH: this file is run BY PATH (`python3 bridge/bridge_node.py`), so Python's first
# sys.path entry is `bridge/`, not the repository -- MEASURED the hard way, as a bridge process that died
# with `ModuleNotFoundError: No module named 'planner'` two seconds into a sortie.
# bridge_nodes/ is the module root: common/, planner/ and mavlink/ are importable from here.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pymavlink import mavutil

from planner.cmd_stream import (CmdSample, FRAME_L, TRAJECTORY_STATUS_COMPLETED,
                                TRAJECTORY_STATUS_EMPTY, TRAJECTORY_STATUS_READY)

#: The frame names the relay accepts on `header.frame_id`.  `lio_world` is ours; `world` is ego's name for
#: its own planning world, which is the same frame under a different name (the adopted interface, section
#: 3.3: "a parameter, not a shim").  A message in any OTHER frame is REFUSED rather than converted by
#: guesswork -- a setpoint whose frame is unknown is the defect class this refactor exists to remove.
DEFAULT_FRAME_IDS = (FRAME_L, "world")


class CmdRelay:
    """Consumes `/plan/cmd` (L) and puts the newest sample on MAVLink 84 at `rate_hz`.

    The relay does not own a clock of its own: `tick(now)` is called from the mission's 50 Hz loop, so the
    wire is driven by the process that already runs at that rate, and the F2 split (a bridge process with
    its own loop) reuses the same object unchanged.
    """

    def __init__(self, bridge, calib, rate_hz=50.0, frame_ids=DEFAULT_FRAME_IDS, fields="pos",
                 yaw_rad=None, log=None, silence_abort_s=3.0, topic="/plan/cmd",
                 ff_vel_max=0.0, ff_acc_max=0.0, ff_acc_slew=0.0, ff_acc_zero_z=False):
        self.bridge = bridge
        self.calib = calib
        self.rate_hz = float(rate_hz)
        self.period = 1.0 / self.rate_hz
        self.frame_ids = tuple(frame_ids)
        self.fields = fields
        self.yaw_rad = yaw_rad
        self.log = log or (lambda s: None)
        self.topic = topic
        self.silence_abort_s = float(silence_abort_s)
        #: feed-forward clamps (0 = off).  See the `--ff-*` argument block for why they exist.
        self.ff_vel_max = float(ff_vel_max)
        self.ff_acc_max = float(ff_acc_max)
        self.ff_acc_slew = float(ff_acc_slew)
        self.ff_acc_zero_z = bool(ff_acc_zero_z)
        self._last_v = None
        self._last_a = None
        # F1 (2026-12-01): the wire must carry the thin layer's own command sequence.  The relay used to
        # send whatever sample was newest when its own 100 Hz tick fired, so a phase mismatch between the
        # 100 Hz publisher and the tick RE-SENT a sample on one tick and SKIPPED one on the next.  A skip
        # doubles the position step and the velocity step (measured 14-16 m/s^2 at the wire while the
        # published /plan/cmd stream is smooth at <=6.3).  BRIDGE_INTERP=1 interpolates between the last
        # two received samples at the tick time instead, so every sample is carried once, smoothly.
        import os as _os
        self.interp = (_os.environ.get("BRIDGE_INTERP", "0") == "1")
        self._prev = None
        self._prev_wall = None
        self.vstep = (_os.environ.get("BRIDGE_VSTEP", "0") == "1")
        # ---- ADAPTIVE REFERENCE GOVERNOR (owner 2026-12-01: "one method for many speeds") ----------------
        # The similarity-scaled experiments showed the limiting factor is the closed-loop bandwidth: raising
        # the plan speed raises the (cmd - FCU) tracking error everywhere, and the tracking tail then breaks
        # the mission criteria.  This governor closes that loop on the WIRE: it measures the tracking error
        # (FCU EKF position vs the command it is being given), and when the error exceeds `E_HI` it throttles
        # the *progress* of the forwarded reference (blend the sample toward the last sent one) until the
        # error falls back under `E_LO`.  ONE error budget, no per-speed tuning: the same rule slows the
        # reference on any map/any speed that the plant cannot follow.
        # ---- COMMAND LEAD COMPENSATION (option C', owner "one method") ---------------------------------
        # The measured closed-loop lag is ~0.4 s (ArduPilot velocity loop time constant; FLIGHT-ANALYSIS
        # section 38.2).  The mission criteria compare truth with the PLAN, so that lag shows up directly as
        # `deep(v) = tau * v`.  Instead of raising the loop gains (they are already at the stability limit:
        # 5.8/3.6 was rejected), advance the command along its own velocity by `lead_s * v`: one TIME constant,
        # the same for every speed, so the correction grows automatically with v and needs no per-speed tuning.
        self.lead_s = float(_os.environ.get("BRIDGE_LEAD_S", "0.0"))
        # ---- PVA CONSISTENCY (owner 2026-12-02: "why does it overshoot?") ------------------------------
        # MEASURED on the delivered 2 m/s runs: the POSITION reference is regularly clamped/slowed (ref-clamp,
        # clearance governor, low-speed logic, interp) while the VELOCITY/ACCELERATION fields still carry the
        # full plan values.  At those samples |v_setpoint| stayed 1.9-2.0 m/s while d|p|/dt was only 0.9 m/s,
        # and the FCU (GUIDED PosVelAccel) added the two together and overshot to 3.1-3.4 m/s (up to +1.6 over
        # the command).  This flag makes the bridge DERIVE v/a from the position it actually sends (finite
        # difference + accel/slew clamps), i.e. the PVA triple is always self-consistent.
        self.pva_cons = (_os.environ.get("BRIDGE_PVA_CONSISTENT", "0") == "1")
        self.gov = (_os.environ.get("BRIDGE_GOV", "0") == "1")
        self.gov_e_hi = float(_os.environ.get("BRIDGE_GOV_E_HI", "0.25"))
        self.gov_e_lo = float(_os.environ.get("BRIDGE_GOV_E_LO", "0.12"))
        self.gov_s_min = float(_os.environ.get("BRIDGE_GOV_S_MIN", "0.25"))
        self.gov_tau_dn = float(_os.environ.get("BRIDGE_GOV_TAU_DN", "0.6"))
        self.gov_tau_up = float(_os.environ.get("BRIDGE_GOV_TAU_UP", "2.0"))
        self._gov_s = 1.0
        self.gov_err = 0.0
        self.n_gov_slow = 0
        self.n_lead = 0
        self.n_pva_consistent = 0
        #: the trajectory the slew reference belongs to (see the per-axis clamp in `tick`)
        self._last_a_tid = None
        self.n_clamped_v = 0
        self.n_clamped_a = 0
        self.n_slewed_a = 0
        #: how many times the slew reference was reset because a NEW trajectory arrived (see tick)
        self.n_slew_reset = 0
        # ---- state
        self.enabled = False
        self.enabled_wall = None
        self.newest = None                  # the newest CmdSample received
        self.newest_wall = None
        self.n_rx = 0
        self.n_sent = 0
        self.n_refused = 0
        self.refused_why = ""
        self.last_sent = None               # the sample the wire last carried
        self.last_sent_w = None             # ... and where that was in W (what the FCU was told)
        self.last_sent_wall = None
        self.last_flag = None
        self.ids_seen = []
        self.next_t = None
        self._rate_t0 = None
        self._rate_n = 0
        self.rate_hz_achieved = 0.0
        self.rate_hz_rx = 0.0
        self._rx_t0 = None
        self._rx_n = 0

    # ---- the subscription ------------------------------------------------------------------------
    def attach(self, node):
        """Create the `/plan/cmd` subscription on an existing rclpy node.

        RELIABLE + TRANSIENT_LOCAL + a small depth, matching the publisher's own QoS: the plan box starts
        BEFORE this relay in the F2 order, so a late subscriber must still find the newest sample rather
        than wait for the next leg.
        """
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        from quadrotor_msgs.msg import PositionCommand
        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._msg_type = PositionCommand
        return node.create_subscription(PositionCommand, self.topic, self.on_cmd, qos)

    def on_cmd(self, m):
        """One `PositionCommand` -> one `CmdSample` in L.  The frame is CHECKED, not assumed."""
        frame = m.header.frame_id
        if frame not in self.frame_ids:
            self.n_refused += 1
            if self.refused_why != frame:
                self.refused_why = frame
                self.log("bridge/relay: REFUSING %s messages whose header.frame_id is %r; this bridge "
                         "accepts %s (the plan box's L) and ego's name for the same frame.  A setpoint "
                         "whose frame is unknown is not converted by guesswork."
                         % (self.topic, frame, " or ".join(repr(f) for f in self.frame_ids)))
            return
        p = np.array([m.position.x, m.position.y, m.position.z], dtype=float)
        v = np.array([m.velocity.x, m.velocity.y, m.velocity.z], dtype=float)
        a = np.array([m.acceleration.x, m.acceleration.y, m.acceleration.z], dtype=float)
        s = CmdSample(p, v, a, m.yaw, m.yaw_dot, m.trajectory_id, m.trajectory_flag, frame)
        if self.newest is not None:
            self._prev, self._prev_wall = self.newest, self.newest_wall
        self.newest = s
        self.newest_wall = time.monotonic()
        self.n_rx += 1
        if self._rx_t0 is None:
            self._rx_t0, self._rx_n = self.newest_wall, 0
        self._rx_n += 1
        if self.newest_wall - self._rx_t0 > 1.0:
            self.rate_hz_rx = self._rx_n / (self.newest_wall - self._rx_t0)
        if not self.ids_seen or self.ids_seen[-1] != s.trajectory_id:
            if s.trajectory_id not in self.ids_seen:
                self.ids_seen.append(s.trajectory_id)

    # ---- the go, and the override ----------------------------------------------------------------
    def enable(self, why=""):
        """Start writing setpoints.  THE ONE-WAY GATE the mission drives: until this is called the relay
        sends NOTHING, which is what keeps position setpoints away from GUIDED's take-off SubMode
        (MEASURED: a position setpoint cancels a takeoff -- `mission_fsm.py:9-10`)."""
        if self.enabled:
            return
        self.enabled, self.enabled_wall = True, time.monotonic()
        self.log("bridge/relay: ENABLED%s -- the command stream reaches message 84 from now on"
                 % ("" if not why else " (%s)" % why))

    def disable(self, why=""):
        """Stop writing setpoints.  Called on LAND and on every abort: a setpoint streamed into LAND mode
        would be a second, silent command authority."""
        if not self.enabled:
            return
        self.enabled = False
        self.log("bridge/relay: DISABLED after %d setpoints%s -- nothing of the plan reaches the FCU"
                 % (self.n_sent, "" if not why else " (%s)" % why))

    def set_calib(self, calib):
        """Replace the L -> W calibration AFTER the mission has measured its own.

        WHY THIS EXISTS, and it is not optional: `fsm/mission_fsm.py::preflight` MEASURES the translation
        from a parked window and REPLACES `self.calib` with it (rotation from the construction -- MEASURED
        2026-10-13: a parked window cannot identify a rotation, and fitting one gave a 90 deg error and a
        runaway).  That measurement also feeds the EKF, so the COMMAND must use it too or the estimate and
        the command live in frames that differ by the measurement -- on the last flight logs, t = +3, +2,
        -12 mm (`logs/missionA-RECT21-tight-ekf/fsm.log:9-11`).  A relay that kept the constructor's
        reference would silently command the pre-measurement frame.
        """
        self.calib = calib

    # ---- the wire ---------------------------------------------------------------------------------
    def tick(self, now):
        """One wire tick.  Returns None when nothing was sent, else the (p_f, yaw, sample) that went out."""
        if not self.enabled or self.newest is None:
            return None
        if self.next_t is None:
            self.next_t = now
        if now < self.next_t:
            return None
        self.next_t += self.period
        if self.next_t < now:                    # a long stall must not build a backlog of setpoints
            self.next_t = now + self.period
        s = self.newest
        if self.interp and self._prev is not None and self.newest_wall > self._prev_wall:
            import numpy as _np
            _al = float((now - self._prev_wall) / (self.newest_wall - self._prev_wall))
            _al = min(1.0, max(0.0, _al))
            _p = (1.0 - _al) * _np.asarray(self._prev.p, float) + _al * _np.asarray(s.p, float)
            _v = (1.0 - _al) * _np.asarray(self._prev.v, float) + _al * _np.asarray(s.v, float)
            from planner.cmd_stream import CmdSample as _CS
            s = _CS(_p, _v, _np.asarray(s.a, float), s.yaw, s.yaw_dot, s.trajectory_id, s.trajectory_flag, s.frame_id)
        yaw = s.yaw if self.yaw_rad is None else float(self.yaw_rad)
        # ---- the feed-forward clamps: velocity magnitude, acceleration magnitude, acceleration slew ----
        # A replan replaces the polynomial, so two consecutive 20 ms samples can be from different
        # trajectories and the acceleration can step by several m/s^2.  ArduPilot adds this number to its
        # velocity target UNSHAPED, so a step becomes a command step.  The clamp makes the forwarded
        # feed-forward continuous; the POSITION is untouched, so the trajectory the aircraft is asked to
        # fly is unchanged -- only the slope it is handed alongside it.
        if self.fields != "pos" and (self.ff_vel_max > 0 or self.ff_acc_max > 0 or self.ff_acc_slew > 0):
            import numpy as _np
            v = _np.array(s.v, dtype=float)
            a = _np.array(s.a, dtype=float)
            if self.ff_acc_zero_z:
                a[2] = 0.0
            if self.ff_vel_max > 0:
                nv = float(_np.linalg.norm(v))
                if nv > self.ff_vel_max:
                    v = v * (self.ff_vel_max / nv)
                    self.n_clamped_v += 1
            if self.ff_acc_max > 0:
                na = float(_np.linalg.norm(a))
                if na > self.ff_acc_max:
                    a = a * (self.ff_acc_max / na)
                    self.n_clamped_a += 1
            if self.ff_acc_slew > 0:
                # ★★ PER AXIS, AND FROM THE RIGHT INSTANT (2026-11-07 audit, finding 5) ★★
                #   THE UNITS ARE PER AXIS.  `--ff-acc-slew` is a bound on |da_x|, |da_y|, |da_z| each
                #   (it comes from `traj_opt.boundary.max_jerk`, which MINCO applies per axis).  The first
                #   version compared the NORM of the step against `slew * period`, which makes the
                #   effective per-axis limit sqrt(3) times tighter -- and MEASURED on kn3-01-01 it bound on
                #   53 % of all samples (`sa=3138` of 5924) while `cv`/`ca` bound on 3 %/4 %.  A feed-
                #   forward that is systematically delayed by a clamp is a phase lag in the loop, which is
                #   the one thing this signal exists to remove.
                #   THE INTERVAL IS THE REAL ONE.  `self.period` is 1/--wire-hz (20 ms), but the achieved
                #   interval is what the aircraft experiences; using the nominal one under-reports the step
                #   whenever the tick runs late (47 Hz -> 21.3 ms, 6 % of the allowance).
                #   AND A NEW TRAJECTORY RESETS THE REFERENCE.  Across a replan the previous value belongs
                #   to the OLD polynomial; holding it means the clamp drags the old direction into the new
                #   plan for ~0.4 s at a reversal, which is precisely where the corner is.
                tid = int(getattr(s, "trajectory_id", 0) or 0)
                if tid != self._last_a_tid:
                    self._last_a_tid = tid
                    self._last_a = None
                    self.n_slew_reset += 1
                if self._last_a is not None:
                    prev_wall = getattr(self, "last_sent_wall", None)
                    dt = self.period if prev_wall is None else float(now - prev_wall)
                    # a stalled tick must not license an arbitrarily large step; a jittery one must not
                    # make the bound meaningless either
                    dt = min(max(dt, 0.25 * self.period), 0.5)
                    step = self.ff_acc_slew * dt
                    d = a - self._last_a
                    dd = _np.clip(d, -step, step)
                    if _np.any(dd != d):
                        a = self._last_a + dd
                        self.n_slewed_a += 1
            self._last_a = a
            self._last_v = v
            from planner.cmd_stream import CmdSample as _CmdSample
            s = _CmdSample(_np.asarray(s.p, dtype=float), v, a, s.yaw, s.yaw_dot,
                           s.trajectory_id, s.trajectory_flag, s.frame_id)
        if self.vstep and self.ff_acc_max > 0 and self.last_sent is not None:
            import numpy as _np
            _dt = self.period if getattr(self, "last_sent_wall", None) is None else float(now - self.last_sent_wall)
            _dt = min(max(_dt, 0.25 * self.period), 0.5)
            _v = _np.asarray(s.v, dtype=float)
            _vp = _np.asarray(self.last_sent.v, dtype=float)
            _d = _v - _vp
            _n = float(_np.linalg.norm(_d))
            _lim = self.ff_acc_max * _dt
            if _n > _lim > 0:
                _v = _vp + _d * (_lim / _n)
                from planner.cmd_stream import CmdSample as _CS2
                s = _CS2(_np.asarray(s.p, dtype=float), _v, _np.asarray(s.a, dtype=float), s.yaw,
                         s.yaw_dot, s.trajectory_id, s.trajectory_flag, s.frame_id)
                self.n_clamped_v += 1
        if self.lead_s > 0.0:
            import numpy as _npl
            _v = _npl.asarray(s.v, dtype=float)
            _p = _npl.asarray(s.p, dtype=float) + self.lead_s * _v
            from planner.cmd_stream import CmdSample as _CS4
            s = _CS4(_p, _v, _npl.asarray(s.a, dtype=float), s.yaw, s.yaw_dot,
                     s.trajectory_id, s.trajectory_flag, s.frame_id)
            self.n_lead += 1
        if self.pva_cons and self.fields in ("posvel", "posvelacc") and self.last_sent is not None \
                and getattr(self, "last_sent_wall", None) is not None:
            import numpy as _npc
            _dtc = min(max(float(now - self.last_sent_wall), 0.5 * self.period), 0.05)
            _p_prev = _npc.asarray(self.last_sent.p, dtype=float)
            _v_prev = _npc.asarray(self.last_sent.v, dtype=float)
            _a_prev = _npc.asarray(self.last_sent.a, dtype=float)
            _v_new = (_npc.asarray(s.p, dtype=float) - _p_prev) / _dtc
            if self.ff_vel_max > 0:
                _nv = float(_npc.linalg.norm(_v_new))
                if _nv > self.ff_vel_max:
                    _v_new = _v_new * (self.ff_vel_max / _nv)
            _a_new = (_v_new - _v_prev) / _dtc
            if self.ff_acc_max > 0:
                _na = float(_npc.linalg.norm(_a_new))
                if _na > self.ff_acc_max:
                    _a_new = _a_new * (self.ff_acc_max / _na)
            if self.ff_acc_slew > 0:
                _da = _a_new - _a_prev
                _lim = self.ff_acc_slew * _dtc
                for _i in range(3):
                    if abs(_da[_i]) > _lim:
                        _da[_i] = _lim * (1.0 if _da[_i] > 0 else -1.0)
                _a_new = _a_prev + _da
            from planner.cmd_stream import CmdSample as _CS5
            s = _CS5(_npc.asarray(s.p, dtype=float), _v_new, _a_new, s.yaw, s.yaw_dot,
                     s.trajectory_id, s.trajectory_flag, s.frame_id)
            self.n_pva_consistent += 1
        if self.gov and self.last_sent is not None and self.bridge is not None:
            import numpy as _npg
            try:
                _st = self.bridge.state()
                self.gov_err = float(_npg.hypot(_st.pos[0] - s.p[0], _st.pos[1] - s.p[1]))
            except Exception:
                pass
            _dtg = self.period if self.last_sent_wall is None else float(now - self.last_sent_wall)
            _dtg = min(max(_dtg, 0.0), 0.05)
            if self.gov_err > self.gov_e_hi:
                self._gov_s = max(self.gov_s_min, self._gov_s - _dtg * (1.0 - self.gov_s_min) / self.gov_tau_dn)
            elif self.gov_err < self.gov_e_lo:
                self._gov_s = min(1.0, self._gov_s + _dtg * (1.0 - self.gov_s_min) / self.gov_tau_up)
            if self._gov_s < 0.999:
                _pp = _npg.asarray(self.last_sent.p, dtype=float)
                _vv = _npg.asarray(self.last_sent.v, dtype=float)
                _aa = _npg.asarray(self.last_sent.a, dtype=float)
                from planner.cmd_stream import CmdSample as _CS3
                s = _CS3(_pp + self._gov_s * (_npg.asarray(s.p, float) - _pp),
                         _vv + self._gov_s * (_npg.asarray(s.v, float) - _vv),
                         _aa + self._gov_s * (_npg.asarray(s.a, float) - _aa),
                         s.yaw, s.yaw_dot, s.trajectory_id, s.trajectory_flag, s.frame_id)
                self.n_gov_slow += 1
        p_f = self.bridge.send_cmd(s, self.calib, yaw_rad=yaw, fields=self.fields)
        self.last_sent, self.last_sent_w, self.last_sent_wall = s, p_f, now
        self.last_flag = s.trajectory_flag
        self.n_sent += 1
        if self._rate_t0 is None:
            self._rate_t0, self._rate_n = now, 0
        self._rate_n += 1
        if now - self._rate_t0 > 1.0:
            self.rate_hz_achieved = self._rate_n / (now - self._rate_t0)
        return (p_f, yaw, s)

    # ---- what the mission reads -------------------------------------------------------------------
    @property
    def completed(self) -> bool:
        """The plan box has declared the tour FINISHED (and is still talking, by construction)."""
        return self.newest is not None and self.newest.trajectory_flag == TRAJECTORY_STATUS_COMPLETED

    def age_s(self, now=None):
        if self.newest_wall is None:
            return float("inf")
        return (time.monotonic() if now is None else now) - self.newest_wall

    def never_reason(self, wait_s, now=None):
        """A NAMED reason for "the plan box never said anything", or None."""
        if self.n_rx > 0 or self.enabled_wall is None:
            return None
        now = time.monotonic() if now is None else now
        if now - self.enabled_wall < wait_s:
            return None
        return ("THE PLAN BOX IS NOT TALKING: no message on %s in %.1f s (it accepts frames %s; %d "
                "refused) -- this is NOT a completed tour, it is a plan box that never produced a command"
                % (self.topic, now - self.enabled_wall,
                   " or ".join(repr(f) for f in self.frame_ids), self.n_refused))

    def stalled_reason(self, now=None):
        """A NAMED reason for "the plan box STOPPED talking", or None.

        THE DEFECT THIS FIXES (design sections 2(e) and R3): before F1 a dead producer and a finished tour
        looked identical to the consumer -- an empty path meant "no more legs", a timeout meant the same
        thing, and the mission landed and was scored as COMPLETE with no `abort` phase.  Now the tour's end
        is a FIELD (`trajectory_flag = COMPLETED`) and this is the other fact, told apart by silence.
        """
        if not self.enabled or self.n_rx == 0 or self.silence_abort_s <= 0.0:
            return None
        now = time.monotonic() if now is None else now
        age = now - (self.newest_wall or now)
        if age < self.silence_abort_s:
            return None
        return ("THE PLAN BOX HAS STOPPED TALKING: nothing on %s for %.1f s (limit %.1f s) after %d "
                "messages at %.1f Hz, trajectory_id %s, last flag %s -- a plan box that is DONE says so "
                "in the message (trajectory_flag = COMPLETED); silence is not completion"
                % (self.topic, age, self.silence_abort_s, self.n_rx, self.rate_hz_rx,
                   self.ids_seen[-1] if self.ids_seen else "-", self.last_flag))

    def status(self) -> str:
        return ("/plan/cmd: %d received (%.1f Hz), %d refused, %d waypoint ids %s, last flag %s; "
                "%d setpoints on the wire (%.2f Hz achieved of %.1f asked)"
                % (self.n_rx, self.rate_hz_rx, self.n_refused, len(self.ids_seen),
                   self.ids_seen[-1] if self.ids_seen else "-", self.last_flag,
                   self.n_sent, self.rate_hz_achieved, self.rate_hz))


# ======================================================================================================
# F2: THE BRIDGE AS ITS OWN PROCESS
# ======================================================================================================
#
# WHAT MOVED, AND WHAT DID NOT.  Until F2 the ROS half of the transport and the mission lived in one
# process (`fsm/mission_fsm.py`) sharing ONE MAVLink link.  F2 splits them: this process owns the LIO's
# estimator feed (331) and the plan's setpoints (84) on `--mav` (serial0), and `supervisor/supervisor.py`
# owns arm/takeoff/mode/LAND (class 76) on its OWN endpoint (serial1).  The rule that makes two writers safe
# without any runtime arbitration is BY MESSAGE CLASS (`_stage/refactor-bridge-plan.md` section 4.2), and the
# bench that proved two endpoints do not interfere is `tools/test-second-endpoint.py`.
#
# WHAT THIS PROCESS DELIBERATELY DOES NOT DO: it reads NO truth (`/sim/truth/odom` is the supervisor's), it
# makes NO decision about the mission, and it sends NO class-76 command.  It reports, and the supervisor
# decides (design section 8 item 4).

STATUS_TOPIC_DEFAULT = "/bridge/status"
TRIGGER_TOPIC_DEFAULT = "/plan/trigger"


class BridgeProcess:
    """The bridge's own process: external nav in, the plan's setpoints out, and its own health on a topic.

    PHASE 3: it can ALSO run inside a merged client -- `bridge=` / `node=` inject the single MAVLink
    connection and the single rclpy node, so the bridge half and the supervisor half talk to the FCU over
    ONE link (FCU_CLIENT=merged).  Injecting nothing keeps the historical one-process-per-role behaviour.
    """

    def __init__(self, args, bridge=None, node=None):
        self.args = args
        self._injected_bridge = bridge
        self._injected_node = node
        # an injected transport is live from construction: the merged client's bench/setup calls
        # start_ros() before run(), and start_ros() builds the relay against self.bridge
        self.bridge = bridge
        # ---- PLANNER-SIDE SPEED CAP (owner 2026-12-01: "one method for many speeds") -------------------
        # The wire-level governor was rejected: throttling the forwarded reference makes the aircraft fall
        # behind its PLAN, and the mission criteria are plan-relative.  This publishes an ABSOLUTE plan-speed
        # cap (m/s) to SUPER (/plan/speed_cap): the planner slows its own envelope and REPLANS, so the
        # aircraft still flies the plan -- just a slower one.  One error budget, any speed, any map.
        import os as _os2
        self._cap_on = (_os2.environ.get("BRIDGE_CAP", "0") == "1")
        self._cap_vmax = float(_os2.environ.get("BRIDGE_CAP_VMAX", "1.5"))
        self._cap_vfloor = float(_os2.environ.get("BRIDGE_CAP_VFLOOR", "1.2"))
        self._cap_e_lo = float(_os2.environ.get("BRIDGE_CAP_E_LO", "0.10"))
        self._cap_gain = float(_os2.environ.get("BRIDGE_CAP_GAIN", "3.0"))
        self._cap_alpha = float(_os2.environ.get("BRIDGE_CAP_ALPHA", "0.35"))
        self._cap_hz = float(_os2.environ.get("BRIDGE_CAP_HZ", "10.0"))
        self._cap = self._cap_vmax
        self._cap_t0 = 0.0
        self._cap_pub = None
        self.t_wall0 = time.monotonic()
        self.lio = {"t_us": 0, "p": np.zeros(3), "q": np.array([1.0, 0.0, 0.0, 0.0]),
                    "v": np.zeros(3), "n": 0, "rate": 0.0, "rate_slow": 0.0, "last_wall": 0.0,
                    "prev_p": None, "v_source": "diff", "v_seen": 0}
        self.nav_sent = 0
        #: THE NAV GATE (round 89).  The LIO's own world pose occasionally runs away (MEASURED
        #: `missionA-kx8-03-01`: y from +3.1 m to -117 m in 6.5 s, yaw +154 deg in one 5 ms sample, then
        #: spinning to 712 deg).  The bridge used to forward every such sample to the FCU, whose EKF then
        #: followed it (XKF4 position innovation reached -12 m, velocity -17 m/s) and the aircraft left the
        #: 13 m fence with the FCU believing it was inside.  A pose the airframe cannot physically reach is
        #: a measurement fault, not a command: refuse it and say so.
        #: THRESHOLDS from `scripts/lio_step_census.py` over 32 sorties -- good sorties: step speed p99
        #: 2.6-3.7 m/s, yaw rate p99 66-88 deg/s; every fence escape: step speed p99 >= 16.9 m/s and/or yaw
        #: rate max >= 1133 deg/s.  5 m/s / 900 deg/s sit between the two populations.
        self._nav_prev = None
        self.nav_skipped = 0
        self.nav_skip_run = 0
        #: how many step-velocities were clamped / how often the stamps and the wall clock disagreed
        self.nav_v_clamped = 0
        self.nav_dt_mismatch = 0
        #: monotone floor for the estimator feed's time_usec (EKF3 rejects/ignores a sample whose stamp is
        #: older than the last one it saw; the boot-clock conversion jitters by a few ms)
        self._last_feed_us = 0
        # explicit extnav gates (see the argument help): all disabled/pass-through by default
        self._nav_quality = max(0, min(100, int(getattr(args, "nav_quality", 100) or 0)))
        self._nav_min_quality = int(getattr(args, "nav_min_quality", 0) or 0)
        self._nav_max_age = float(getattr(args, "nav_max_age_s", 0.0) or 0.0)
        self._nav_reset_gap = float(getattr(args, "nav_reset_gap_s", 0.0) or 0.0)
        self._nav_reset_counter = 0
        self._nav_last_ok_wall = 0.0
        self.nav_age_refused = 0
        self.nav_quality_refused = 0
        self.nav_resets = 0
        #: THE ESTIMATOR FEED'S OWN RECORD (--nav-log): one row per #331 actually sent, so a corrupted feed can
        #: be read back instead of guessed at.  Added in PHASE 3 after `phase3a` and the FCU's runway.
        self.nav_log = None
        self._nav_log_n = 0
        #: the re-ask loop for the FCU's own streams (see `tick()`): without it a request sent before the EKF has
        #: an origin is dropped and the FCU never sends LOCAL_POSITION_NED at all
        self._reask_t = 0.0
        self._reask_n = 0
        self.nav_hz_measured = 0.0
        self._nav_t0 = None
        self._nav_n = 0
        self.calib = None
        self.node = None
        self.relay = None
        self.status_pub = None
        self.sp_log = None
        #: THE WIRE RECORD: one row per SETPOINT THE BRIDGE PUT ON MESSAGE 84, with the L input beside the
        #: W/wire output and the mask that went with it.  WHY IT EXISTS: the layer between "the plan box
        #: published a clean command" and "the FCU was told something" is where the `pos`/`posvel`/
        #: `posvelacc` choice lives, and without this file "the stream is clean but the bridge sent
        #: something else" stays invisible.
        self.wire_log = None
        self.next_nav = None
        self.last_status = 0.0

    def log(self, msg):
        print("[%7.2f] %s" % (time.monotonic() - self.t_wall0, msg), flush=True)

    @staticmethod
    def _yaw_of(q):
        """yaw from an (w, x, y, z) quaternion (the order `self.lio["q"]` is stored in)."""
        w, x, y, z = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def nav_gate_ok(self, t_us, p, q):
        """Is this pose physically possible?  See `self._nav_prev`'s note for the measurements.

        Rejects (and counts) a frame whose implied step speed or yaw rate exceeds the gate.  The EKF then
        keeps its last good external-nav observation instead of being dragged by a divergent estimator;
        the supervisor's own guards (geofence, climb guard, plan silence) still see the truth and abort by
        name if the estimator stays broken.
        """
        g_mps = float(getattr(self.args, "nav_gate_mps", 5.0))
        g_dps = float(getattr(self.args, "nav_gate_dps", 900.0))
        prev = self._nav_prev
        yaw = self._yaw_of(q)
        self._nav_prev = (int(t_us), np.array(p, float).copy(), yaw)
        if prev is None or g_mps <= 0.0:
            return True
        dt = (int(t_us) - prev[0]) * 1e-6
        if dt <= 1e-9:
            return True
        spd = float(np.linalg.norm(np.array(p, float) - prev[1])) / dt
        dyaw = abs((yaw - prev[2] + math.pi) % (2.0 * math.pi) - math.pi)
        w_dps = math.degrees(dyaw) / dt
        if spd <= g_mps and (g_dps <= 0.0 or w_dps <= g_dps):
            self.nav_skip_run = 0
            return True
        self.nav_skipped += 1
        self.nav_skip_run += 1
        if self.nav_skip_run == 1 or self.nav_skip_run % 50 == 0:
            self.log("bridge/nav-gate: REFUSING a pose the aircraft could not reach -- %.1f m/s (gate %.1f), "
                     "yaw %.0f deg/s (gate %.0f), dt %.4f s; %d skipped in this run, %d in the sortie"
                     % (spd, g_mps, w_dps, g_dps, dt, self.nav_skip_run, self.nav_skipped))
        return False

    # ---- the frame this process converts with -------------------------------------------------------
    def load_calib(self):
        """L -> W, loaded ONCE from the file the plan box also publishes with.

        WHY THE FILE AND NOT A MEASUREMENT.  Until F2 the mission MEASURED the translation from a parked
        window at preflight and used it for both the estimator feed and the commands.  F2 puts the
        estimator feed here and the measurement in the supervisor, and passing a calibration between
        processes would be a new interface whose only purpose is to carry a ~3 mm/12 mm correction
        (measured: +0.003 +0.002 -0.012 m on `logs/missionA-RECT21-tight-ekf/fsm.log:9-11`).  Loading the
        SAME FILE the plan box uses makes the round trip L -> W -> wire exact, and the supervisor still
        MEASURES the parked alignment and PRINTS the mismatch as a check.
        """
        from common import frames
        if self.args.calib_file and os.path.exists(self.args.calib_file):
            d = json.load(open(self.args.calib_file))
            self.calib = frames.Calib(R_WL=np.array(d["R_WL"], dtype=float),
                                      t_WL=np.array(d["t_WL"], dtype=float))
            self.log("bridge/process: L -> W from %s: %s" % (self.args.calib_file, self.calib.summary()))
        else:
            self.calib = frames.Calib.predicted(spawn_heading_deg=0.0, world_axes="body")
            self.log("bridge/process: NO --calib-file: using the PREDICTED calibration (%s).  The plan box "
                     "must use the same one or every commanded point is offset by the difference."
                     % self.calib.summary())

    # ---- ROS ---------------------------------------------------------------------------------------
    def start_ros(self, node=None):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped
        node = node if node is not None else self._injected_node
        if node is not None:
            self.node = node                      # merged mode: the caller owns rclpy and the node
            self.rclpy = rclpy
        else:
            try:
                from rclpy.signals import SignalHandlerOptions
                rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            except Exception:
                rclpy.init(args=[])
            self.node = Node("bridge_node")
        best_effort = QoSProfile(depth=200, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(Odometry, self.args.lio_topic, self.on_lio, best_effort)
        self.node.create_subscription(Odometry, self.args.lio_vel_topic, self.on_lio_vel, best_effort)
        self.node.create_subscription(PoseStamped, self.args.trigger_topic, self.on_trigger, latched)
        self.status_pub = self.node.create_publisher(String, self.args.status_topic, 10)
        # the FCU's own estimate on a topic (see `tick()`); empty topic = off, which is what every sortie up to
        # round 78 used
        self._Odometry = Odometry
        self._fcu_odom_n = 0
        self._fcu_odom_last_us = 0
        self.fcu_odom_pub = None
        if self.args.fcu_odom_topic:
            self.fcu_odom_pub = self.node.create_publisher(Odometry, self.args.fcu_odom_topic, 10)
            self.log("bridge: the FCU's OWN estimate is published on %s (MAVLink LOCAL_POSITION_NED, W frame) -- "
                     "a DIFFERENT stream from the SITL truth tap" % self.args.fcu_odom_topic)
        self.relay = CmdRelay(self.bridge, self.calib, rate_hz=self.args.wire_hz,
                              fields=self.args.setpoint_mode, yaw_rad=self.args.yaw,
                              log=self.log, silence_abort_s=self.args.silence_abort_s,
                              topic=self.args.cmd_topic,
                              ff_vel_max=self.args.ff_vel_max, ff_acc_max=self.args.ff_acc_max,
                              ff_acc_slew=self.args.ff_acc_slew,
                              ff_acc_zero_z=self.args.ff_acc_zero_z)
        if self.args.setpoint_mode != "pos" and (self.args.ff_vel_max > 0 or self.args.ff_acc_max > 0
                                                 or self.args.ff_acc_slew > 0):
            self.log("bridge/relay: feed-forward clamps ON -- |v| <= %.2f m/s, |a| <= %.2f m/s^2, "
                     "|da/dt| <= %.2f m/s^3 (position untouched; wire.csv records the clamped values)"
                     % (self.args.ff_vel_max, self.args.ff_acc_max, self.args.ff_acc_slew))
        self.relay.attach(self.node)
        self.rclpy = rclpy

    # ---- callbacks ---------------------------------------------------------------------------------
    def on_lio(self, m):
        now = time.monotonic()
        p = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
        q = np.array([m.pose.pose.orientation.w, m.pose.pose.orientation.x,
                      m.pose.pose.orientation.y, m.pose.pose.orientation.z])
        dt = max(1e-3, now - self.lio["last_wall"])
        self.lio.update(t_us=int(m.header.stamp.sec) * 1_000_000 + int(m.header.stamp.nanosec) // 1000,
                        p=p, q=q, n=self.lio["n"] + 1, last_wall=now,
                        rate=1.0 / dt if self.lio["n"] else 0.0)
        self.lio["rate_slow"] = 0.0 if self.lio["n"] == 0 else \
            (0.9 * self.lio.get("rate_slow", 0.0) + 0.1 * (1.0 / dt))
        if self.lio["v_source"] == "diff":
            # ★ THE DIFFERENCE'S dt COMES FROM THE MESSAGE STAMPS, NOT THE WALL CLOCK (PHASE 3) ★
            #   PHASE 3 measured the failure this prevents: with the bridge half and the supervisor half sharing
            #   ONE rclpy node, the LIO callbacks can be delivered in a BURST after a slow loop iteration.  Two
            #   messages 5 ms apart in the LIO's own stamps then arrive ~0.2 ms apart on the wall clock, and
            #   `(p - p_prev) / dt_wall` turns a 5 mm step into a 25 m/s "velocity".  That number goes straight
            #   into ODOMETRY #331's velocity field, which EKF3 fuses: on `missionA-phase3a-01-01` the FCU's own
            #   altitude estimate ran to +4.75 m while the model was on the ground.  The stamps are the stream's
            #   own time base (D4) and they do not jitter with OUR scheduling, so they are what the difference
            #   must use; the wall clock is only the fallback when a producer sends no stamps.
            t_us = int(self.lio["t_us"])
            prev_t = self.lio.get("prev_t_us")
            dt_st = None if not prev_t else (t_us - int(prev_t)) * 1e-6
            self.lio["prev_t_us"] = t_us
            if self.lio["prev_p"] is not None and dt_st is not None and 1e-4 < dt_st < 0.2:
                dt_use = float(dt_st)
                if abs(dt_use - dt) > 2.0 * dt and dt > 0.0:
                    self.nav_dt_mismatch += 1
                v_step = (p - self.lio["prev_p"]) / dt_use
                # the airframe cannot move faster than --nav-vmax (default 15 m/s); a step beyond that is a
                # measurement glitch, and forwarding it corrupts the EKF's velocity state
                vmax = float(getattr(self.args, "nav_vmax", 15.0))
                step_speed = float(np.linalg.norm(v_step))
                if vmax > 0.0 and step_speed > vmax:
                    self.nav_v_clamped += 1
                    if self.nav_v_clamped in (1, 10, 100) or self.nav_v_clamped % 500 == 0:
                        self.log("bridge/lio-v: CLAMPED a %.1f m/s step-velocity (gate %.1f); %d clamped, "
                                 "%d stamp/wall dt mismatches so far"
                                 % (step_speed, vmax, self.nav_v_clamped, self.nav_dt_mismatch))
                    v_step = v_step * (vmax / step_speed)
                self.lio["v"] = 0.8 * self.lio["v"] + 0.2 * v_step
            self.lio["prev_p"] = p.copy()

    def on_lio_vel(self, m):
        v = np.array([m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z])
        if float(np.linalg.norm(v)) > 1e-6:
            self.lio["v"] = v
            self.lio["v_source"] = "lio/odom"
            self.lio["v_seen"] += 1

    def on_trigger(self, m):                                            # noqa: ARG002
        """THE GO.  The supervisor publishes it (latched, once) when the vehicle is airborne and holding;
        until it arrives this process sends NO setpoint, which is what keeps position setpoints away from
        GUIDED's take-off SubMode (MEASURED: a position setpoint cancels a takeoff)."""
        self.relay.enable("the supervisor's %s" % self.args.trigger_topic)

    # ---- the loop ----------------------------------------------------------------------------------
    def tick(self, now):
        """One wire tick: the estimator feed at --nav-hz, then the relay's setpoint at --wire-hz."""
        # ASK AGAIN UNTIL THE FCU ANSWERS.  `MAV_CMD_SET_MESSAGE_INTERVAL` sent once, before the FCU's EKF has
        # an origin, is a request the firmware drops -- `mavlink_impl.py:86-92` records the measurement ("the
        # second channel received LOCAL_POSITION_NED at 50.2 Hz once it asked AFTER the first channel's preflight
        # had run") and calls the request a METHOD the consumer must verify and repeat.  MEASURED 2026-10-16 on
        # the parked Route B bench: without a re-ask the bridge received **no #32 at all** -- `st.t_us` stayed 0,
        # `/fcu/odom` published nothing, and ego printed "no odom." for the whole run while its subscription was
        # correctly wired.  This is the re-ask, bounded so a dead link cannot spam.
        if self.bridge is not None and not self.bridge.state().last_position_us \
                and (now - self._reask_t) > 2.0 and self._reask_n < 30:
            self._reask_t = now
            self._reask_n += 1
            self.bridge.request_rates()
            self.log("bridge: no LOCAL_POSITION_NED yet -- re-asking for the FCU's streams (%d)" % self._reask_n)
        if self.next_nav is None:
            self.next_nav = now
        if now >= self.next_nav:
            self.next_nav = now + 1.0 / self.args.nav_hz
            if self.lio["n"]:
                _phys_ok = self.nav_gate_ok(self.lio["t_us"], self.lio["p"], self.lio["q"])
                _age = (now - self.lio["last_wall"]) if self.lio["last_wall"] else 0.0
                # the decision table lives in nav_gates.py so it is unit-testable without a flight
                _refuse_why = nav_gates.refusal_reason(_phys_ok, _age, self._nav_quality,
                                                       self._nav_min_quality, self._nav_max_age)
                _ok = _refuse_why == 0
                if _refuse_why == 2:
                    self.nav_age_refused += 1
                elif _refuse_why == 3:
                    self.nav_quality_refused += 1
                if _ok:
                    if self._nav_last_ok_wall and (now - self._nav_last_ok_wall) > self._nav_reset_gap > 0.0:
                        self._nav_reset_counter = (self._nav_reset_counter + 1) & 0xFF
                        self.nav_resets += 1
                        self.log("bridge: estimator feed resumed after %.2f s -- declaring a RESET to the EKF "
                                 "(reset_counter=%d)" % (now - self._nav_last_ok_wall,
                                                         self._nav_reset_counter))
                    self._nav_last_ok_wall = now
                if _ok:
                    # ★ THE ESTIMATOR FEED IS STAMPED WITH REAL TIME, NEVER WITH SIMULATION OR FCU TIME ★
                    #   OWNER DIRECTIVE 2026-11-25: "必须用真实 time.time/mono 给的时间，即使是仿真也要尽量实时"
                    #   -- the flight path must be identical to the real aircraft's, so the timestamp of an
                    #   ODOMETRY sample is OUR clock (monotonic) at the moment the data exists, minus its age.
                    #   AND THAT IS THE CORRECT INTERFACE FOR ARDUPILOT: `JitterCorrection` maps an offboard
                    #   timestamp into the FCU's own time domain by learning the least-lag offset between our
                    #   stamps and the FCU's arrival time (max lag 500 ms).  So the base of our clock does not
                    #   matter to the FCU at all -- only that it advances at 1x real time and that a sample is
                    #   never "from the future".  An earlier version of this code stamped the feed in the FCU's
                    #   boot clock (read from SYSTEM_TIME); that works in the lab but would need the FCU's
                    #   clock on the aircraft for no reason, so it is removed.
                    age_wall = max(0.0, now - self.lio["last_wall"]) if self.lio["last_wall"] else 0.0
                    t_feed = int(time.monotonic() * 1e6) - int(age_wall * 1e6)
                    t_feed = max(t_feed, self._last_feed_us + 1000)
                    self._last_feed_us = t_feed
                    _lead = float(getattr(self.args, "nav_lead_s", 0.0) or 0.0)
                    _p_feed = self.lio["p"]
                    if _lead != 0.0 and self.lio["v"] is not None:
                        _p_feed = np.asarray(self.lio["p"], float).copy()
                        _p_feed[:2] = _p_feed[:2] - np.asarray(self.lio["v"], float)[:2] * _lead
                        if self.lio["n"] == 1 or self.lio["n"] % 2000 == 0:
                            self.log("bridge/nav-lead: feeding p - v*%.3f s (|v| %.2f)" %
                                     (_lead, float(np.linalg.norm(np.asarray(self.lio["v"], float)[:2]))))
                    self.bridge.send_external_nav_l(t_feed, _p_feed, self.lio["q"],
                                                    self.lio["v"], self.calib,
                                                    z_trim=getattr(self.args, "nav_z_trim_m", 0.0),
                                                    quality=self._nav_quality,
                                                    reset_counter=self._nav_reset_counter)
                    self.nav_sent += 1
                if self.nav_log is not None:
                    p_, q_, v_ = self.lio["p"], self.lio["q"], self.lio["v"]
                    age = now - self.lio["last_wall"] if self.lio["last_wall"] else 0.0
                    st_ = self.bridge.state() if self.bridge is not None else None
                    if st_ is not None:
                        fpos, fvel = st_.pos, st_.vel
                        ekf_ok, ekf_flags = int(bool(st_.ekf_ok)), int(getattr(st_, "ekf_flags", 0))
                        armed, mode = int(bool(st_.armed)), str(st_.mode)
                    else:
                        fpos, fvel = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                        ekf_ok, ekf_flags, armed, mode = 0, 0, 0, ""
                    t_feed_log = locals().get("t_feed", 0) if _ok else 0
                    self.nav_log.write(
                        "%.4f,%d,%d,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%d,"
                        "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%s,%.1f,%d,%d\n"
                        % (now, int(t_feed_log), int(self.lio["t_us"]), age, p_[0], p_[1], p_[2],
                           v_[0], v_[1], v_[2],
                           q_[0], q_[1], q_[2], q_[3], int(_refuse_why),
                           fpos[0], fpos[1], fpos[2], fvel[0], fvel[1], fvel[2],
                           ekf_ok, ekf_flags, armed, mode, self.nav_hz_measured,
                           int(self._nav_quality), int(self._nav_reset_counter)))
                    self._nav_log_n += 1
                    if self._nav_log_n % 100 == 0:
                        self.nav_log.flush()
                if self._nav_t0 is None:
                    self._nav_t0, self._nav_n = now, 0
                self._nav_n += 1
                # ★ A WINDOW, NOT A LIFETIME AVERAGE (2026-11-07 audit, finding 3) ★
                #   `_nav_t0` used to be set once and never reset, and `_nav_n` was never cleared, so
                #   `nav_hz` was "packets since launch / seconds since launch": MEASURED 6745/145.8 s =
                #   46.3 Hz against the printed 46.8, and a 30 s stall at the END of a flight moved it by
                #   ~3 %, i.e. the only estimator-feed gate in the stack could not fire on the failure it
                #   exists for.  Closing the window every second makes it "the last second's rate".
                if now - self._nav_t0 >= 1.0:
                    self.nav_hz_measured = self._nav_n / (now - self._nav_t0)
                    self._nav_t0, self._nav_n = now, 0
        sent = self.relay.tick(now)
        if self._cap_on and self.node is not None:
            if self._cap_pub is None:
                from std_msgs.msg import Float32 as _F32
                self._cap_pub = self.node.create_publisher(_F32, "/plan/speed_cap", 10)
                self.log("bridge/speed-cap: publishing an absolute plan-speed cap on /plan/speed_cap "
                         "(vmax %.2f, floor %.2f, e_lo %.2f, gain %.2f)"
                         % (self._cap_vmax, self._cap_vfloor, self._cap_e_lo, self._cap_gain))
            if now - self._cap_t0 >= 1.0 / max(0.5, self._cap_hz):
                self._cap_t0 = now
                try:
                    _st = self.bridge.state() if self.bridge is not None else None
                    _e = 0.0
                    _lp = getattr(self.relay, "last_sent_w", None)
                    if _st is not None and _lp is not None:
                        _e = float(math.hypot(_st.pos[0] - _lp[0], _st.pos[1] - _lp[1]))
                    _tgt = self._cap_vmax - self._cap_gain * max(0.0, _e - self._cap_e_lo)
                    _tgt = max(self._cap_vfloor, min(self._cap_vmax, _tgt))
                    self._cap += self._cap_alpha * (_tgt - self._cap)
                    from std_msgs.msg import Float32 as _F32
                    _m = _F32()
                    _m.data = float(self._cap)
                    self._cap_pub.publish(_m)
                except Exception:
                    pass
        # THE FCU'S OWN ESTIMATE, AS A ROS TOPIC.  `LocalState.pos/vel` is what the flight controller
        # BELIEVES -- parsed from MAVLink `LOCAL_POSITION_NED` (#32, requested at `--nav-hz`-ish rate in
        # `mavlink_impl.py:93` and already used by the FSM) -- and it is a DIFFERENT stream from the SITL truth
        # tap (`/sim/truth/odom`), which is the SIMULATOR's model state (`ardupilot/libraries/SITL/
        # SIM_Aircraft.cpp:708-716`) and does not exist on a real aircraft.  A planner that is fed the estimate
        # plans inside the same world the controller controls in, WITH the EKF's innovation gates in between;
        # that is the reason this topic exists (the owner's call, 2026-10-16).  It is published in W (ENU, z up),
        # the same convention as the tap, so ONE converter (`planner/fcu_pose_feed.py`) turns either into L.
        if self.fcu_odom_pub is not None and self.bridge is not None:
            st = self.bridge.state()
            # ONCE PER NEW SAMPLE, NOT ONCE PER TICK.  The first version of this block published the latest
            # state on every tick, and the tick runs at ~900 Hz (`tick()` is called from the node's own loop):
            # measured `ros2 topic hz /fcu/odom` = **800-918 Hz** for a stream whose source is MAVLink #32 at
            # ~48 Hz, i.e. 19 copies of every sample.  That is not harmless: ego's own odometry subscription is
            # `create_subscription<Odometry>("odom_world", 1, ...)` -- HISTORY DEPTH 1 -- and a 900 Hz flood of
            # duplicates against a depth-1 reader is a reader that can starve (measured: the FSM printed
            # "no odom." for a whole parked run while this publisher was at 900 Hz).  `st.t_us` advances once per
            # received #32, so keying the publication on it makes the topic carry exactly what the FCU said.
            if st.t_us and st.t_us != self._fcu_odom_last_us:
                self._fcu_odom_last_us = st.t_us
                if st.last_position_us and (int(now * 1e6) - st.last_position_us) < 1_000_000:
                    m = self._Odometry()
                    m.header.stamp = self.node.get_clock().now().to_msg()
                    m.header.frame_id = "world_w"
                    m.child_frame_id = "fcu_ekf"
                    m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = (float(st.pos[0]),
                                                                                            float(st.pos[1]),
                                                                                            float(st.pos[2]))
                    m.pose.pose.orientation.w = 1.0
                    m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = (float(st.vel[0]),
                                                                                              float(st.vel[1]),
                                                                                              float(st.vel[2]))
                    self.fcu_odom_pub.publish(m)
                    self._fcu_odom_n += 1
        if sent is not None and self.wire_log is not None:
            p_f, yaw_out, cmd = sent
            from mavlink.mavlink_impl import (POS_YAW_MASK, POS_VEL_YAW_MASK,
                                             POS_VEL_ACC_YAW_MASK)
            mask = {"pos": POS_YAW_MASK, "posvel": POS_VEL_YAW_MASK,
                    "posvelacc": POS_VEL_ACC_YAW_MASK}[self.args.setpoint_mode]
            self.wire_log.write("%.4f,%s,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                                "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d\n"
                                % (now, self.args.setpoint_mode,
                                   mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                                   cmd.p[0], cmd.p[1], cmd.p[2],
                                   cmd.v[0], cmd.v[1], cmd.v[2],
                                   cmd.a[0], cmd.a[1], cmd.a[2],
                                   cmd.yaw, cmd.yaw_dot,
                                   -float(p_f[2]), p_f[0], p_f[1], p_f[2], yaw_out,
                                   cmd.trajectory_id, cmd.trajectory_flag))
            self.wire_log.flush()
        if sent is not None and self.sp_log is not None:
            p_f, yaw_out, cmd = sent
            st = self.bridge.state()
            # FRAME OF THE VELOCITY AND ACCELERATION COLUMNS.  `p_f` is W (send_cmd rotated it), and
            # until 2026-10-xx the next six numbers were written STRAIGHT FROM `cmd.v` / `cmd.a`, i.e. in
            # L.  A 90.05 deg calib yaw then makes the log look like the aircraft flies perpendicular to
            # its reference: MEASURED on missionA-v4a-01, corr(cmd_vx, ve) = +0.07 while
            # corr(cmd_vx, vn) = +0.96 -- so any analysis that mixed these columns with tap.csv was
            # rotated by 90 deg (it produced a phantom "0.23 m lateral bias").  The wire always had it
            # right (send_cmd rotates with frames.l_to_wire_velocity); only the LOG was wrong.
            from common import frames as _frames
            v_w = (_frames.l_to_wire_velocity(cmd.v, self.calib) if self.calib is not None
                   else cmd.v)
            a_w = (_frames.l_to_wire_velocity(cmd.a, self.calib) if self.calib is not None
                   else cmd.a)
            self.sp_log.write(
                "%.4f,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,"
                "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n" % (
                    now, self.lio["t_us"], p_f[0], p_f[1], p_f[2],
                    v_w[0], v_w[1], v_w[2], a_w[0], a_w[1], a_w[2],
                    st.pos[0], st.pos[1], st.pos[2], st.vel[0], st.vel[1], st.vel[2],
                    self.lio["p"][0], self.lio["p"][1], self.lio["p"][2], yaw_out))
            self.sp_log.flush()

    def status_line(self):
        st = self.bridge.state()
        # Round 87: the three feed-forward clamp counters go on the status line, because "did the clamp
        # bite?" is a measurable question and the whole point of the clamps is that they should be the
        # plan's OWN envelope (max_vel / max_acc) and therefore almost never bind.  `cv`/`ca`/`sa` are
        # clamped-velocity / clamped-acceleration / slewed-acceleration sample counts since launch.
        return ("nav_hz=%.1f nav_age=%.2f nav_sent=%d nav_skip=%d nav_age_ref=%d nav_q_ref=%d nav_resets=%d "
                "lio_hz=%.1f relay=%d sent=%d mode=%s armed=%d "
                "plan_rx=%d plan_ids=%d plan_age=%.2f plan_flag=%s refused=%d cv=%d ca=%d sa=%d sr=%d"
                % (self.nav_hz_measured,
                   0.0 if not self.lio["n"] else time.monotonic() - self.lio["last_wall"],
                   self.nav_sent, self.nav_skipped, self.nav_age_refused, self.nav_quality_refused,
                   self.nav_resets, self.lio.get("rate_slow", 0.0),
                   1 if self.relay.enabled else 0,
                   self.relay.n_sent, st.mode, 1 if st.armed else 0, self.relay.n_rx,
                   len(self.relay.ids_seen), self.relay.age_s(), self.relay.last_flag,
                   self.relay.n_refused, self.relay.n_clamped_v, self.relay.n_clamped_a,
                   self.relay.n_slewed_a, self.relay.n_slew_reset))

    def check_own_links(self):
        """CONDITION 1 OF THE F2 GATE: VERIFY the streams this process depends on, do not assume them.

        MEASURED on the bench (`tools/test-second-endpoint.py`, and the three-point table in
        `docs/metrics/f2-second-endpoint-20261016.txt`): the FCU can ACCEPT a 511 rate request, READ IT BACK
        as exactly what was asked (50000 us) and then send NOTHING at all -- its intervals are served from a
        fixed set of buckets (`GCS_Common.cpp:1734-1770`), so a rate between buckets is silently not the
        rate you asked for.  "I requested it" is therefore not evidence of anything.  This method waits for
        the LIO input this process feeds the EKF with, and REFUSES to continue below the floor.
        """
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.args.lio_wait_s:
            if self.lio["n"] > 20:
                break
            # IT MUST SPIN THE NODE WHILE IT WAITS.  MEASURED: without this the subscription's callback
            # never fires, `lio["n"]` stays 0 for the full timeout, the process exits 3 and the FCU gets NO
            # external nav -- which then makes the SUPERVISOR's own position stream 0 Hz (Copter sends no
            # LOCAL_POSITION_NED without a position) and the sortie aborts in preflight.  That chain ran
            # twice, in `logs/missionA-RECT25-kill-plan`.
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        if self.lio["n"] <= 20:
            self.log("REFUSING TO STREAM: no LIO odometry on %s after %.0f s -- the EKF would be fed "
                     "nothing and the plan's setpoints would have no vehicle behind them"
                     % (self.args.lio_topic, self.args.lio_wait_s))
            return False
        # ... and the RATE, measured over a second rather than declared
        t1 = time.monotonic()
        n0 = self.lio["n"]
        while time.monotonic() - t1 < 1.0:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        hz = (self.lio["n"] - n0) / (time.monotonic() - t1)
        self.log("bridge/process: %s at %.1f Hz MEASURED (floor %.1f Hz), %s for the velocity"
                 % (self.args.lio_topic, hz, self.args.lio_floor_hz, self.lio["v_source"]))
        if hz < self.args.lio_floor_hz:
            self.log("REFUSING TO STREAM: the LIO input is %.1f Hz, below the %.1f Hz floor"
                     % (hz, self.args.lio_floor_hz))
            return False
        return True

    def run(self) -> int:
        from mavlink.mavlink_impl import MavlinkBridge
        from std_msgs.msg import String                         # noqa: F401  (published in the loop)
        self.load_calib()
        # THE MAVLINK LINK FIRST, THEN ROS: `start_ros` builds the relay, and the relay needs the bridge.
        # MEASURED the hard way: the other order died with "'BridgeProcess' object has no attribute
        # 'bridge'" two seconds into a sortie -- the second startup failure of this process, and both were
        # process-boundary mistakes rather than transport ones.
        self.bridge = self._injected_bridge or MavlinkBridge(url=self.args.mav, log=self.log)
        self.start_ros()
        self.open_logs()
        self.log("bridge/process: ready.  It owns the estimator feed (331) and the plan's setpoints (84) "
                 "on %s; it sends NO class-76 command -- arm/takeoff/mode/LAND are the supervisor's, on its "
                 "own endpoint." % self.args.mav)
        return self.run_loop()

    def open_logs(self):
        """Open the two wire records.  Separate from `run()` so a merged client can own them too."""
        if self.args.setpoint_log:
            self.sp_log = open(self.args.setpoint_log, "w")
            # ALL cmd_* COLUMNS ARE IN W (the plan box publishes L; send_cmd places it in W and the
            # log records what was placed).  lio_* is L on purpose -- it is the raw estimator pose.
            self.sp_log.write("t_wall,t_sim_us,cmd_x,cmd_y,cmd_z,vel_x,vel_y,vel_z,acc_x,acc_y,acc_z,"
                              "fcu_x,fcu_y,fcu_z,fcu_vx,fcu_vy,fcu_vz,lio_x,lio_y,lio_z,yaw_cmd\n")
        if getattr(self.args, "nav_log", ""):
            self.nav_log = open(self.args.nav_log, "w")
            self.nav_log.write("t_wall,t_feed_us,t_us,age_s,px,py,pz,vx,vy,vz,qw,qx,qy,qz,refused,"
                               "fcu_x,fcu_y,fcu_z,fcu_vx,fcu_vy,fcu_vz,ekf_ok,ekf_flags,armed,mode,nav_hz,"
                               "quality,reset_counter\n")
            # `refused` is a REASON CODE: 0 = sent, 1 = physical gate, 2 = stale (age gate), 3 = quality
            # floor.  `quality`/`reset_counter` are the two ODOMETRY fields the Phase-3 spec asks to make
            # explicit; before 2026-11-25 they were hardcoded 100 / 0 and therefore never visible.
        if getattr(self.args, "wire_log", ""):
            self.wire_log = open(self.args.wire_log, "w")
            # `frame_id` = the MAVLink frame the setpoint goes out in (1 = LOCAL_NED, the only one
            # `send_cmd` uses); `z_ned` = the z field as the FCU receives it (NED: UP IS NEGATIVE).
            # Without these, "the bridge wrote (0.5, 0.4, 2.0)" cannot be told apart from "it wrote a
            # RELATIVE offset of 2 m" or "the FCU read z as a velocity" -- which is the open question
            # about RECT25 (docs/metrics/f2-supervisor-20261016.txt).
            self.wire_log.write("t_wall,fields,frame_id,type_mask,p_l_x,p_l_y,p_l_z,v_l_x,v_l_y,"
                                "v_l_z,a_l_x,a_l_y,a_l_z,yaw_l,yaw_dot_l,z_ned,p_w_x,p_w_y,p_w_z,"
                                "yaw_out,trajectory_id,trajectory_flag\n")
    def close_logs(self):
        """Close the wire records (the merged client owns the process lifetime)."""
        for attr in ("sp_log", "wire_log", "nav_log"):
            fh = getattr(self, attr, None)
            if fh is not None:
                try:
                    fh.flush()
                    fh.close()
                except Exception:
                    pass
                setattr(self, attr, None)

    def step(self, now=None):
        """ONE non-blocking bridge step: the FCU-mode gate, the 331/84 tick and the status topic.

        PHASE 3: the merged client calls this from the supervisor's 1 kHz pump instead of owning a loop of
        its own, so both halves share one MAVLink connection and one rclpy node.
        """
        now = time.monotonic() if now is None else now
        st = self.bridge.state() if self.bridge is not None else None
        if st is not None and self.relay is not None and self.relay.enabled and st.armed and st.mode not in ("GUIDED", ""):
            self.relay.disable("the FCU left GUIDED (%s): the plan is off the wire" % st.mode)
        if self.relay is not None and self.relay.completed and self.relay.enabled:
            self.relay.disable("the plan declared the tour COMPLETE")
        self.tick(now)
        if now - self.last_status > 0.2:
            self.last_status = now
            if self.status_pub is not None:
                from std_msgs.msg import String
                msg = String()
                msg.data = self.status_line()
                self.status_pub.publish(msg)
        return True

    def run_loop(self) -> int:
        if not self.check_own_links():
            self.bridge.close()
            return 3
        stop = {"flag": False}

        def on_term(signum, frame):                                     # noqa: ARG001
            stop["flag"] = True

        import signal as _signal
        _signal.signal(_signal.SIGTERM, on_term)
        _signal.signal(_signal.SIGINT, on_term)
        period = 1.0 / self.args.wire_hz
        while self.rclpy.ok() and not stop["flag"]:
            self.bridge.poll()
            self.rclpy.spin_once(self.node, timeout_sec=0.0)
            now = time.monotonic()
            # ONE-WAY OVERRIDE, LOCALLY ENFORCED: if the FCU is no longer in GUIDED the setpoints this
            # process streams are inert, so it stops sending them.  The supervisor's mode change is the
            # authority; this is the transport refusing to talk into a mode that cannot hear it.
            st = self.bridge.state()
            if self.relay.enabled and st.armed and st.mode not in ("GUIDED", ""):
                self.relay.disable("the FCU left GUIDED (%s): the plan is off the wire" % st.mode)
            if self.relay.completed and self.relay.enabled:
                self.relay.disable("the plan declared the tour COMPLETE")
            self.tick(now)
            if now - self.last_status > 0.2:
                self.last_status = now
                if self.status_pub is not None:
                    # PHASE 3 regression fix: `String` used to be imported in this function's scope; the
                    # publish moved into `step()` (merged mode) and this copy lost the name -- MEASURED on
                    # `missionA-phase3c-01-01`: NameError on the FIRST status tick killed the bridge, the FCU
                    # then refused to arm ("Arm: VisOdom: not healthy") and the sortie aborted at 11 s.
                    from std_msgs.msg import String as _String
                    msg = _String()
                    msg.data = self.status_line()
                    self.status_pub.publish(msg)
            time.sleep(0.0005)
        self.log("bridge/process: stopping.  %s" % self.status_line())
        self.log("bridge/process: final: %d setpoints, %d external-nav messages"
                 % (self.bridge.counters()["positions"] if self.bridge else -1, self.nav_sent))
        if self.sp_log is not None:
            self.sp_log.close()
        if self.wire_log is not None:
            self.wire_log.close()
        try:
            self.bridge.close()
        except Exception:
            pass
        return 0


def add_bridge_arguments(ap):
    """The bridge half's arguments, reusable by the merged client (PHASE 3)."""
    ap.add_argument("--mav", default="tcp:127.0.0.1:5760", help="THIS process's endpoint (serial0)")
    ap.add_argument("--cmd-topic", default="/plan/cmd")
    ap.add_argument("--trigger-topic", default=TRIGGER_TOPIC_DEFAULT)
    ap.add_argument("--status-topic", default=STATUS_TOPIC_DEFAULT)
    ap.add_argument("--lio-topic", default="/lio/robo/odom")
    ap.add_argument("--lio-vel-topic", default="/lio/odom")
    ap.add_argument("--lio-wait-s", type=float, default=30.0)
    ap.add_argument("--lio-floor-hz", type=float, default=20.0,
                    help="REFUSE to stream below this measured input rate (condition 1 of the F2 gate)")
    ap.add_argument("--calib-file", default="")
    ap.add_argument("--wire-hz", type=float, default=50.0)
    ap.add_argument("--nav-hz", type=float, default=48.0)
    # ---- EXPLICIT EXTERNAL-NAV GATES (PHASE 3 closeout, 2026-11-25) -------------------------------
    # D3 asks for the estimator feed to have explicit AGE / QUALITY / RESET semantics instead of "whatever
    # the LIO last said".  Defaults reproduce the delivered behaviour exactly (quality 100, every check
    # off); the flight values below are exercised by `tests/check_fcu_client.sh --bench`.
    ap.add_argument("--nav-quality", type=int, default=100,
                    help="ODOMETRY.quality sent with every sample (0..100).  ArduPilot consumes the sample "
                         "only if quality >= VISO_QUAL_MIN (default 0); -1 means 'estimator failed'")
    ap.add_argument("--nav-min-quality", type=int, default=0,
                    help="refuse to send when --nav-quality is below this (0 = off)")
    ap.add_argument("--nav-max-age-s", type=float, default=0.0,
                    help="refuse a LIO sample older than this many seconds (0 = off; ArduPilot itself calls "
                         "the extnav unhealthy after 300 ms, so a flight value is 0.2-0.3)")
    ap.add_argument("--nav-reset-gap-s", type=float, default=0.0,
                    help="a gap between two SENT samples longer than this many seconds declares an estimator "
                         "reset (reset_counter++), so EKF3 accepts the jump instead of rejecting it "
                         "(0 = off)")
    ap.add_argument("--fields", dest="setpoint_mode", default="pos", choices=["pos", "posvel", "posvelacc"])
    # ---- CLAMPS ON THE FORWARDED FEED-FORWARD (round 85) -------------------------------------------
    # WHY: opening the acceleration channel (`--fields posvelacc`) hands ArduPilot a number that its
    # `shape_pos_vel_accel_xy` adds to the velocity target UNSHAPED (`limit_total=false`), where the FCU's
    # own reference model would otherwise have shaped it through WP_ACC / PSC_NE_JERK.  Two measurements
    # in this project say the raw number is not safe: Flight D (lio_avoid/docs/STATUS.md:158) got 2.7x
    # worse tracking and a -0.226 m pillar penetration the moment the mask was opened, and the G2 note in
    # `mavlink_impl.send_cmd` shows a zero-acceleration tail letting the aircraft fly on 2.6 m.
    # MEASURED on SUPER's own stream (scripts/accel_quality.py, pv1-02-02): |a| p50 1.68 / p90 4.85 /
    # max 5.21 m/s^2 -- bounded -- but a STEP of up to 6.7 m/s^2 between two consecutive 20 ms samples
    # (4.7 % of steps above 1.0), because a replan replaces the polynomial.  A step is not a feed-forward.
    # So the clamp lives HERE, on the stream, and every value it changes is visible in wire.csv.
    # Defaults are OFF (0) so that no other arm's behaviour changes.
    ap.add_argument("--ff-vel-max", type=float, default=0.0,
                    help="clamp the forwarded velocity magnitude to this (m/s); 0 = no clamp")
    ap.add_argument("--ff-acc-max", type=float, default=0.0,
                    help="clamp the forwarded acceleration magnitude to this (m/s^2); 0 = no clamp")
    ap.add_argument("--ff-acc-slew", type=float, default=0.0,
                    help="limit the change of the forwarded acceleration to this (m/s^2 per second); 0 = off")
    ap.add_argument("--ff-acc-zero-z", action="store_true",
                    help="forward the HORIZONTAL acceleration only, with a_z = 0. MEASURED (round 85, "
                         "scripts/vertical_forensics.py): with the full a field on the wire the FCU's own "
                         "position-controller target (PSCD.TPD) exceeded the commanded z in 14.6 %% of "
                         "samples (max +4.5 m) while the command stayed at 2.0 m; with `posvel` it was "
                         "1.1 %%. Zeroing the vertical component isolates that channel.")
    # THE PHYSICAL NAV GATE SCALES WITH THE SPEED LADDER (2026-11-26).  It refuses an external-nav frame
    # whose implied step speed exceeds --nav-gate-mps (default 5.0), which is correct at 1.35 m/s but at 8 m/s
    # it refused LEGITIMATE frames: bench phase6h had 44 reason-1 refusals and the supervisor aborted with
    # "THE ESTIMATOR IS DIVERGING: refused 11 frames/s (limit 10/s)" while the LIO was healthy.  A speed arm
    # must therefore raise this gate together with WP_SPD/planner max_vel -- the gate is a sanity bound, not a
    # speed limit.
    ap.add_argument("--nav-gate-mps", type=float, default=5.0,
                    help="physical gate: refuse a pose implying a step speed above this (m/s); raise it for "
                         "the speed ladder (5.0 at 1.35 m/s, 15 at 8 m/s)")
    ap.add_argument("--nav-gate-dps", type=float, default=900.0,
                    help="physical gate: refuse a pose implying a step yaw rate above this (deg/s)")
    ap.add_argument("--nav-lead-s", type=float, default=0.0,
                    help="外导航前馈补偿（秒）：喂给 EKF 的位置 = LIO 位置 - v_h * nav-lead-s（水平，z 不动）。"
                         "独立审查（2026-11-27）测得 FCU 估计相对真值有一个沿航迹 +0.075 m 的静态偏置"
                         "（等价 55-75 ms），本参数用于把它扣掉；0=关。")
    ap.add_argument("--nav-z-trim-m", type=float, default=0.0,
                    help="vertical DATUM correction added to the W/ENU z of the ESTIMATOR feed only, m. "
                         "MEASURED (scripts/altitude_split.py, six sorties): the FCU tracks its own "
                         "altitude target to 1.5 cm (cmd_z - fcu_z = -0.016..+0.014) while its estimate "
                         "sits +0.085..+0.110 m above the truth (fcu_z - truth), so the aircraft flies "
                         "~0.10 m below the mission altitude. A negative value lowers the fed z and makes "
                         "the FCU's belief coincide with the truth. Default 0.0 = unchanged behaviour.")
    ap.add_argument("--yaw", type=float, default=None,
                    help="FIXED yaw in radians to command instead of the plan's own (None = USE THE PLAN'S YAW, "
                         "which is the default since 2026-10-16).  THE DEFECT THIS FIXES, measured: `traj_server` "
                         "computes the yaw from the direction to a point `time_forward_` (1.0 s) ahead along the "
                         "spline -- i.e. TOWARD THE NEXT WAYPOINT, rate-limited to pi rad/s and low-pass "
                         "filtered (`traj_server.cpp::calculate_yaw`) -- and this default used to be 0.0, so the "
                         "relay replaced it on every setpoint (`bridge_node.py:193`): `wire.csv` shows `yaw_l` "
                         "sweeping +-3.14 rad while `yaw_out` was 0.000000 for ALL 1664 rows of the last flight. "
                         "The aircraft therefore flew the whole mission with a fixed heading, which also pins the "
                         "pointing of the 45-degree-down lidar.  Pass `--yaw 0.0` (or any number) to restore the "
                         "old fixed-heading behaviour.")
    ap.add_argument("--silence-abort-s", type=float, default=3.0)
    ap.add_argument("--fcu-odom-topic", default="",
                    help="publish the FCU'S OWN estimate (MAVLink LOCAL_POSITION_NED #32, W frame) on this "
                         "topic; empty = off.  NOT the SITL truth tap: that one is the simulator's model state")
    ap.add_argument("--setpoint-log", default="")
    ap.add_argument("--nav-log", default="",
                    help="one row per ODOMETRY #331 actually sent (THE ESTIMATOR FEED's own record); "
                         "empty = off")
    ap.add_argument("--nav-vmax", type=float, default=15.0,
                    help="clamp on the step-velocity that goes into #331 (m/s); a larger step is a "
                         "measurement glitch, not flight")
    ap.add_argument("--wire-log", default="",
                    help="one row per setpoint PUT ON MESSAGE 84: the L input beside the W/wire "
                         "output and the field mask.  Without it, \"the plan published a clean "
                         "command but the bridge sent something else\" is invisible")


def bridge_main(argv=None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="the bridge as its own process (F2)")
    add_bridge_arguments(ap)
    args = ap.parse_args(argv)
    return BridgeProcess(args).run()


if __name__ == "__main__":
    sys.exit(bridge_main())
