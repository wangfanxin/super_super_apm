#!/usr/bin/env python3
"""Relay planner commands and stamped LIO state to ArduPilot over MAVLink.

The planner owns the reference trajectory. This bridge validates and forwards its
latest sample at the wire rate. The supervisor retains flight-mode authority.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

# THE REPO ROOT ON THE PATH: this file is run BY PATH (`python3 bridge/bridge_node.py`), so Python's first
# sys.path entry is `bridge/`, not the repository -- MEASURED the hard way, as a bridge process that died
# with `ModuleNotFoundError: No module named 'planner'` two seconds into a sortie.
# bridge_nodes/ is the module root: common/, planner/ and mavlink/ are importable from here.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pymavlink import mavutil

from common import frames
from mavlink import nav_gates
from mavlink.real_gate import RealMissionGate
from planner.cmd_stream import (CmdSample, FRAME_L, TRAJECTROY_STATUS_ABORT,
                                TRAJECTORY_STATUS_COMPLETED, TRAJECTORY_STATUS_READY)

#: The frame names the relay accepts on `header.frame_id`.  `lio_world` is ours; `world` is ego's name for
#: its own planning world, which is the same frame under a different name (the adopted interface, section
#: 3.3: "a parameter, not a shim").  A message in any OTHER frame is REFUSED rather than converted by
#: guesswork -- a setpoint whose frame is unknown is the defect class this refactor exists to remove.
DEFAULT_FRAME_IDS = (FRAME_L, "world")


def stamp_us(stamp):
    if stamp is None:
        return 0
    return int(stamp.sec) * 1_000_000 + int(stamp.nanosec) // 1_000


class CmdRelay:
    """Send the newest valid planner command at the requested MAVLink rate."""

    def __init__(self, bridge, calib, rate_hz=50.0, frame_ids=DEFAULT_FRAME_IDS, fields="pos",
                 yaw_rad=None, log=None, silence_abort_s=3.0, topic="/plan/cmd"):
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
        # ---- state
        self.enabled = False
        self.enabled_wall = None
        self.newest = None                  # the newest CmdSample received
        self.newest_wall = None
        self.newest_source_us = 0
        self.n_rx = 0
        self.n_sent = 0
        self.n_refused = 0
        self.refused_why = ""
        self.last_flag = None
        self.last_tx_us = 0
        self.ids_seen = []
        self.next_t = None
        self._rate_t0 = None
        self._rate_n = 0
        self.rate_hz_achieved = 0.0
        self.rate_hz_rx = 0.0
        self._rx_t0 = None
        self._rx_n = 0

    # ---- the subscription ------------------------------------------------------------------------
    def attach(self, node, *, volatile=False):
        """Create the `/plan/cmd` subscription on an existing rclpy node.

        RELIABLE + TRANSIENT_LOCAL + a small depth, matching the publisher's own QoS: the plan box starts
        BEFORE this relay in the F2 order, so a late subscriber must still find the newest sample rather
        than wait for the next leg.
        """
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        from quadrotor_msgs.msg import PositionCommand
        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE if volatile else DurabilityPolicy.TRANSIENT_LOCAL)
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
        if not (np.all(np.isfinite(s.p)) and math.isfinite(s.yaw)
                and (self.fields == "pos" or np.all(np.isfinite(s.v)))
                and (self.fields != "posvelacc" or np.all(np.isfinite(s.a)))):
            self.n_refused += 1
            return
        self.newest = s
        self.newest_source_us = stamp_us(m.header.stamp)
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
        if (not self.enabled or self.newest is None or self.aborted
                or (self.silence_abort_s > 0.0 and self.age_s(now) >= self.silence_abort_s)):
            return None
        if self.next_t is None:
            self.next_t = now
        if now < self.next_t:
            return None
        self.next_t += self.period
        if self.next_t < now:                    # a long stall must not build a backlog of setpoints
            self.next_t = now + self.period
        s = self.newest
        yaw = s.yaw if self.yaw_rad is None else float(self.yaw_rad)
        p_f = self.bridge.send_cmd(s, self.calib, yaw_rad=yaw, fields=self.fields)
        self.last_tx_us = time.monotonic_ns() // 1_000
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

    @property
    def aborted(self) -> bool:
        return self.newest is not None and self.newest.trajectory_flag == TRAJECTROY_STATUS_ABORT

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
        self.real_stage = getattr(args, "real_stage", None)
        self.real_gate = None
        if self.real_stage == "mission":
            self.real_gate = RealMissionGate(
                args.real_mission_z, max_xy_error=args.real_max_xy_error,
                max_z_error=args.real_max_z_error, start_z_tolerance=args.real_start_z_tolerance)
        self.real_start = None
        self.real_stop_reason = None
        self.real_map_stamp_us = 0
        self._injected_bridge = bridge
        self._injected_node = node
        # an injected transport is live from construction: the merged client's bench/setup calls
        # start_ros() before run(), and start_ros() builds the relay against self.bridge
        self.bridge = bridge
        self.t_wall0 = time.monotonic()
        self.lio = {"t_us": 0, "p": np.zeros(3), "q": np.array([1.0, 0.0, 0.0, 0.0]),
                    "v": np.zeros(3), "n": 0, "rate_slow": 0.0, "last_wall": 0.0}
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
        self._nav_checked_us = None
        self._nav_sent_source_us = None
        self._nav_sample_ok = False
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
        if prev is None:
            self._nav_prev = (t_us, p.copy(), yaw)
            return True
        dt = (t_us - prev[0]) * 1e-6
        if dt <= 0.0:
            return False
        spd = float(np.linalg.norm(p - prev[1])) / dt
        dyaw = abs((yaw - prev[2] + math.pi) % (2.0 * math.pi) - math.pi)
        w_dps = math.degrees(dyaw) / dt
        if (g_mps <= 0.0 or spd <= g_mps) and (g_dps <= 0.0 or w_dps <= g_dps):
            self._nav_prev = (t_us, p.copy(), yaw)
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
        from std_msgs.msg import Header, String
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
        if self.real_gate is not None:
            from std_srvs.srv import Trigger
            self._real_trigger = self.node.create_publisher(PoseStamped, self.args.trigger_topic, 1)
            self.node.create_subscription(Header, "/real/rog_map_update", self.on_real_map, 1)
            self.node.create_service(Trigger, "/real/start_mission", self.start_real_mission)
            self.node.create_service(Trigger, "/real/stop_mission", self.stop_real_mission)
        elif self.real_stage is None:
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
                              topic=self.args.cmd_topic)
        if (self.args.ff_vel_max or self.args.ff_acc_max or self.args.ff_acc_slew
                or self.args.ff_acc_zero_z or self.args.lio_vel_topic):
            self.log("bridge: legacy --ff-* / --lio-vel-topic options have no effect")
        self._cmd_subscription = self.relay.attach(self.node, volatile=self.real_stage is not None)
        self.rclpy = rclpy

    # ---- callbacks ---------------------------------------------------------------------------------
    def on_lio(self, m):
        now = time.monotonic()
        source_us = stamp_us(m.header.stamp)
        if self.lio["n"] and source_us <= self.lio["t_us"]:
            return

        pose = m.pose.pose
        twist = m.twist.twist.linear
        p = np.array([pose.position.x, pose.position.y, pose.position.z])
        q = np.array([pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z])
        v_body = np.array([twist.x, twist.y, twist.z])
        q_norm = np.linalg.norm(q)
        if (not np.all(np.isfinite(p)) or not np.all(np.isfinite(v_body))
                or not np.isfinite(q_norm) or q_norm < 1e-9):
            self.nav_skipped += 1
            return
        vmax = self.args.nav_vmax
        if vmax > 0 and np.linalg.norm(v_body) > vmax:
            self.nav_skipped += 1
            return

        # The odometry's twist is expressed in its child (body) frame.
        q = q / q_norm
        v = frames.R_from_q(q) @ v_body
        dt = max(1e-3, now - self.lio["last_wall"])
        rate = 1.0 / dt if self.lio["n"] else 0.0
        self.lio.update(t_us=source_us, p=p, q=q, v=v, n=self.lio["n"] + 1,
                        last_wall=now, rate_slow=0.9 * self.lio["rate_slow"] + 0.1 * rate)

    def on_trigger(self, m):                                            # noqa: ARG002
        """THE GO.  The supervisor publishes it (latched, once) when the vehicle is airborne and holding;
        until it arrives this process sends NO setpoint, which is what keeps position setpoints away from
        GUIDED's take-off SubMode (MEASURED: a position setpoint cancels a takeoff)."""
        self.relay.enable("the supervisor's %s" % self.args.trigger_topic)

    def source_is_fresh(self, source_us, maximum_age):
        age = (self.node.get_clock().now().nanoseconds // 1_000 - source_us) * 1e-6
        return source_us > 0 and -0.05 <= age <= maximum_age

    def on_real_map(self, header):
        self.real_map_stamp_us = stamp_us(header.stamp)

    def real_readiness(self, now, *, start=False):
        if not self.source_is_fresh(self.real_map_stamp_us, 0.5):
            return "No recent ROG-Map observation integrated"
        nav_ok = (self.nav_sent > 0 and now - self._nav_last_ok_wall <= self._nav_max_age
                  and now - self.lio["last_wall"] <= self._nav_max_age and self._nav_sample_ok
                  and self.source_is_fresh(self.lio["t_us"], self._nav_max_age))
        lio_position_w = frames.l_to_wire(self.lio["p"], self.calib)
        return self.real_gate.readiness(self.bridge.state(), now, nav_ok, lio_position_w, start=start)

    def start_real_mission(self, request, response):                       # noqa: ARG002
        from geometry_msgs.msg import PoseStamped

        now = time.monotonic()
        if self.real_start is not None or self.real_stop_reason is not None:
            response.message = self.real_stop_reason or "Mission already triggered"
            return response
        reason = self.real_readiness(now, start=True)
        if reason is None and (
                self._real_trigger.get_subscription_count() != 1
                or self._cmd_subscription.get_publisher_count() != 1):
            reason = "Expected one planner on the real trigger and PVA topics"
        if reason is not None:
            response.message = reason
            return response
        trigger = PoseStamped()
        trigger.header.stamp = self.node.get_clock().now().to_msg()
        trigger.header.frame_id = FRAME_L
        trigger.pose.orientation.w = 1.0
        self._real_trigger.publish(trigger)
        self.real_start = now, stamp_us(trigger.header.stamp)
        response.success = True
        response.message = "Planner triggered; waiting for fresh PVA"
        return response

    def lock_real_mission(self, reason):
        self.real_stop_reason = reason
        self.relay.disable(reason)
        self.log(f"real mission output locked: {reason}. Pilot retains flight-mode authority.")

    def stop_real_mission(self, request, response):                        # noqa: ARG002
        if self.real_stop_reason is None:
            self.lock_real_mission("operator disabled PVA")
        response.success = True
        response.message = self.real_stop_reason
        return response

    def update_real_relay(self, now):
        if self.real_start is None or self.real_stop_reason is not None:
            return
        reason = self.real_readiness(now)
        if reason is not None:
            self.lock_real_mission(reason)
            return
        start_wall, start_stamp = self.real_start
        sample = self.relay.newest
        fresh = (sample is not None and self.relay.newest_source_us > start_stamp
                 and self.relay.newest_wall >= start_wall
                 and self.relay.age_s(now) < self.args.silence_abort_s
                 and self.source_is_fresh(self.relay.newest_source_us, self.args.silence_abort_s))
        if not fresh:
            if self.relay.enabled or now - start_wall > 2.0:
                self.lock_real_mission("fresh post-trigger PVA unavailable")
            return
        if sample.trajectory_flag != TRAJECTORY_STATUS_READY:
            reason = "mission completed" if self.relay.completed else "planner stopped or aborted"
            self.lock_real_mission(reason)
        elif not self.relay.enabled:
            self.relay.enable("fresh PVA after manual airborne start")

    # ---- the loop ----------------------------------------------------------------------------------
    def send_nav_sample(self, now):
        """Send a fresh odometry sample once and record any refusal."""
        if self._nav_t0 is None:
            self._nav_t0 = now
        if now - self._nav_t0 >= 1.0:
            self.nav_hz_measured = self._nav_n / (now - self._nav_t0)
            self._nav_t0, self._nav_n = now, 0
        if not self.lio["n"]:
            return

        source_us = self.lio["t_us"]
        p, q, v = self.lio["p"], self.lio["q"], self.lio["v"]
        if source_us != self._nav_checked_us:
            self._nav_sample_ok = self.nav_gate_ok(source_us, p, q)
            self._nav_checked_us = source_us

        age = now - self.lio["last_wall"]
        refused = nav_gates.refusal_reason(self._nav_sample_ok, age, self._nav_quality,
                                           self._nav_min_quality, self._nav_max_age)
        if self.real_stage is not None and not self.source_is_fresh(source_us, self._nav_max_age):
            refused = 2
        if not refused and source_us == self._nav_sent_source_us:
            return
        if refused == 2:
            self.nav_age_refused += 1
        elif refused == 3:
            self.nav_quality_refused += 1

        feed_us = 0
        if not refused:
            if self._nav_last_ok_wall and (now - self._nav_last_ok_wall) > self._nav_reset_gap > 0.0:
                self._nav_reset_counter = (self._nav_reset_counter + 1) & 0xFF
                self.nav_resets += 1
                self.log("bridge: estimator feed resumed after %.2f s (reset_counter=%d)"
                         % (now - self._nav_last_ok_wall, self._nav_reset_counter))
            # The pose and velocity apply at the LIO/IMU sample time. The FCU
            # converts this clock to boot time before EKF fusion.
            feed_us = source_us
            lead = self.args.nav_lead_s
            if lead:
                p = p.copy()
                p[:2] -= v[:2] * lead
            self.bridge.send_external_nav_l(feed_us, p, q, v, self.calib,
                                            z_trim=self.args.nav_z_trim_m,
                                            quality=self._nav_quality,
                                            reset_counter=self._nav_reset_counter)
            self._nav_last_ok_wall = now
            self._nav_sent_source_us = source_us
            self.nav_sent += 1
            self._nav_n += 1

        if self.nav_log is not None:
            st = self.bridge.state()
            self.nav_log.write(
                "%.4f,%d,%d,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%d,"
                "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%s,%.1f,%d,%d\n"
                % (now, feed_us, source_us, age, *p, *v, *q, refused, *st.pos, *st.vel,
                   int(st.ekf_ok), int(getattr(st, "ekf_flags", 0)), int(st.armed), st.mode,
                   self.nav_hz_measured, self._nav_quality, self._nav_reset_counter))
            self._nav_log_n += 1
            if self._nav_log_n % 100 == 0:
                self.nav_log.flush()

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
            self.next_nav += 1.0 / self.args.nav_hz
            if self.next_nav < now:
                self.next_nav = now + 1.0 / self.args.nav_hz
            self.send_nav_sample(now)

        sent = self.relay.tick(now)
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
                                "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d,%d\n"
                                % (now, self.args.setpoint_mode,
                                   mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                                   cmd.p[0], cmd.p[1], cmd.p[2],
                                   cmd.v[0], cmd.v[1], cmd.v[2],
                                   cmd.a[0], cmd.a[1], cmd.a[2],
                                   cmd.yaw, cmd.yaw_dot,
                                   -float(p_f[2]), p_f[0], p_f[1], p_f[2], yaw_out,
                                   cmd.trajectory_id, cmd.trajectory_flag, self.relay.newest_source_us,
                                   int(self.relay.newest_wall * 1e6), self.relay.last_tx_us))
            self.wire_log.flush()
        if sent is not None and self.sp_log is not None:
            p_f, yaw_out, cmd = sent
            fcu_boot_ms, fcu_rx_us, fcu_p, fcu_v = self.bridge.state().position_sample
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
                "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%d,%d\n" % (
                    now, self.lio["t_us"], p_f[0], p_f[1], p_f[2],
                    v_w[0], v_w[1], v_w[2], a_w[0], a_w[1], a_w[2],
                    *fcu_p, *fcu_v,
                    self.lio["p"][0], self.lio["p"][1], self.lio["p"][2], yaw_out,
                    self.relay.newest_source_us, int(self.relay.newest_wall * 1e6),
                    self.relay.last_tx_us, fcu_boot_ms, fcu_rx_us))
            self.sp_log.flush()

    def status_line(self):
        st = self.bridge.state()
        return ("nav_hz=%.1f nav_age=%.2f nav_sent=%d nav_skip=%d nav_age_ref=%d nav_q_ref=%d nav_resets=%d "
                "lio_hz=%.1f relay=%d sent=%d mode=%s armed=%d "
                "plan_rx=%d plan_ids=%d plan_age=%.2f plan_flag=%s refused=%d"
                % (self.nav_hz_measured,
                   0.0 if not self.lio["n"] else time.monotonic() - self.lio["last_wall"],
                   self.nav_sent, self.nav_skipped, self.nav_age_refused, self.nav_quality_refused,
                   self.nav_resets, self.lio.get("rate_slow", 0.0),
                   1 if self.relay.enabled else 0,
                   self.relay.n_sent, st.mode, 1 if st.armed else 0, self.relay.n_rx,
                   len(self.relay.ids_seen), self.relay.age_s(), self.relay.last_flag,
                   self.relay.n_refused))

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
        self.log("bridge/process: %s at %.1f Hz (floor %.1f Hz), with body-frame twist"
                 % (self.args.lio_topic, hz, self.args.lio_floor_hz))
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
        transport = {}
        if self.real_stage is not None:
            transport = dict(baud=self.args.real_baud, real_target_system=self.args.real_target_system,
                             position_hz=20.0, attitude_hz=10.0)
        self.bridge = self._injected_bridge or MavlinkBridge(url=self.args.mav, log=self.log, **transport)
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
            # Legacy t_sim_us still identifies the latest LIO source sample.
            self.sp_log.write("t_wall,t_sim_us,cmd_x,cmd_y,cmd_z,vel_x,vel_y,vel_z,acc_x,acc_y,acc_z,"
                              "fcu_x,fcu_y,fcu_z,fcu_vx,fcu_vy,fcu_vz,lio_x,lio_y,lio_z,yaw_cmd,"
                              "cmd_source_us,cmd_rx_mono_us,wire_tx_mono_us,fcu_boot_ms,fcu_rx_mono_us\n")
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
                                "yaw_out,trajectory_id,trajectory_flag,"
                                "cmd_source_us,cmd_rx_mono_us,wire_tx_mono_us\n")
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
        if self.real_stage is not None:
            self.update_real_relay(now)
        elif self.relay is not None and self.relay.enabled:
            if st is not None and st.armed and st.mode not in ("GUIDED", ""):
                self.relay.disable("the FCU left GUIDED (%s): the plan is off the wire" % st.mode)
            elif self.relay.aborted:
                self.relay.disable("the plan declared the tour ABORTED")
            elif self.relay.completed:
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
        while self.rclpy.ok() and not stop["flag"]:
            self.bridge.poll()
            self.rclpy.spin_once(self.node, timeout_sec=0.0)
            self.step()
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
    ap.add_argument("--lio-vel-topic", default="", help=argparse.SUPPRESS)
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
    ap.add_argument("--ff-vel-max", type=float, default=0.0, help=argparse.SUPPRESS)
    ap.add_argument("--ff-acc-max", type=float, default=0.0, help=argparse.SUPPRESS)
    ap.add_argument("--ff-acc-slew", type=float, default=0.0, help=argparse.SUPPRESS)
    ap.add_argument("--ff-acc-zero-z", action="store_true", help=argparse.SUPPRESS)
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
                    help="reject LIO body velocity above this magnitude (m/s); 0 disables")
    ap.add_argument("--wire-log", default="",
                    help="one row per setpoint PUT ON MESSAGE 84: the L input beside the W/wire "
                         "output and the field mask.  Without it, \"the plan published a clean "
                         "command but the bridge sent something else\" is invisible")


def bridge_main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="the bridge as its own process (F2)")
    add_bridge_arguments(ap)
    ap.add_argument("--real-stage", choices=("nav", "mission"))
    ap.add_argument("--real-baud", type=int)
    ap.add_argument("--real-target-system", type=int)
    ap.add_argument("--real-mission-z", type=float)
    ap.add_argument("--real-max-xy-error", type=float, default=0.50)
    ap.add_argument("--real-max-z-error", type=float, default=0.25)
    ap.add_argument("--real-start-z-tolerance", type=float, default=0.30)
    args = ap.parse_args(argv)
    if args.real_stage is not None:
        if not args.calib_file or not args.real_target_system or not 1 <= args.real_target_system <= 255:
            ap.error("real mode requires a site calibration and a target ArduPilot system ID")
        if os.environ.get("MAVLINK20") != "1":
            ap.error("set MAVLINK20=1 before launching the real bridge")
        if args.mav.startswith("/dev/") and (args.real_baud is None or args.real_baud <= 0):
            ap.error("real serial links require the configured baud rate")
        if not (math.isfinite(args.nav_max_age_s) and 0 < args.nav_max_age_s <= 0.30
                and math.isfinite(args.silence_abort_s) and 0 < args.silence_abort_s <= 0.30):
            ap.error("real nav and PVA must have positive freshness limits no greater than 0.30 s")
        if args.nav_lead_s or args.nav_z_trim_m or args.nav_reset_gap_s:
            ap.error("real mode uses measured poses without lead, altitude trim or inferred resets")
        if args.real_stage == "mission" and args.real_mission_z is None:
            ap.error("provide the planned altitude in the FCU local frame for real mission start")
        if args.real_stage == "mission" and (
                args.cmd_topic == "/plan/cmd" or args.trigger_topic == TRIGGER_TOPIC_DEFAULT):
            ap.error("use dedicated real PVA and trigger topics")
    return BridgeProcess(args).run()


if __name__ == "__main__":
    sys.exit(bridge_main())
