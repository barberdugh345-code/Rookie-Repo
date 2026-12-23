#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Kibo-RPC Int-Ball2 mission controller (Python 3.6+ / ROS Melodic compatible).

Changes from previous 163.64 s (12/12 Lv3) run:
- Time-race torque schedule: stops choking short/high-angle legs at 0.012 Nm
  (raises torque to 0.028 when rotation lags translation, 0.044 close & slow,
  drops to 0.008 once aligned for peak linear headroom, with smooth 6-10 deg ramp).
- ANGULAR_RATE_GAIN: 1.20 -> 2.25 (faster attitude settling tail).
- LINEAR_VELOCITY_GAIN: 1.40 -> 2.00, WRENCH_BRAKE_SAFETY: 0.78 -> 0.84,
  WRENCH_NAV_DELAY_COMP: 0.20 -> 0.16 (matched to verified zero-overshoot sim).
- ROT_ACCEL_EFF: 0.28 -> 0.14 (prevents premature timeouts on short high-roll legs).
- SKIP_HOVER_ON_FLYBY=True: avoids braking/thread-reset during <0.05 s fly-by RPCs.
- Sim-time leg logging: duration= logs mission clock seconds (plus wall= for RTF).
- USE_BODY_X_CRUISE kept False by default (turning it on hurts mixed-axis legs);
  fixed body_x_cruising flag if enabled manually for testing.
"""

import json
import math
import os
import threading
import time

import actionlib
import rospy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatus, CtlStatusType
from ib2_msgs.msg import Navigation, NavigationStatus
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from krpc_ib2_msgs.srv import CheckPoints, MissionFinished, MissionStart


class UserTemplate:
    """ROS node that starts, performs, and reports the mission flow."""

    USE_WRENCH_CONTROL = True
    BODY_MASS = 3.216
    BODY_INERTIA = 0.0136

    # Tuned /ctl/wrench profile: time-race torque allocation balances rotation
    # catch-up on short legs with linear braking headroom on long legs.
    WRENCH_FAN_TOTAL_LIMIT = 0.0598
    WRENCH_FAN_ALIGNED_TORQUE_LIMIT = 0.008   # Minimal torque once ang <= 6 deg & low omega
    WRENCH_FAN_FAR_TORQUE_LIMIT = 0.012       # Nominal cruise torque when translation dominates
    WRENCH_FAN_TORQUE_LIMIT = 0.028           # Elevated torque when rotation lags translation
    WRENCH_FAN_CLOSE_TORQUE_LIMIT = 0.044     # Full torque when close & slow
    WRENCH_FAN_BRAKE_TORQUE_LIMIT = 0.012     # Legacy fallback / low-error cap while moving
    WRENCH_TORQUE_RELEASE_SPEED = 0.085
    WRENCH_TORQUE_LAG_RATIO = 1.12            # Raise torque when t_rot_rem > t_trans_rem * ratio
    WRENCH_TORQUE_NOM_LINEAR = 0.014          # Reference torque for nominal linear time estimate
    WRENCH_TORQUE_NOM_ROT = 0.018             # Reference torque for nominal rotation time estimate
    WRENCH_CONTROL_DT = 0.025
    LINEAR_MAX_SPEED = 0.58
    LINEAR_VELOCITY_GAIN = 2.00
    LINEAR_ACCEL_GAIN = 4.55
    WRENCH_BRAKE_SAFETY = 0.84
    WRENCH_ROT_BRAKE_SAFETY = 0.72
    WRENCH_NAV_DELAY_COMP = 0.16
    ANGULAR_MAX_SPEED = 0.92
    ANGULAR_RATE_GAIN = 2.25
    ANGULAR_TORQUE_GAIN = 3.85

    # Keep corner-cut at 0.0 when using a center-referenced fly-by pass-through curve.
    CORNER_CUT_MAX_OFFSET = 0.0
    CORNER_CUT_BAND_RATIO = 0.0

    # Band-aware Level 3 arrival gate (kept inside 0.10 m radius & 10 deg bands).
    WRENCH_POS_TOL = 0.068
    WRENCH_ATT_TOL_DEG = 6.8
    WRENCH_VEL_TOL = 0.075
    WRENCH_OMEGA_TOL = 0.095
    WRENCH_HOLD_TIME = 0.04

    # Route & trajectory mode:
    # - STRAIGHT_SWEEP_MODE=False: Held-Karp shorter loop instead of X-only zig-zag.
    # - STRAIGHT_LINE_LOCK=False: allow smooth curving legs between adjacent checkpoints.
    STRAIGHT_SWEEP_MODE = False
    STRAIGHT_LINE_LOCK = False
    STRAIGHT_CROSS_TRACK_KP = 1.65       # Pull back onto the straight segment [1/s]
    STRAIGHT_CROSS_TRACK_MAX_V = 0.12    # Max lateral correction speed [m/s]
    STRAIGHT_CROSS_TRACK_KD_MULT = 1.75  # Extra braking multiplier on sideways/orbiting velocity
    STRAIGHT_DRIFT_TORQUE_CAP = 0.018    # Cap torque far out if drifting off-line
    STRAIGHT_DRIFT_ERR_THRESHOLD = 0.06  # Cross-track error [m] before capping torque
    STRAIGHT_DRIFT_VEL_THRESHOLD = 0.03  # Sideways speed [m/s] before capping torque

    FLYBY_ENABLE = True
    SKIP_HOVER_ON_FLYBY = True           # Skip stop/hover reset during <0.05 s intermediate RPCs
    FLYBY_ENTRY_RATIO = 0.78
    FLYBY_PROJ_RATIO = 0.84
    FLYBY_MAX_INWARD_SPEED = 0.145
    FLYBY_MAX_CROSS_SPEED = 0.080
    FLYBY_ATT_TOL_DEG = 6.2
    FLYBY_EXIT_ATT_GATE_DEG = 5.5        # Only command non-zero pass-through speed once aligned
    EXIT_GLIDE_OFFSET = 0.045
    EXIT_GLIDE_BAND_RATIO = 0.55
    FLYBY_TURN_SLOW_ANGLE_DEG = 55.0
    FLYBY_SHARP_TURN_SPEED = 0.10
    FLYBY_STRAIGHT_TURN_SPEED = 0.16
    USE_BODY_X_CRUISE = False            # Kept False: turning away/back slowed mixed-axis legs in sim
    BODY_X_CRUISE_MIN_LEG = 1.25
    BODY_X_CRUISE_SWITCH_DIST = 0.55
    WRENCH_VEL_EMA_ALPHA = 0.32

    WRENCH_HOVER_KI = 0.65
    WRENCH_HOVER_INT_DIST = 0.12
    WRENCH_HOVER_INT_VEL = 0.070
    WRENCH_HOVER_INT_LIMIT = 0.022
    WRENCH_HOVER_THREAD_DT = 0.02
    WRENCH_HOVER_STOP_TIMEOUT = 1.2

    WRENCH_SOFT_POS_TOL = 0.075
    WRENCH_SOFT_PROJ_TOL = 0.083
    WRENCH_SOFT_ANG_TOL_DEG = 7.2
    WRENCH_SOFT_CRIT_TOL_DEG = 7.0
    WRENCH_SOFT_VEL_TOL = 0.075
    WRENCH_SOFT_OMEGA_TOL = 0.095
    WRENCH_SOFT_HOLD_TIME = 0.05

    MISSION_LIMIT = 300.0
    MOVE_TIMEOUT = 60.0
    CHECKPOINT_TIMEOUT = 6.0
    CANCEL_TIMEOUT = 8.0
    CHECKPOINT_CANCEL_TIMEOUT = 4.0
    STOP_CANCEL_WAIT = 1.5
    FINISH_RESERVE = 7.0
    CHECKPOINT_EVENT_RESERVE = 1.6
    MOVE_TIMEOUT_SCALE = 1.35
    MIN_MOVE_TIMEOUT = 11.0
    MAX_MOVE_RETRIES = 1
    MAX_SCORE_CORRECTIONS = 3
    SCORE_RETRY_SLACK = 2.0
    POSITION_LOCK_MARGIN_RATIO = 0.55
    TOP_BAND_SAFE_MARGIN_RATIO = 0.82
    NAVIGATION_STARTUP_TIMEOUT = 30.0
    EXACT_ROUTE_LIMIT = 14

    TRANS_SKIP_THRESHOLD = 0.03
    TRANS_ACCEL_EFF = 0.028
    TRANS_CRUISE_SPEED = 0.36
    TRANS_CRUISE_DIST = (TRANS_CRUISE_SPEED ** 2) / TRANS_ACCEL_EFF
    ROT_SKIP_THRESHOLD = 0.02
    ROT_ACCEL_EFF = 0.14
    ROT_CRUISE_SPEED = 0.72
    ROT_CRUISE_ANGLE = (ROT_CRUISE_SPEED ** 2) / ROT_ACCEL_EFF
    ROT_TIEBREAK_WEIGHT = 0.25
    ROUTE_SETTLE_TIME = 0.45

    STABLE_LINEAR_SPEED = 0.075
    STABLE_ANGULAR_SPEED = 0.095
    STABLE_HOLD_TIME = 0.04
    STABLE_WAIT_TIMEOUT = 0.30
    READY_NAVIGATION_STATES = (
        NavigationStatus.NAV_FUSION,
        NavigationStatus.NAV_SLAM,
    )

    def __init__(self):
        rospy.init_node('krpc_user')

        self._checkpoint_client = actionlib.SimpleActionClient(
            '/event/checkpoint_passed', CheckpointPassedAction)
        self._command_client = actionlib.SimpleActionClient(
            '/ctl/command', CtlCommandAction)

        self._mission_start = rospy.ServiceProxy(
            '/event/mission_start', MissionStart, persistent=True)
        self._mission_finished = rospy.ServiceProxy(
            '/event/mission_finished', MissionFinished, persistent=True)
        self._checkpoints = rospy.ServiceProxy(
            '/mission/get_checkpoints', CheckPoints, persistent=True)

        self._state_lock = threading.RLock()
        self._action_lock = threading.RLock()
        self._started = False
        self._action_active = False
        self._command_safe = True
        self._checkpoint_safe = True
        self._wrench_runtime = self.USE_WRENCH_CONTROL
        self._stop_requested = False
        self._mission_started_at = None
        self._goalpoint_id = None
        self._sim_mode = os.getenv('SIM_MODE', 'regular').strip().lower()
        self._current_position = None
        self._current_orientation = None
        self._linear_velocity = None
        self._angular_velocity = None
        self._linear_speed = None
        self._angular_speed = None
        self._nav_stamp = None
        self._nav_sim_time = None
        self._nav_monotonic = None
        self._navigation_status = NavigationStatus.NAV_OFF
        self._ctl_status = None
        self._last_hover_int_err = [0.0, 0.0, 0.0]

        self._hover_stop_event = threading.Event()
        self._hover_thread = None
        self._last_leg_mode = 'stop'

        self._wrench_publisher = rospy.Publisher(
            '/ctl/wrench', WrenchStamped, queue_size=1)
        self._ctl_status_subscriber = rospy.Subscriber(
            '/ctl/status', CtlStatus, self._callback_ctl_status)
        self._navigation_subscriber = rospy.Subscriber(
            '/sensor_fusion/navigation', Navigation, self._callback_navigation)

        self._start_subscriber = rospy.Subscriber(
            '/ib2_user/start', UserLogic, self._callback_start)
        self._stop_server = rospy.Service(
            '/ib2_user/stop', StopProcessingUserNode, self._stop_processing)

        rospy.set_param('/ib2_user/ready', True)

    @staticmethod
    def _now_sec():
        sim_now = rospy.Time.now().to_sec()
        return sim_now if sim_now > 0.0 else time.monotonic()

    def _remaining_time(self):
        if self._mission_started_at is None:
            return self.MISSION_LIMIT
        return max(0.0, self.MISSION_LIMIT - (self._now_sec() - self._mission_started_at))

    def _wait_for_server(self, name, wait_function, reserve=0.0, max_wait=10.0):
        timeout = min(max_wait, self._remaining_time() - reserve)
        if timeout <= 0.0 or not wait_function(rospy.Duration(timeout)):
            rospy.logerr('Timed out waiting for %s', name)
            return False
        return True

    def _call_service_with_reconnect(self, proxy_attr, service_name, service_type, timeout):
        if timeout <= 0.0:
            raise RuntimeError('mission deadline reached before %s' % service_name)
        rospy.wait_for_service(service_name, timeout=timeout)
        proxy = getattr(self, proxy_attr)
        try:
            return proxy()
        except rospy.ServiceException as exc:
            rospy.logwarn('Persistent call to %s failed (%s); reconnecting', service_name, exc)
            try:
                proxy.close()
            except Exception:
                pass
            proxy = rospy.ServiceProxy(service_name, service_type, persistent=False)
            setattr(self, proxy_attr, proxy)
            rospy.wait_for_service(service_name, timeout=max(0.5, min(timeout, 3.0)))
            return proxy()

    def _notify_mission_start(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            return False
        response = self._call_service_with_reconnect(
            '_mission_start', '/event/mission_start', MissionStart, timeout)
        rospy.loginfo('mission_start: success=%s message=%s', response.success, response.message)
        return response.success

    def _notify_mission_finished(self):
        timeout = min(5.0, self._remaining_time())
        if timeout <= 0.0:
            rospy.logerr('Mission deadline reached before finish notification')
            return False
        response = self._call_service_with_reconnect(
            '_mission_finished', '/event/mission_finished', MissionFinished, timeout)
        rospy.loginfo('mission_finished: success=%s message=%s', response.success, response.message)
        return response.success

    @staticmethod
    def _number_list(value, expected_length, field_name):
        if not isinstance(value, list) or len(value) < expected_length:
            raise ValueError('%s must contain at least %d numbers' % (field_name, expected_length))
        numbers = [float(item) for item in value[:expected_length]]
        if not all(math.isfinite(item) for item in numbers):
            raise ValueError('%s contains a non-finite number' % field_name)
        return numbers

    @staticmethod
    def _parse_bands(raw_bands, attitude=False):
        bands = []
        if not isinstance(raw_bands, list):
            return bands
        for item in raw_bands:
            if not isinstance(item, dict):
                continue
            key = 'angle' if attitude else 'radius'
            fallback = item.get('threshold', item.get('distance') if not attitude else None)
            threshold = item.get(key, item.get('margin', fallback))
            level = item.get('level', item.get('score', item.get('point', item.get('points'))))
            try:
                threshold, level = float(threshold), int(level)
            except (TypeError, ValueError):
                continue
            if math.isfinite(threshold) and threshold >= 0.0:
                bands.append((threshold, level))
        return sorted(bands, key=lambda item: item[0])

    def _parse_checkpoint(self, checkpoint):
        checkpoint_id = checkpoint.get(
            'checkpoint_id', checkpoint.get('checkpointid', checkpoint.get('id')))
        if checkpoint_id is None:
            raise ValueError('checkpoint is missing checkpoint_id')
        position = self._number_list(checkpoint.get('position'), 3, 'position')
        attitude = checkpoint.get('attitude') or {}
        if not isinstance(attitude, dict):
            raise ValueError('attitude must be an object')
        quaternion = attitude.get('quaternion') or checkpoint.get('quaternion') or [0.0, 0.0, 0.0, 1.0]
        quaternion = self._number_list(quaternion, 4, 'attitude.quaternion')
        q_norm = math.sqrt(sum(v * v for v in quaternion))
        if q_norm < 1e-9:
            raise ValueError('attitude.quaternion cannot be a zero quaternion')
        quaternion = [v / q_norm for v in quaternion]
        marker_pose = checkpoint.get('marker_pose') or {}
        marker_position = None
        if isinstance(marker_pose, dict) and marker_pose.get('position') is not None:
            marker_position = self._number_list(marker_pose.get('position'), 3, 'marker_pose.position')
        distance_bands = self._parse_bands(checkpoint.get('score_bands', checkpoint.get('bands')))
        centering_bands = self._parse_bands(attitude.get('centering_bands'), attitude=True)
        roll_bands = self._parse_bands(attitude.get('roll_bands'), attitude=True)
        return {
            'checkpoint_id': int(checkpoint_id),
            'position': position,
            'quaternion': quaternion,
            'marker_position': marker_position,
            'distance_bands': distance_bands or [(0.1, 3), (0.2, 2), (0.3, 1)],
            'centering_bands': centering_bands,
            'roll_bands': roll_bands,
        }

    def _get_checkpoint_targets(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        response = self._call_service_with_reconnect(
            '_checkpoints', '/mission/get_checkpoints', CheckPoints, timeout)
        rospy.loginfo('get_checkpoints: success=%s message=%s', response.success, response.message)
        if not response.success:
            raise RuntimeError('checkpoint service failed: %s' % response.message)
        payload = json.loads(response.message)
        raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints'))
        if not isinstance(raw_checkpoints, list) or not raw_checkpoints:
            raise ValueError('checkpoint response contains no checkpoints')
        targets = [self._parse_checkpoint(item) for item in raw_checkpoints if isinstance(item, dict)]
        if not targets:
            raise ValueError('checkpoint response contains no valid checkpoint objects')
        targets.sort(key=lambda target: target['checkpoint_id'])
        ids = [target['checkpoint_id'] for target in targets]
        if len(targets) != 12:
            rospy.logwarn('Expected 12 veryhard checkpoints, received %d', len(targets))
        if len(ids) != len(set(ids)):
            raise ValueError('checkpoint response contains duplicate checkpoint IDs')
        goalpoint_id = payload.get('goalpoint_id')
        if goalpoint_id is not None:
            goalpoint_id = int(goalpoint_id)
        self._goalpoint_id = goalpoint_id
        route = self._plan_short_route(targets, goalpoint_id)
        route_ids = [item['checkpoint_id'] for item in route]
        if sorted(route_ids) != sorted(ids) or len(route_ids) != len(set(route_ids)):
            rospy.logerr('Route planner returned an incomplete route; using nearest-order fallback')
            non_goal = [item for item in targets if item['checkpoint_id'] != goalpoint_id]
            goal = [item for item in targets if item['checkpoint_id'] == goalpoint_id]
            route = sorted(non_goal, key=lambda t: t['checkpoint_id']) + goal
        rospy.loginfo('Checkpoint route contains all %d points: %s', len(route),
                      [item['checkpoint_id'] for item in route])
        return route

    def _callback_ctl_status(self, message):
        with self._state_lock:
            self._ctl_status = message.type.type

    def _callback_navigation(self, message):
        p = message.pose.pose.position
        coordinates = (p.x, p.y, p.z)
        if not all(math.isfinite(v) for v in coordinates):
            return
        o = message.pose.pose.orientation
        lin = message.twist.linear
        ang = message.twist.angular
        stamp = message.pose.header.stamp
        nav_sim = stamp.to_sec() if stamp is not None else 0.0
        now_sec = self._now_sec()
        with self._state_lock:
            self._current_position = coordinates
            self._current_orientation = (o.x, o.y, o.z, o.w)
            self._linear_velocity = (lin.x, lin.y, lin.z)
            self._angular_velocity = (ang.x, ang.y, ang.z)
            self._linear_speed = math.sqrt(lin.x * lin.x + lin.y * lin.y + lin.z * lin.z)
            self._angular_speed = math.sqrt(ang.x * ang.x + ang.y * ang.y + ang.z * ang.z)
            self._nav_stamp = stamp
            self._nav_sim_time = nav_sim if nav_sim > 0.0 else now_sec
            self._nav_monotonic = time.monotonic()
            self._navigation_status = message.status.status

    @staticmethod
    def _normalize_quaternion(q):
        norm = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
        if norm <= 1e-9:
            return (0.0, 0.0, 0.0, 1.0)
        inv = 1.0 / norm
        return (q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv)

    @staticmethod
    def _unit_vector(v):
        norm = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        if norm <= 1e-9:
            return (0.0, 0.0, 0.0)
        inv = 1.0 / norm
        return (v[0] * inv, v[1] * inv, v[2] * inv)

    @staticmethod
    def _rotate_vector(v, q):
        x, y, z, w = q
        vx, vy, vz = v
        return (
            (w * w + x * x - y * y - z * z) * vx + 2.0 * (x * y - w * z) * vy + 2.0 * (x * z + w * y) * vz,
            2.0 * (x * y + w * z) * vx + (w * w - x * x + y * y - z * z) * vy + 2.0 * (y * z - w * x) * vz,
            2.0 * (x * z - w * y) * vx + 2.0 * (y * z + w * x) * vy + (w * w - x * x - y * y + z * z) * vz,
        )

    @staticmethod
    def _vector_angle_deg(a, b):
        dot = max(-1.0, min(1.0, a[0] * b[0] + a[1] * b[1] + a[2] * b[2]))
        return math.degrees(math.acos(dot))

    @staticmethod
    def _quaternion_multiply(l, r):
        x1, y1, z1, w1 = l
        x2, y2, z2, w2 = r
        return (
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        )

    @classmethod
    def _quaternion_from_vectors(cls, source, target):
        src = cls._unit_vector(source)
        dst = cls._unit_vector(target)
        dot = max(-1.0, min(1.0, src[0] * dst[0] + src[1] * dst[1] + src[2] * dst[2]))
        if dot > 0.999999:
            return (0.0, 0.0, 0.0, 1.0)
        if dot < -0.999999:
            ortho = (0.0, 1.0, 0.0) if abs(src[0]) > 0.9 else (1.0, 0.0, 0.0)
            axis = cls._unit_vector((
                src[1] * ortho[2] - src[2] * ortho[1],
                src[2] * ortho[0] - src[0] * ortho[2],
                src[0] * ortho[1] - src[1] * ortho[0],
            ))
            return (axis[0], axis[1], axis[2], 0.0)
        cross = (
            src[1] * dst[2] - src[2] * dst[1],
            src[2] * dst[0] - src[0] * dst[2],
            src[0] * dst[1] - src[1] * dst[0],
        )
        return cls._normalize_quaternion((cross[0], cross[1], cross[2], 1.0 + dot))

    @classmethod
    def _roll_error_deg(cls, q_meas, q_ref, view_axis):
        axis = cls._unit_vector(view_axis)
        if sum(v * v for v in axis) < 1e-12:
            return 0.0
        def projected_up(q):
            qn = cls._normalize_quaternion(q)
            up = cls._rotate_vector((0.0, 0.0, 1.0), qn)
            if abs(sum(up[i] * axis[i] for i in range(3))) > 0.95:
                up = cls._rotate_vector((0.0, 1.0, 0.0), qn)
            along = sum(up[i] * axis[i] for i in range(3))
            return cls._unit_vector(tuple(up[i] - along * axis[i] for i in range(3)))
        pr = projected_up(q_ref)
        pm = projected_up(q_meas)
        if sum(v * v for v in pr) < 1e-12 or sum(v * v for v in pm) < 1e-12:
            return 0.0
        cross = (pr[1]*pm[2]-pr[2]*pm[1], pr[2]*pm[0]-pr[0]*pm[2], pr[0]*pm[1]-pr[1]*pm[0])
        sin_term = sum(cross[i] * axis[i] for i in range(3))
        cos_term = max(-1.0, min(1.0, sum(pr[i] * pm[i] for i in range(3))))
        return math.degrees(math.atan2(sin_term, cos_term))

    @classmethod
    def _marker_aimed_quaternion(cls, position, marker_position, reference_quaternion):
        ref_q = cls._normalize_quaternion(reference_quaternion)
        if marker_position is None:
            return ref_q
        view_axis = cls._unit_vector((marker_position[0]-position[0], marker_position[1]-position[1], marker_position[2]-position[2]))
        if sum(v*v for v in view_axis) < 1e-12:
            return ref_q
        ref_forward = cls._unit_vector(cls._rotate_vector((1.0, 0.0, 0.0), ref_q))
        aligned = cls._normalize_quaternion(cls._quaternion_multiply(cls._quaternion_from_vectors(ref_forward, view_axis), ref_q))
        for _ in range(4):
            roll_delta = cls._roll_error_deg(aligned, ref_q, view_axis)
            if abs(roll_delta) < 1e-5:
                break
            half = math.radians(-roll_delta) * 0.5
            s = math.sin(half)
            aligned = cls._normalize_quaternion(cls._quaternion_multiply((view_axis[0]*s, view_axis[1]*s, view_axis[2]*s, math.cos(half)), aligned))
        return aligned

    @staticmethod
    def _band_level(value, bands):
        for threshold, level in bands:
            if value <= threshold:
                return level
        return 0

    def _compute_corner_cut_position(self, checkpoint, prev_position, next_checkpoint):
        center = checkpoint['position']
        if next_checkpoint is None:
            return list(center)
        dist_bands = checkpoint.get('distance_bands') or []
        if not dist_bands or prev_position is None:
            return list(center)
        max_shift = min(self.CORNER_CUT_MAX_OFFSET, dist_bands[0][0] * self.CORNER_CUT_BAND_RATIO)
        if max_shift <= 1e-4:
            return list(center)
        v_prev = self._unit_vector((prev_position[0]-center[0], prev_position[1]-center[1], prev_position[2]-center[2]))
        np_ = next_checkpoint['position']
        v_next = self._unit_vector((np_[0]-center[0], np_[1]-center[1], np_[2]-center[2]))
        bx, by, bz = v_prev[0]+v_next[0], v_prev[1]+v_next[1], v_prev[2]+v_next[2]
        bnorm = math.sqrt(bx*bx+by*by+bz*bz)
        if bnorm < 0.20:
            return list(center)
        shift_mag = max_shift * min(1.0, bnorm * 0.70)
        return [center[0]+(bx/bnorm)*shift_mag, center[1]+(by/bnorm)*shift_mag, center[2]+(bz/bnorm)*shift_mag]

    def _compute_exit_glide_position(self, checkpoint, next_checkpoint):
        center = checkpoint['position']
        if next_checkpoint is None:
            return list(center)
        dist_bands = checkpoint.get('distance_bands') or []
        max_glide = min(self.EXIT_GLIDE_OFFSET, dist_bands[0][0]*self.EXIT_GLIDE_BAND_RATIO if dist_bands else self.EXIT_GLIDE_OFFSET)
        if max_glide <= 1e-4:
            return list(center)
        np_ = next_checkpoint['position']
        u_next = self._unit_vector((np_[0]-center[0], np_[1]-center[1], np_[2]-center[2]))
        return [center[i]+u_next[i]*max_glide for i in range(3)]

    def _estimate_checkpoint_score(self, checkpoint):
        with self._state_lock:
            position = self._current_position
            quaternion = self._current_orientation
        if position is None or quaternion is None:
            return None
        quaternion = self._normalize_quaternion(quaternion)
        position_error = math.sqrt(sum((position[a]-checkpoint['position'][a])**2 for a in range(3)))
        measurements = [('position', position_error, checkpoint['distance_bands'])]
        if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners':
            va = self._unit_vector((checkpoint['marker_position'][0]-position[0], checkpoint['marker_position'][1]-position[1], checkpoint['marker_position'][2]-position[2]))
            cf = self._unit_vector(self._rotate_vector((1.0, 0.0, 0.0), quaternion))
            measurements.append(('centering', self._vector_angle_deg(cf, va), checkpoint['centering_bands']))
            if checkpoint['roll_bands']:
                measurements.append(('roll', abs(self._roll_error_deg(quaternion, checkpoint['quaternion'], va)), checkpoint['roll_bands']))
        measured = [(n, v, b, self._band_level(v, b)) for n, v, b in measurements if b]
        if not measured:
            return None
        levels = [item[3] for item in measured]
        best_level = min(max(level for _, level in item[2]) for item in measured)
        return {'level': 0 if any(l == 0 for l in levels) else min(levels), 'best_level': best_level, 'criteria': {n: {'error': v, 'level': l, 'bands': b} for n, v, b, l in measured}}

    @staticmethod
    def _distance_between(a, b):
        return math.sqrt((a[0]-b[0])**2+(a[1]-b[1])**2+(a[2]-b[2])**2)

    @classmethod
    def _max_fan_force(cls, fx, fy, fz, tx, ty, tz):
        o0 = o1 = o2 = o3 = o4 = o5 = o6 = o7 = 0.0
        if fx >= 0.0: a = fx*0.3315; o4=o5=o6=o7=a
        else: a = -fx*0.3315; o0=o1=o2=o3=a
        if fy >= 0.0: a = fy*0.6027; o1+=a; o2+=a; o6+=a; o7+=a
        else: a = -fy*0.6027; o0+=a; o3+=a; o4+=a; o5+=a
        if fz >= 0.0: a = fz*0.4911; o2+=a; o3+=a; o4+=a; o7+=a
        else: a = -fz*0.4911; o0+=a; o1+=a; o5+=a; o6+=a
        if tx >= 0.0: a = tx*19.8198; o1+=a; o3+=a; o4+=a; o6+=a
        else: a = -tx*19.8198; o0+=a; o2+=a; o5+=a; o7+=a
        if ty >= 0.0: a = ty*13.1935; o2+=a; o3+=a; o5+=a; o6+=a
        else: a = -ty*13.1935; o0+=a; o1+=a; o4+=a; o7+=a
        if tz >= 0.0: a = tz*7.3257; o0+=a; o3+=a; o6+=a; o7+=a
        else: a = -tz*7.3257; o1+=a; o2+=a; o4+=a; o5+=a
        vals = (o0,o1,o2,o3,o4,o5,o6,o7)
        return max(vals)-min(vals)

    @classmethod
    def _available_axis_force(cls, dir_body, torque_body, headroom_scale=1.0):
        tx, ty, tz = torque_body[0]*headroom_scale, torque_body[1]*headroom_scale, torque_body[2]*headroom_scale
        lim = cls.WRENCH_FAN_TOTAL_LIMIT
        if cls._max_fan_force(0.0,0.0,0.0,tx,ty,tz) >= lim: return 0.01
        dx, dy, dz = dir_body
        lo, hi = 0.0, 0.19
        for _ in range(12):
            mid = 0.5*(lo+hi)
            if cls._max_fan_force(dx*mid,dy*mid,dz*mid,tx,ty,tz) <= lim: lo = mid
            else: hi = mid
        return max(0.01, lo)

    @classmethod
    def _scale_force_for_fan_limit(cls, force_body, torque_body):
        fx, fy, fz = force_body; tx, ty, tz = torque_body; lim = cls.WRENCH_FAN_TOTAL_LIMIT
        if cls._max_fan_force(fx,fy,fz,tx,ty,tz) <= lim: return (fx,fy,fz)
        if cls._max_fan_force(0.0,0.0,0.0,tx,ty,tz) >= lim: return (0.0,0.0,0.0)
        lo, hi = 0.0, 1.0
        for _ in range(12):
            mid = 0.5*(lo+hi)
            if cls._max_fan_force(fx*mid,fy*mid,fz*mid,tx,ty,tz) <= lim: lo = mid
            else: hi = mid
        return (fx*lo,fy*lo,fz*lo)

    @classmethod
    def _max_axis_torque(cls, axis_body, fan_limit=None):
        max_t = cls._max_fan_force(0.0,0.0,0.0,axis_body[0],axis_body[1],axis_body[2])
        limit = cls.WRENCH_FAN_CLOSE_TORQUE_LIMIT if fan_limit is None else fan_limit
        return limit/max_t if max_t > 1e-9 else 0.005

    @classmethod
    def _pose_leg_time(cls, left_position, left_orientation, right_position, right_orientation, use_wrench=None):
        if use_wrench is None: use_wrench = cls.USE_WRENCH_CONTROL
        distance = cls._distance_between(left_position, right_position)
        dot = abs(sum(left_orientation[i]*right_orientation[i] for i in range(4)))
        angle = 2.0*math.acos(min(1.0, dot))
        if use_wrench:
            tt = 0.0 if distance <= cls.TRANS_SKIP_THRESHOLD else (2.0*math.sqrt(distance/cls.TRANS_ACCEL_EFF) if distance <= cls.TRANS_CRUISE_DIST else 2.0*math.sqrt(cls.TRANS_CRUISE_DIST/cls.TRANS_ACCEL_EFF)+(distance-cls.TRANS_CRUISE_DIST)/cls.TRANS_CRUISE_SPEED)
            rt = 0.0 if angle <= cls.ROT_SKIP_THRESHOLD else (2.0*math.sqrt(angle/cls.ROT_ACCEL_EFF) if angle <= cls.ROT_CRUISE_ANGLE else 2.0*math.sqrt(cls.ROT_CRUISE_ANGLE/cls.ROT_ACCEL_EFF)+(angle-cls.ROT_CRUISE_ANGLE)/cls.ROT_CRUISE_SPEED)
            return max(tt,rt)+cls.ROT_TIEBREAK_WEIGHT*angle+cls.ROUTE_SETTLE_TIME
        tt = 0.0 if distance <= cls.TRANS_SKIP_THRESHOLD else 4.0+distance*13.0
        rt = 0.0 if angle <= cls.ROT_SKIP_THRESHOLD else 4.2*angle
        return max(tt,rt)+3.5

    def _leg_time(self, lp, lo, cp):
        return self._pose_leg_time(lp, lo, cp['position'], self._checkpoint_route_orientation(cp), use_wrench=self._wrench_runtime)

    def _checkpoint_route_orientation(self, cp):
        if cp['marker_position'] is not None and self._sim_mode != 'beginners':
            return self._marker_aimed_quaternion(cp['position'], cp['marker_position'], cp['quaternion'])
        return cp['quaternion']

    def _estimate_route_time(self, cps):
        with self._state_lock: p, o = self._current_position, self._current_orientation
        if p is None: return float('inf')
        o = o or (0.0,0.0,0.0,1.0); tot = 0.0
        for cp in cps:
            tot += self._leg_time(p, o, cp); p = cp['position']; o = self._checkpoint_route_orientation(cp)
        return tot

    def _move_timeout_for_pose(self, tp, to, is_goal=False):
        r = 3.0 if is_goal else (self.FINISH_RESERVE+self.CHECKPOINT_EVENT_RESERVE)
        ma = self._remaining_time()-r
        if ma <= 2.0: return 0.0
        with self._state_lock: p, o = self._current_position, self._current_orientation
        if p is None: return min(self.MOVE_TIMEOUT, ma)
        return min(self.MOVE_TIMEOUT, ma, max(self.MIN_MOVE_TIMEOUT, self._pose_leg_time(p, o or (0,0,0,1), tp, to, use_wrench=self._wrench_runtime)*self.MOVE_TIMEOUT_SCALE))

    @staticmethod
    def _pose_safely_inside_top_band(est, mr=None):
        if est is None or est['level'] < est['best_level']: return False
        if mr is None: return True
        for c in est['criteria'].values():
            if c['bands'] and c['error'] > c['bands'][0][0]*mr: return False
        return True

    def _build_score_correction_target(self, cp, est):
        with self._state_lock: p = self._current_position
        tp = list(cp['position'])
        if p is not None and cp['marker_position'] is not None and self._sim_mode != 'beginners':
            pi = est['criteria'].get('position') if est else None
            if pi is not None and pi['bands'] and pi['level'] >= est['best_level'] and pi['error'] <= pi['bands'][0][0]*self.POSITION_LOCK_MARGIN_RATIO:
                tp = list(p)
        to = self._marker_aimed_quaternion(tp, cp['marker_position'], cp['quaternion']) if cp['marker_position'] is not None and self._sim_mode != 'beginners' else list(cp['quaternion'])
        return tp, to

    def _score_retry_is_affordable(self, cp, rem, est=None, is_goal=False):
        if est is None: est = self._estimate_checkpoint_score(cp)
        if est is None or self._pose_safely_inside_top_band(est, self.TOP_BAND_SAFE_MARGIN_RATIO): return False, est, None, None
        rt = self._estimate_route_time(rem)
        with self._state_lock: p, o = self._current_position, self._current_orientation
        if p is None: return False, est, None, None
        cpos, cori = self._build_score_correction_target(cp, est)
        retry_t = max(self.MIN_MOVE_TIMEOUT, self._pose_leg_time(p, o or (0,0,0,1), cpos, cori, use_wrench=self._wrench_runtime))
        rb = 3.0 if is_goal else self.FINISH_RESERVE
        return self._remaining_time() > (rb+self.SCORE_RETRY_SLACK+(len(rem)+1)*self.CHECKPOINT_EVENT_RESERVE+rt*1.12+retry_t*self.MOVE_TIMEOUT_SCALE), est, cpos, cori

    def _is_settled(self):
        with self._state_lock: ls, a = self._linear_speed, self._angular_speed
        return ls is not None and a is not None and ls <= self.STABLE_LINEAR_SPEED and a <= self.STABLE_ANGULAR_SPEED

    def _wait_until_stable(self):
        s = self._now_sec(); mw = max(0.0, min(self.STABLE_WAIT_TIMEOUT, self._remaining_time()-self.FINISH_RESERVE))
        dl = s+mw; wd = time.monotonic()+max(2.0, mw*4.0); ss = None
        while not rospy.is_shutdown() and self._now_sec() < dl and time.monotonic() < wd:
            now = self._now_sec()
            if self._is_settled():
                ss = ss or now
                if now-ss >= self.STABLE_HOLD_TIME: return True
            else: ss = None
            time.sleep(0.025)
        return False

    def _wait_for_navigation(self):
        dl = time.monotonic()+self.NAVIGATION_STARTUP_TIMEOUT
        while not rospy.is_shutdown() and time.monotonic() < dl:
            with self._state_lock: r = self._current_position is not None and self._navigation_status in self.READY_NAVIGATION_STATES
            if r: return True
            time.sleep(0.1)
        return False

    def _plan_short_route(self, checkpoints, goalpoint_id=None, log_route=True):
        with self._state_lock:
            current_position = self._current_position
            current_orientation = self._current_orientation
        goal = next((item for item in checkpoints if item['checkpoint_id'] == goalpoint_id), None)
        remaining = [item for item in checkpoints if item is not goal]
        if not remaining:
            route = []
        elif current_position is None:
            route = sorted(remaining, key=lambda item: item['checkpoint_id'])
        elif self.STRAIGHT_SWEEP_MODE:
            avg_x = sum(item['position'][0] for item in remaining) / len(remaining)
            forward_sign = 1.0 if avg_x >= current_position[0] else -1.0
            route = sorted(remaining, key=lambda item: (forward_sign * item['position'][0], item['checkpoint_id']))
        elif len(remaining) <= self.EXACT_ROUTE_LIMIT:
            count = len(remaining)
            start_ori = current_orientation or (0.0, 0.0, 0.0, 1.0)
            target_oris = [self._checkpoint_route_orientation(item) for item in remaining]
            start_costs = [self._pose_leg_time(current_position, start_ori, remaining[i]['position'], target_oris[i], use_wrench=self._wrench_runtime) for i in range(count)]
            leg_costs = [[self._pose_leg_time(remaining[l]['position'], target_oris[l], remaining[r]['position'], target_oris[r], use_wrench=self._wrench_runtime) for r in range(count)] for l in range(count)]
            costs, parents = {}, {}
            for i in range(count):
                mask = 1 << i
                costs[(mask, i)] = start_costs[i]
                parents[(mask, i)] = None
            for mask in range(1, 1 << count):
                for last in range(count):
                    cur = costs.get((mask, last))
                    if cur is None: continue
                    for nxt in range(count):
                        bit = 1 << nxt
                        if mask & bit: continue
                        nstate = (mask | bit, nxt)
                        ncost = cur + leg_costs[last][nxt]
                        if ncost < costs.get(nstate, float('inf')):
                            costs[nstate] = ncost
                            parents[nstate] = last
            full_mask = (1 << count) - 1
            goal_ori = self._checkpoint_route_orientation(goal) if goal is not None else None
            last = min(range(count), key=lambda i: costs[(full_mask, i)] + (self._pose_leg_time(remaining[i]['position'], target_oris[i], goal['position'], goal_ori, use_wrench=self._wrench_runtime) if goal is not None else 0.0))
            order, mask = [], full_mask
            while last is not None:
                order.append(last)
                prev = parents[(mask, last)]
                mask ^= 1 << last
                last = prev
            route = [remaining[i] for i in reversed(order)]
        else:
            route = sorted(remaining, key=lambda item: item['checkpoint_id'])
        if goal is not None:
            route.append(goal)
        if log_route:
            label = 'Straight-sweep route' if self.STRAIGHT_SWEEP_MODE else 'Held-Karp route'
            rospy.loginfo('%s (%d checkpoints): %s', label, len(route), [item['checkpoint_id'] for item in route])
        return route

    @staticmethod
    def _is_action_active_state(st):
        return st in (0,1,6,7)

    def _ensure_client_idle(self, name, client, ct):
        with self._action_lock: st = client.get_state()
        if not self._is_action_active_state(st): return True
        wl = min(ct, max(0.0, self._remaining_time()-self.FINISH_RESERVE))
        if wl > 0.0 and client.wait_for_result(rospy.Duration(wl*0.5)): return True
        with self._action_lock: client.cancel_goal()
        return wl > 0.0 and client.wait_for_result(rospy.Duration(wl))

    def _publish_wrench(self, fb, tb):
        msg = WrenchStamped(); msg.header.stamp = rospy.Time.now(); msg.header.frame_id = 'body'
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = fb
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = tb
        self._wrench_publisher.publish(msg)

    def _publish_zero_wrench(self):
        self._publish_wrench((0.0,0.0,0.0),(0.0,0.0,0.0))

    def _ensure_wrench_standby(self):
        with self._state_lock:
            ctl_status = self._ctl_status
            nav_stamp = self._nav_stamp
        if ctl_status == CtlStatusType.STAND_BY:
            return True
        if not self._ensure_client_idle('/ctl/command', self._command_client, self.CANCEL_TIMEOUT):
            return False
        goal = CtlCommandGoal()
        goal.target.header.stamp = nav_stamp if nav_stamp is not None else rospy.Time.now()
        goal.target.header.frame_id = 'iss_body'
        goal.target.pose.orientation.w = 1.0
        goal.type.type = CtlStatusType.STAND_BY
        with self._action_lock:
            self._command_client.send_goal(goal)
        if not self._command_client.wait_for_result(rospy.Duration(2.5)):
            with self._action_lock:
                self._command_client.cancel_goal()
            self._command_client.wait_for_result(rospy.Duration(2.0))
        deadline = self._now_sec() + 2.5
        wall_deadline = time.monotonic() + 20.0
        while not rospy.is_shutdown() and self._now_sec() < deadline and time.monotonic() < wall_deadline:
            with self._state_lock:
                if self._ctl_status == CtlStatusType.STAND_BY:
                    time.sleep(0.03)
                    return True
            time.sleep(0.02)
        with self._state_lock:
            confirmed = self._ctl_status == CtlStatusType.STAND_BY
        if not confirmed:
            rospy.logwarn('Could not confirm /ctl/status STAND_BY; /ctl/wrench will not be used')
        return confirmed

    def _start_hover_hold(self, target_position, target_orientation, init_int_err=None):
        self._stop_hover_hold()
        if not self._wrench_runtime:
            return
        with self._state_lock:
            if self._stop_requested or self._ctl_status != CtlStatusType.STAND_BY:
                return
            int_seed = list(init_int_err) if init_int_err is not None else list(self._last_hover_int_err)
        t_pos = tuple(float(v) for v in target_position[:3])
        t_ori = self._normalize_quaternion(target_orientation)
        self._hover_stop_event.clear()

        def _hover_loop():
            int_err = int_seed
            last_sim = self._now_sec()
            max_i = self.WRENCH_HOVER_INT_LIMIT / max(1e-6, self.WRENCH_HOVER_KI)
            try:
                while not rospy.is_shutdown() and not self._hover_stop_event.is_set():
                    now = self._now_sec()
                    step_dt = max(0.0, min(0.15, now - last_sim)) if now > last_sim else 0.0
                    if now > last_sim:
                        last_sim = now
                    with self._state_lock:
                        stop_req = self._stop_requested
                        ctl_status = self._ctl_status
                        pos, ori = self._current_position, self._current_orientation
                        vel, omega = self._linear_velocity, self._angular_velocity
                        nav_age = (now - self._nav_sim_time) if self._nav_sim_time is not None else 999.0
                        wall_nav_age = (time.monotonic() - self._nav_monotonic) if self._nav_monotonic is not None else 999.0
                    if stop_req or ctl_status != CtlStatusType.STAND_BY:
                        break
                    if pos is None or ori is None or vel is None or omega is None or nav_age > 1.5 or wall_nav_age > 20.0:
                        self._publish_zero_wrench()
                        self._hover_stop_event.wait(self.WRENCH_HOVER_THREAD_DT)
                        continue
                    q_m = self._normalize_quaternion(ori)
                    q_m_conj = (-q_m[0], -q_m[1], -q_m[2], q_m[3])
                    dx, dy, dz = t_pos[0] - pos[0], t_pos[1] - pos[1], t_pos[2] - pos[2]
                    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                    q_target = tuple(-v for v in t_ori) if sum(t_ori[i] * q_m[i] for i in range(4)) < 0.0 else t_ori
                    qe = self._quaternion_multiply((-q_target[0], -q_target[1], -q_target[2], q_target[3]), q_m)
                    if qe[3] < 0.0:
                        qe = (-qe[0], -qe[1], -qe[2], -qe[3])
                    sin_half = math.sqrt(qe[0] * qe[0] + qe[1] * qe[1] + qe[2] * qe[2])
                    theta = 2.0 * math.atan2(sin_half, qe[3])
                    if sin_half > 1e-7:
                        err_axis = (-qe[0] / sin_half, -qe[1] / sin_half, -qe[2] / sin_half)
                        alpha_avail = (self._max_axis_torque(err_axis, self.WRENCH_FAN_CLOSE_TORQUE_LIMIT) * self.WRENCH_ROT_BRAKE_SAFETY) / self.BODY_INERTIA
                        w_speed = min(self.ANGULAR_MAX_SPEED, math.sqrt(2.0 * alpha_avail * theta), self.ANGULAR_RATE_GAIN * theta)
                        wc = tuple(w_speed * c for c in err_axis)
                    else:
                        wc = (0.0, 0.0, 0.0)
                    t_body = tuple(self.ANGULAR_TORQUE_GAIN * self.BODY_INERTIA * (wc[i] - omega[i]) for i in range(3))
                    max_fj_t = self._max_fan_force(0.0, 0.0, 0.0, *t_body)
                    if max_fj_t > self.WRENCH_FAN_CLOSE_TORQUE_LIMIT:
                        r_t = self.WRENCH_FAN_CLOSE_TORQUE_LIMIT / max_fj_t
                        t_body = tuple(v * r_t for v in t_body)
                    if dist < self.WRENCH_HOVER_INT_DIST and math.sqrt(sum(v * v for v in vel)) < self.WRENCH_HOVER_INT_VEL:
                        int_err = [max(-max_i, min(max_i, int_err[i] + (dx, dy, dz)[i] * step_dt)) for i in range(3)]
                    else:
                        int_err = [v * 0.85 for v in int_err]
                    v_cap = min(0.08, math.sqrt(max(0.0, 0.08 * dist)))
                    v_raw = tuple(self.LINEAR_VELOCITY_GAIN * d for d in (dx, dy, dz))
                    v_mag = math.sqrt(sum(v * v for v in v_raw))
                    v_scale = min(1.0, v_cap / v_mag) if v_mag > 1e-9 else 1.0
                    f_world = tuple(self.LINEAR_ACCEL_GAIN * (v_raw[i] * v_scale - vel[i]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[i] for i in range(3))
                    f_body = self._scale_force_for_fan_limit(self._rotate_vector(f_world, q_m_conj), t_body)
                    if self._hover_stop_event.is_set():
                        break
                    with self._state_lock:
                        if self._stop_requested or self._hover_thread is not threading.current_thread() or self._hover_stop_event.is_set():
                            break
                        self._publish_wrench(f_body, t_body)
                    self._hover_stop_event.wait(self.WRENCH_HOVER_THREAD_DT)
            finally:
                with self._state_lock:
                    owns = self._hover_thread is threading.current_thread()
                    stop_req = self._stop_requested
                    if owns:
                        self._last_hover_int_err = list(int_err)
                if owns and not self._hover_stop_event.is_set() and not stop_req:
                    self._publish_zero_wrench()

        thread = threading.Thread(target=_hover_loop, name='krpc_hover_hold', daemon=True)
        with self._state_lock:
            self._hover_thread = thread
        thread.start()

    def _stop_hover_hold(self):
        with self._state_lock:
            thread = self._hover_thread
            self._hover_stop_event.set()
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=self.WRENCH_HOVER_STOP_TIMEOUT)
        with self._state_lock:
            if self._hover_thread is thread:
                self._hover_thread = None

    def _compute_time_race_torque_limit(self, dist, ang_deg, theta_rad, speed_for_torque,
                                        speed_ang, brake_world, q_m_conj, err_axis):
        """Time-race torque cap: boost rotation only when it lags translation."""
        if ang_deg <= 6.0 and speed_ang <= self.WRENCH_OMEGA_TOL * 0.85:
            return self.WRENCH_FAN_ALIGNED_TORQUE_LIMIT
        if speed_for_torque < self.WRENCH_TORQUE_RELEASE_SPEED:
            if dist <= 0.12:
                return self.WRENCH_FAN_CLOSE_TORQUE_LIMIT
            return self.WRENCH_FAN_TORQUE_LIMIT if ang_deg > 10.0 else self.WRENCH_FAN_FAR_TORQUE_LIMIT
        if dist <= 0.25:
            if ang_deg <= 6.0:
                return self.WRENCH_FAN_BRAKE_TORQUE_LIMIT
            if ang_deg >= 10.0:
                return self.WRENCH_FAN_TORQUE_LIMIT
            return self.WRENCH_FAN_BRAKE_TORQUE_LIMIT + ((ang_deg - 6.0) / 4.0) * (
                self.WRENCH_FAN_TORQUE_LIMIT - self.WRENCH_FAN_BRAKE_TORQUE_LIMIT)
        if ang_deg <= 6.0:
            return self.WRENCH_FAN_BRAKE_TORQUE_LIMIT
        max_axis_fan_t = self._max_fan_force(0.0, 0.0, 0.0, *err_axis) if err_axis != (0.0, 0.0, 0.0) else 0.0
        if max_axis_fan_t > 1e-9:
            alpha_rot_nom = ((self.WRENCH_TORQUE_NOM_ROT / max_axis_fan_t) * self.WRENCH_ROT_BRAKE_SAFETY) / self.BODY_INERTIA
            t_rot_rem = 2.0 * math.sqrt(theta_rad / max(1e-3, alpha_rot_nom))
        else:
            t_rot_rem = 0.0
        brake_body = self._rotate_vector(brake_world, q_m_conj)
        max_axis_fan_f = self._max_fan_force(brake_body[0], brake_body[1], brake_body[2], 0.0, 0.0, 0.0)
        lin_budget = max(0.01, self.WRENCH_FAN_TOTAL_LIMIT - self.WRENCH_TORQUE_NOM_LINEAR)
        a_lin_nom = ((lin_budget / max_axis_fan_f) * self.WRENCH_BRAKE_SAFETY) / self.BODY_MASS if max_axis_fan_f > 1e-9 else 0.024
        t_trans_rem = (dist / max(0.08, speed_for_torque)) if speed_for_torque > 0.10 else 2.0 * math.sqrt(dist / max(1e-3, a_lin_nom))
        if t_rot_rem > t_trans_rem * self.WRENCH_TORQUE_LAG_RATIO:
            if ang_deg >= 10.0:
                return self.WRENCH_FAN_TORQUE_LIMIT
            return self.WRENCH_FAN_FAR_TORQUE_LIMIT + ((ang_deg - 6.0) / 4.0) * (self.WRENCH_FAN_TORQUE_LIMIT - self.WRENCH_FAN_FAR_TORQUE_LIMIT)
        return self.WRENCH_FAN_FAR_TORQUE_LIMIT

    def _move_to_pose_wrench(self, checkpoint_id, target_position, aimed_orientation,
                             timeout, score_checkpoint=None, straight_line=False,
                             flyby_speed_cap=None, is_goal=False):
        self._stop_hover_hold()
        self._last_leg_mode = 'stop'
        if not self._ensure_wrench_standby():
            self._wrench_runtime = False
            return None

        target_pos = tuple(float(v) for v in target_position[:3])
        eval_pos = tuple(float(v) for v in score_checkpoint['position'][:3]) if score_checkpoint is not None else target_pos
        allow_flyby = self.FLYBY_ENABLE and not is_goal
        q_goal_final = self._normalize_quaternion(aimed_orientation)
        q_goal_final_conj = (-q_goal_final[0], -q_goal_final[1], -q_goal_final[2], q_goal_final[3])
        q_goal_static = q_goal_final
        body_x_cruising = False
        band_r = score_checkpoint['distance_bands'][0][0] if (score_checkpoint and score_checkpoint.get('distance_bands')) else 0.10
        pos_tol = min(self.WRENCH_POS_TOL, band_r * 0.70)
        soft_pos_limit = min(max(pos_tol, self.WRENCH_SOFT_POS_TOL), band_r * 0.76)
        proj_pos_limit = min(max(pos_tol * 1.12, 0.078), band_r * 0.78)
        soft_proj_limit = min(max(proj_pos_limit, self.WRENCH_SOFT_PROJ_TOL), band_r * 0.84)
        flyby_entry_dist = band_r * self.FLYBY_ENTRY_RATIO
        flyby_proj_limit = band_r * self.FLYBY_PROJ_RATIO

        att_tol_deg = self.WRENCH_ATT_TOL_DEG
        soft_att_tol_deg = self.WRENCH_SOFT_ANG_TOL_DEG
        marker_pos = None
        ref_q = q_goal_final
        cent_limit = roll_limit = soft_cent_limit = soft_roll_limit = None
        if score_checkpoint is not None and self._sim_mode != 'beginners':
            marker_pos = score_checkpoint.get('marker_position')
            if score_checkpoint.get('quaternion') is not None:
                ref_q = self._normalize_quaternion(score_checkpoint['quaternion'])
            cent_bands = score_checkpoint.get('centering_bands') or []
            roll_bands = score_checkpoint.get('roll_bands') or []
            if cent_bands:
                att_tol_deg = min(att_tol_deg, cent_bands[0][0] * 0.72)
                soft_att_tol_deg = min(soft_att_tol_deg, cent_bands[0][0] * 0.78)
                cent_limit = cent_bands[0][0] * 0.70
                soft_cent_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, cent_bands[0][0] * 0.76)
            if roll_bands:
                att_tol_deg = min(att_tol_deg, roll_bands[0][0] * 0.72)
                soft_att_tol_deg = min(soft_att_tol_deg, roll_bands[0][0] * 0.78)
                roll_limit = roll_bands[0][0] * 0.70
                soft_roll_limit = min(self.WRENCH_SOFT_CRIT_TOL_DEG, roll_bands[0][0] * 0.76)

        start_sim = self._now_sec()
        deadline = start_sim + max(0.0, timeout)
        soft_deadline = start_sim + max(2.0, timeout * 0.72)
        wall_deadline = time.monotonic() + max(120.0, timeout * 20.0)
        stable_since = soft_stable_since = None
        int_err = [0.0, 0.0, 0.0]
        v_ema = None
        last_sim = start_sim
        leg_start_pos = leg_dir = None
        leg_len = 0.0
        completed = False

        try:
            while not rospy.is_shutdown() and self._now_sec() < deadline and time.monotonic() < wall_deadline:
                now = self._now_sec()
                step_dt = max(0.0, min(0.20, now - last_sim)) if now > last_sim else 0.0
                if now > last_sim:
                    last_sim = now
                with self._state_lock:
                    stop_requested = self._stop_requested
                    ctl_status = self._ctl_status
                    pos, ori = self._current_position, self._current_orientation
                    vel, omega = self._linear_velocity, self._angular_velocity
                    nav_age = (now - self._nav_sim_time) if self._nav_sim_time is not None else 999.0
                    wall_nav_age = (time.monotonic() - self._nav_monotonic) if self._nav_monotonic is not None else 999.0
                if stop_requested:
                    return False
                if ctl_status != CtlStatusType.STAND_BY:
                    self._publish_zero_wrench()
                    return False
                if pos is None or ori is None or vel is None or omega is None or nav_age > 1.5 or wall_nav_age > 20.0:
                    self._publish_zero_wrench()
                    time.sleep(self.WRENCH_CONTROL_DT)
                    continue

                if leg_start_pos is None:
                    leg_start_pos = pos
                    sx, sy, sz = target_pos[0] - pos[0], target_pos[1] - pos[1], target_pos[2] - pos[2]
                    leg_len = math.sqrt(sx * sx + sy * sy + sz * sz)
                    if leg_len > 1e-4:
                        leg_dir = (sx / leg_len, sy / leg_len, sz / leg_len)
                        if self.USE_BODY_X_CRUISE and leg_len >= self.BODY_X_CRUISE_MIN_LEG:
                            q_now = self._normalize_quaternion(ori)
                            body_x = self._unit_vector(self._rotate_vector((1.0, 0.0, 0.0), q_now))
                            candidates = []
                            for travel_axis in (leg_dir, tuple(-v for v in leg_dir)):
                                q_cand = self._normalize_quaternion(self._quaternion_multiply(self._quaternion_from_vectors(body_x, travel_axis), q_now))
                                qdot = abs(sum(q_cand[i] * q_now[i] for i in range(4)))
                                candidates.append((2.0 * math.acos(min(1.0, qdot)), q_cand))
                            q_goal_static = min(candidates, key=lambda item: item[0])[1]
                            body_x_cruising = True

                q_m = self._normalize_quaternion(ori)
                q_m_conj = (-q_m[0], -q_m[1], -q_m[2], q_m[3])
                dx, dy, dz = target_pos[0] - pos[0], target_pos[1] - pos[1], target_pos[2] - pos[2]
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                edx, edy, edz = eval_pos[0] - pos[0], eval_pos[1] - pos[1], eval_pos[2] - pos[2]
                eval_dist = math.sqrt(edx * edx + edy * edy + edz * edz)

                if body_x_cruising and dist <= self.BODY_X_CRUISE_SWITCH_DIST:
                    q_goal_static = q_goal_final
                    body_x_cruising = False

                straight_blend = min(1.0, max(0.0, dist / 0.15))
                use_straight = straight_line and leg_dir is not None and straight_blend > 0.0
                e_perp = (0.0, 0.0, 0.0)
                e_perp_mag = v_perp_mag = 0.0
                if use_straight:
                    rx, ry, rz = pos[0] - leg_start_pos[0], pos[1] - leg_start_pos[1], pos[2] - leg_start_pos[2]
                    s_proj = max(0.0, rx * leg_dir[0] + ry * leg_dir[1] + rz * leg_dir[2])
                    e_perp = (rx - s_proj * leg_dir[0], ry - s_proj * leg_dir[1], rz - s_proj * leg_dir[2])
                    e_perp_mag = math.sqrt(e_perp[0] ** 2 + e_perp[1] ** 2 + e_perp[2] ** 2)
                    v_along_line = vel[0] * leg_dir[0] + vel[1] * leg_dir[1] + vel[2] * leg_dir[2]
                    v_perp_mag = math.sqrt((vel[0] - v_along_line * leg_dir[0]) ** 2 + (vel[1] - v_along_line * leg_dir[1]) ** 2 + (vel[2] - v_along_line * leg_dir[2]) ** 2)

                speed_lin = math.sqrt(vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2])
                speed_ang = math.sqrt(omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2])
                if v_ema is None:
                    v_ema = list(vel)
                else:
                    a = self.WRENCH_VEL_EMA_ALPHA
                    v_ema = [(1.0 - a) * v_ema[i] + a * vel[i] for i in range(3)]
                speed_ema = math.sqrt(v_ema[0] * v_ema[0] + v_ema[1] * v_ema[1] + v_ema[2] * v_ema[2])

                in_score_band = in_soft_score_band = True
                if marker_pos is not None:
                    view_axis = self._unit_vector((marker_pos[0] - pos[0], marker_pos[1] - pos[1], marker_pos[2] - pos[2]))
                    if cent_limit is not None or soft_cent_limit is not None:
                        cent_err = self._vector_angle_deg(self._unit_vector(self._rotate_vector((1.0, 0.0, 0.0), q_m)), view_axis)
                        if cent_limit is not None and cent_err > cent_limit:
                            in_score_band = False
                        if soft_cent_limit is not None and cent_err > soft_cent_limit:
                            in_soft_score_band = False
                    if roll_limit is not None or soft_roll_limit is not None:
                        roll_err = abs(self._roll_error_deg(q_m, ref_q, view_axis))
                        if roll_limit is not None and roll_err > roll_limit:
                            in_score_band = False
                        if soft_roll_limit is not None and roll_err > soft_roll_limit:
                            in_soft_score_band = False

                q_target = tuple(-v for v in q_goal_static) if sum(q_goal_static[i] * q_m[i] for i in range(4)) < 0.0 else q_goal_static
                q_target_conj = (-q_target[0], -q_target[1], -q_target[2], q_target[3])
                qe = self._quaternion_multiply(q_target_conj, q_m)
                if qe[3] < 0.0:
                    qe = (-qe[0], -qe[1], -qe[2], -qe[3])
                sin_half = math.sqrt(qe[0] * qe[0] + qe[1] * qe[1] + qe[2] * qe[2])
                theta = 2.0 * math.atan2(sin_half, qe[3])
                ang_deg = math.degrees(theta)

                err_axis = (-qe[0] / sin_half, -qe[1] / sin_half, -qe[2] / sin_half) if sin_half > 1e-7 else (0.0, 0.0, 0.0)
                dir_world = (dx / dist, dy / dist, dz / dist) if dist > 1e-6 else (0.0, 0.0, 0.0)
                brake_world = (-dir_world[0], -dir_world[1], -dir_world[2])
                torque_limit = self._compute_time_race_torque_limit(
                    dist, ang_deg, theta, max(speed_lin, speed_ema), speed_ang, brake_world, q_m_conj, err_axis)
                if use_straight and dist > 0.15 and (e_perp_mag > self.STRAIGHT_DRIFT_ERR_THRESHOLD or v_perp_mag > self.STRAIGHT_DRIFT_VEL_THRESHOLD):
                    torque_limit = min(torque_limit, self.STRAIGHT_DRIFT_TORQUE_CAP)

                if sin_half > 1e-7:
                    alpha_avail = (self._max_axis_torque(err_axis, torque_limit) * self.WRENCH_ROT_BRAKE_SAFETY) / self.BODY_INERTIA
                    w_speed = min(self.ANGULAR_MAX_SPEED, math.sqrt(2.0 * alpha_avail * theta), self.ANGULAR_RATE_GAIN * theta)
                    wc = tuple(w_speed * c for c in err_axis)
                else:
                    wc = (0.0, 0.0, 0.0)
                t_body = tuple(self.ANGULAR_TORQUE_GAIN * self.BODY_INERTIA * (wc[i] - omega[i]) for i in range(3))
                max_fj_t = self._max_fan_force(0.0, 0.0, 0.0, *t_body)
                if max_fj_t > torque_limit:
                    r_t = torque_limit / max_fj_t
                    t_body = tuple(v * r_t for v in t_body)

                overspeed_brake = False
                if dist > 1e-6:
                    avail_force = min(
                        self._available_axis_force(self._rotate_vector(brake_world, q_m_conj), t_body, 1.0),
                        self._available_axis_force(self._rotate_vector(brake_world, q_target_conj), t_body, 1.0),
                    )
                    a_brake = (avail_force * self.WRENCH_BRAKE_SAFETY) / self.BODY_MASS
                    v_along = sum(vel[i] * dir_world[i] for i in range(3))
                    d_eff = max(0.0, dist - self.WRENCH_NAV_DELAY_COMP * max(0.0, v_along))

                    if body_x_cruising:
                        af_fin = self._available_axis_force(self._rotate_vector(brake_world, q_goal_final_conj), (0.0, 0.0, 0.0), 1.0)
                        ab_fin_safe = (af_fin * self.WRENCH_BRAKE_SAFETY * 0.72) / self.BODY_MASS
                        v_sw_safe = math.sqrt(2.0 * ab_fin_safe * self.BODY_X_CRUISE_SWITCH_DIST * 0.85)
                        v_bx_cap = math.sqrt(v_sw_safe * v_sw_safe + 2.0 * a_brake * max(0.0, d_eff - self.BODY_X_CRUISE_SWITCH_DIST))
                        v_speed = min(self.LINEAR_MAX_SPEED, math.sqrt(2.0 * a_brake * d_eff), v_bx_cap, self.LINEAR_VELOCITY_GAIN * d_eff)
                    else:
                        v_exit = 0.0
                        if allow_flyby and flyby_speed_cap is not None:
                            approaching = (edx * dir_world[0] + edy * dir_world[1] + edz * dir_world[2]) > 0.0
                            v_along_ema = sum(v_ema[i] * dir_world[i] for i in range(3))
                            v_cross_ema = math.sqrt(max(0.0, speed_ema * speed_ema - v_along_ema * v_along_ema))
                            att_gate = min(self.FLYBY_EXIT_ATT_GATE_DEG, self.FLYBY_ATT_TOL_DEG * 0.9)
                            if (approaching and in_score_band and ang_deg <= att_gate and
                                    speed_ang <= self.WRENCH_OMEGA_TOL * 0.85 and
                                    v_along_ema <= self.FLYBY_MAX_INWARD_SPEED * 0.90 and
                                    v_cross_ema <= self.FLYBY_MAX_CROSS_SPEED * 0.85):
                                v_exit = min(flyby_speed_cap, self.FLYBY_MAX_INWARD_SPEED * 0.80)
                        v_speed = min(self.LINEAR_MAX_SPEED, math.sqrt(v_exit * v_exit + 2.0 * a_brake * d_eff), max(v_exit, self.LINEAR_VELOCITY_GAIN * d_eff))
                    if dist < 0.28 and (v_along > v_speed + 0.03 or (use_straight and v_perp_mag > 0.04)):
                        overspeed_brake = True

                    if use_straight:
                        v_corr = [-self.STRAIGHT_CROSS_TRACK_KP * e_perp[i] for i in range(3)]
                        v_cm = math.sqrt(sum(c * c for c in v_corr))
                        if v_cm > self.STRAIGHT_CROSS_TRACK_MAX_V:
                            s_c = self.STRAIGHT_CROSS_TRACK_MAX_V / v_cm
                            v_corr = [c * s_c for c in v_corr]
                        v_ref = tuple(straight_blend * (v_speed * leg_dir[i] + v_corr[i]) + (1.0 - straight_blend) * v_speed * dir_world[i] for i in range(3))
                    else:
                        v_ref = tuple(v_speed * d for d in dir_world)
                else:
                    v_ref = (0.0, 0.0, 0.0)

                if dist < self.WRENCH_HOVER_INT_DIST and speed_ema < self.WRENCH_HOVER_INT_VEL:
                    max_i = self.WRENCH_HOVER_INT_LIMIT / max(1e-6, self.WRENCH_HOVER_KI)
                    int_err = [max(-max_i, min(max_i, int_err[i] + (dx, dy, dz)[i] * step_dt)) for i in range(3)]
                else:
                    int_err = [v * 0.85 for v in int_err]

                accel_gain = self.LINEAR_ACCEL_GAIN
                along_gain = accel_gain * (1.45 if (speed_lin > self.LINEAR_MAX_SPEED or overspeed_brake) else 1.0)
                if use_straight:
                    dv = (v_ref[0] - vel[0], v_ref[1] - vel[1], v_ref[2] - vel[2])
                    dv_a = dv[0] * leg_dir[0] + dv[1] * leg_dir[1] + dv[2] * leg_dir[2]
                    k_a = along_gain * self.BODY_MASS
                    k_p = accel_gain * self.STRAIGHT_CROSS_TRACK_KD_MULT * self.BODY_MASS
                    f_world = tuple(k_a * dv_a * leg_dir[i] + k_p * (dv[i] - dv_a * leg_dir[i]) + self.WRENCH_HOVER_KI * int_err[i] for i in range(3))
                else:
                    f_world = tuple(along_gain * (v_ref[i] - vel[i]) * self.BODY_MASS + self.WRENCH_HOVER_KI * int_err[i] for i in range(3))

                f_body = self._scale_force_for_fan_limit(self._rotate_vector(f_world, q_m_conj), t_body)
                with self._state_lock:
                    if self._stop_requested:
                        return False
                self._publish_wrench(f_body, t_body)

                eval_dist_proj = math.sqrt(sum(((pos[i] + v_ema[i] * self.WRENCH_NAV_DELAY_COMP) - eval_pos[i]) ** 2 for i in range(3)))
                if allow_flyby and not body_x_cruising and eval_dist <= flyby_entry_dist and ang_deg <= self.FLYBY_ATT_TOL_DEG and in_score_band and speed_ang <= self.WRENCH_OMEGA_TOL:
                    if eval_dist > 1e-5:
                        v_inward = sum(v_ema[i] * ((edx, edy, edz)[i] / eval_dist) for i in range(3))
                        v_cross = math.sqrt(max(0.0, speed_ema * speed_ema - v_inward * v_inward))
                    else:
                        v_inward, v_cross = 0.0, speed_ema
                    if -0.01 <= v_inward <= self.FLYBY_MAX_INWARD_SPEED and v_cross <= self.FLYBY_MAX_CROSS_SPEED and eval_dist_proj <= flyby_proj_limit:
                        with self._state_lock:
                            self._last_hover_int_err = list(int_err)
                        self._last_leg_mode = 'flyby'
                        completed = True
                        return True

                now = self._now_sec()
                if (not body_x_cruising and eval_dist <= pos_tol and eval_dist_proj <= proj_pos_limit and
                        ang_deg <= att_tol_deg and in_score_band and speed_ema <= self.WRENCH_VEL_TOL and speed_ang <= self.WRENCH_OMEGA_TOL):
                    stable_since = stable_since or now
                    if now - stable_since >= self.WRENCH_HOLD_TIME:
                        with self._state_lock:
                            self._last_hover_int_err = list(int_err)
                        completed = True
                        return True
                else:
                    stable_since = None

                if (not body_x_cruising and now >= soft_deadline and eval_dist <= soft_pos_limit and
                        eval_dist_proj <= soft_proj_limit and ang_deg <= soft_att_tol_deg and
                        in_soft_score_band and speed_ema <= self.WRENCH_SOFT_VEL_TOL and speed_ang <= self.WRENCH_SOFT_OMEGA_TOL):
                    soft_stable_since = soft_stable_since or now
                    if now - soft_stable_since >= self.WRENCH_SOFT_HOLD_TIME:
                        with self._state_lock:
                            self._last_hover_int_err = list(int_err)
                        completed = True
                        return True
                else:
                    soft_stable_since = None

                time.sleep(self.WRENCH_CONTROL_DT)

            rospy.logerr('Linear wrench movement to checkpoint %d timed out', checkpoint_id)
            return False
        finally:
            if not completed:
                self._publish_zero_wrench()

    def _move_to_pose(self, checkpoint_id, target_position, target_orientation,
                      marker_position=None, timeout=None, score_checkpoint=None, is_goal=False,
                      flyby_speed_cap=None):
        with self._state_lock:
            if self._stop_requested or not self._command_safe:
                return False
        reserve = 3.0 if is_goal else self.FINISH_RESERVE
        timeout = min(self.MOVE_TIMEOUT, timeout if timeout is not None else self.MOVE_TIMEOUT, self._remaining_time() - reserve)
        if timeout <= 0.0:
            return False
        aimed_orientation = (
            self._marker_aimed_quaternion(target_position, marker_position, target_orientation)
            if self._sim_mode != 'beginners' and marker_position is not None
            else self._normalize_quaternion(target_orientation)
        )
        if self._wrench_runtime:
            res = self._move_to_pose_wrench(
                checkpoint_id, target_position, aimed_orientation, timeout,
                score_checkpoint=score_checkpoint,
                straight_line=(self.STRAIGHT_LINE_LOCK and not is_goal),
                flyby_speed_cap=flyby_speed_cap, is_goal=is_goal)
            if res is not None:
                return res

        self._stop_hover_hold()
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server, reserve=reserve, max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False
        if not self._ensure_client_idle('/ctl/command', self._command_client, self.CANCEL_TIMEOUT):
            with self._state_lock:
                self._command_safe = False
            return False
        with self._state_lock:
            nav_stamp = self._nav_stamp
            current = self._current_orientation
        target = PoseStamped()
        target.header.stamp = nav_stamp if nav_stamp is not None else rospy.Time.now()
        target.header.frame_id = 'iss_body'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = target_position
        target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z, target.pose.orientation.w = aimed_orientation
        if current is not None and sum(current[i] * aimed_orientation[i] for i in range(4)) < 0.0:
            target.pose.orientation.x *= -1.0
            target.pose.orientation.y *= -1.0
            target.pose.orientation.z *= -1.0
            target.pose.orientation.w *= -1.0
        with self._state_lock:
            self._action_active = True
            self._command_safe = False
        goal = CtlCommandGoal()
        goal.target = target
        goal.type.type = CtlStatusType.MOVE_TO_ABSOLUTE_TARGET
        with self._action_lock:
            self._command_client.send_goal(goal)
        try:
            if not self._command_client.wait_for_result(rospy.Duration(timeout)):
                with self._action_lock:
                    self._command_client.cancel_goal()
                ct = min(self.CANCEL_TIMEOUT, max(0.0, self._remaining_time() - self.FINISH_RESERVE))
                cancelled = ct > 0.0 and self._command_client.wait_for_result(rospy.Duration(ct))
                with self._state_lock:
                    self._command_safe = cancelled
                return False
            with self._state_lock:
                self._command_safe = True
            with self._action_lock:
                result = self._command_client.get_result()
            return result is not None and result.type == CtlCommandResult.TERMINATE_SUCCESS
        finally:
            with self._state_lock:
                self._action_active = False

    def _move_to_checkpoint(self, checkpoint, timeout=None, is_goal=False, target_position=None,
                            flyby_speed_cap=None):
        return self._move_to_pose(
            checkpoint['checkpoint_id'],
            target_position if target_position is not None else checkpoint['position'],
            checkpoint['quaternion'],
            marker_position=checkpoint.get('marker_position'),
            timeout=timeout, score_checkpoint=checkpoint,
            is_goal=is_goal, flyby_speed_cap=flyby_speed_cap)

    def _notify_checkpoint_passed(self, checkpoint_id):
        with self._state_lock:
            if self._stop_requested or not self._checkpoint_safe:
                return False
        if not self._wait_for_server('/event/checkpoint_passed', self._checkpoint_client.wait_for_server, reserve=self.FINISH_RESERVE, max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False
        if not self._ensure_client_idle('/event/checkpoint_passed', self._checkpoint_client, self.CHECKPOINT_CANCEL_TIMEOUT):
            with self._state_lock:
                self._checkpoint_safe = False
            return False
        with self._state_lock:
            self._checkpoint_safe = False
        with self._action_lock:
            self._checkpoint_client.send_goal(CheckpointPassedGoal(checkpoint_id=checkpoint_id))
        timeout = min(self.CHECKPOINT_TIMEOUT, max(0.0, self._remaining_time() - self.FINISH_RESERVE))
        if timeout <= 0.0 or not self._checkpoint_client.wait_for_result(rospy.Duration(timeout)):
            with self._action_lock:
                self._checkpoint_client.cancel_goal()
            ct = min(self.CHECKPOINT_CANCEL_TIMEOUT, max(0.0, self._remaining_time() - self.FINISH_RESERVE))
            cancelled = ct > 0.0 and self._checkpoint_client.wait_for_result(rospy.Duration(ct))
            with self._state_lock:
                self._checkpoint_safe = cancelled
            return False
        with self._state_lock:
            self._checkpoint_safe = True
        with self._action_lock:
            state = self._checkpoint_client.get_state()
            result = self._checkpoint_client.get_result()
        if state != actionlib.GoalStatus.SUCCEEDED or result is None:
            rospy.logwarn('checkpoint_passed for %s failed: action state=%s result=%s', checkpoint_id, state, result)
            return False
        if hasattr(result, 'success') and not result.success:
            rospy.logwarn('checkpoint_passed for %s returned success=False', checkpoint_id)
            return False
        return True

    @staticmethod
    def _format_score_log(estimate):
        if estimate is None:
            return 'score=unknown'
        fields = ['level=%s' % estimate.get('level', '?')]
        for key in ('position', 'centering', 'roll'):
            item = estimate.get('criteria', {}).get(key)
            if item is not None:
                fields.append('%s=%.4f' % (key, item.get('error', float('nan'))))
        return ' '.join(fields)

    def _run_mission(self):
        if not self._wait_for_navigation():
            raise RuntimeError('navigation is not ready')
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server, reserve=self.FINISH_RESERVE):
            raise RuntimeError('movement controller is unavailable')
        if not self._wait_for_server('/event/checkpoint_passed', self._checkpoint_client.wait_for_server, reserve=self.FINISH_RESERVE):
            raise RuntimeError('checkpoint evaluator is unavailable')

        self._mission_started_at = self._now_sec()
        mission_started_wall = time.monotonic()
        if not self._notify_mission_start():
            raise RuntimeError('mission start was rejected')

        checkpoints = self._get_checkpoint_targets()
        if self._wrench_runtime and not self._ensure_wrench_standby():
            self._wrench_runtime = False
            rospy.logwarn('FALLBACK ACTIVE: using /ctl/command instead of /ctl/wrench; 12-checkpoint estimate may approach 272 s of the 300 s limit')

        pending = list(checkpoints)
        attempted = []
        evaluated = set()
        failed = []
        score_retries_used = 0

        while pending and not rospy.is_shutdown():
            with self._state_lock:
                if self._stop_requested:
                    self._stop_hover_hold()
                    return False
            if self._remaining_time() <= 2.5:
                failed.extend(i['checkpoint_id'] for i in pending if i['checkpoint_id'] not in failed)
                break

            checkpoint = pending[0]
            remaining_after = pending[1:]
            checkpoint_id = checkpoint['checkpoint_id']
            is_goal_last = not remaining_after and self._goalpoint_id is not None and checkpoint_id == self._goalpoint_id

            with self._state_lock:
                start_leg_pos = self._current_position
            next_cp = remaining_after[0] if remaining_after else None
            if start_leg_pos is not None and next_cp is not None and not is_goal_last:
                incoming = self._unit_vector(tuple(checkpoint['position'][i] - start_leg_pos[i] for i in range(3)))
                outgoing = self._unit_vector(tuple(next_cp['position'][i] - checkpoint['position'][i] for i in range(3)))
                turn_angle = self._vector_angle_deg(incoming, outgoing)
                if turn_angle >= self.FLYBY_TURN_SLOW_ANGLE_DEG:
                    flyby_speed_cap = self.FLYBY_SHARP_TURN_SPEED
                else:
                    blend = max(0.0, min(1.0, turn_angle / self.FLYBY_TURN_SLOW_ANGLE_DEG))
                    flyby_speed_cap = (1.0 - blend) * self.FLYBY_STRAIGHT_TURN_SPEED + blend * self.FLYBY_SHARP_TURN_SPEED
            else:
                flyby_speed_cap = None
            nav_target_pos = self._compute_corner_cut_position(checkpoint, start_leg_pos, next_cp)
            nav_target_ori = (
                self._marker_aimed_quaternion(nav_target_pos, checkpoint['marker_position'], checkpoint['quaternion'])
                if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners'
                else checkpoint['quaternion']
            )
            move_timeout = self._move_timeout_for_pose(nav_target_pos, nav_target_ori, is_goal=is_goal_last)
            if move_timeout <= 0.0:
                failed.extend(i['checkpoint_id'] for i in pending if i['checkpoint_id'] not in failed)
                break

            attempted.append(checkpoint_id)
            pending.pop(0)
            leg_started_sim = self._now_sec()
            leg_started_wall = time.monotonic()
            movement_ok = self._move_to_checkpoint(
                checkpoint, move_timeout, is_goal=is_goal_last,
                target_position=nav_target_pos, flyby_speed_cap=flyby_speed_cap)
            move_retry_attempted = False

            if not movement_ok:
                with self._state_lock:
                    if not self._command_safe:
                        failed.append(checkpoint_id)
                        failed.extend(i['checkpoint_id'] for i in pending if i['checkpoint_id'] not in failed)
                        break
                self._wait_until_stable()
                estimate = self._estimate_checkpoint_score(checkpoint)
                if not self._pose_safely_inside_top_band(estimate, self.TOP_BAND_SAFE_MARGIN_RATIO) and self.MAX_MOVE_RETRIES > 0:
                    retry_timeout = self._move_timeout_for_pose(checkpoint['position'], self._checkpoint_route_orientation(checkpoint), is_goal=is_goal_last)
                    retry_timeout = min(retry_timeout, max(0.0, self._remaining_time() - (3.0 if is_goal_last else self.FINISH_RESERVE + self.CHECKPOINT_EVENT_RESERVE)))
                    if retry_timeout > 0.0:
                        move_retry_attempted = True
                        movement_ok = self._move_to_checkpoint(checkpoint, retry_timeout, is_goal=is_goal_last)
                self._wait_until_stable()
                estimate = self._estimate_checkpoint_score(checkpoint)
                if not movement_ok and (estimate is None or estimate['level'] == 0):
                    failed.append(checkpoint_id)
                    continue
            else:
                if not self._wrench_runtime:
                    self._wait_until_stable()
                estimate = self._estimate_checkpoint_score(checkpoint)

            affordable, estimate, corr_pos, corr_ori = self._score_retry_is_affordable(
                checkpoint, remaining_after, estimate, is_goal=is_goal_last)
            score_retry_attempted = score_retry_succeeded = False
            if score_retries_used < self.MAX_SCORE_CORRECTIONS and affordable:
                ct = self._move_timeout_for_pose(corr_pos, corr_ori, is_goal=is_goal_last)
                if ct > 0.0:
                    score_retry_attempted = True
                    score_retries_used += 1
                    score_retry_succeeded = self._move_to_pose(
                        checkpoint_id, corr_pos, corr_ori,
                        marker_position=checkpoint.get('marker_position'),
                        timeout=ct, score_checkpoint=checkpoint, is_goal=is_goal_last)

            if checkpoint_id not in evaluated:
                evaluated.add(checkpoint_id)
                use_inline_rpc = (
                    self.SKIP_HOVER_ON_FLYBY and not is_goal_last and
                    movement_ok and self._last_leg_mode == 'flyby' and not score_retry_attempted
                )
                if use_inline_rpc:
                    ok_event = self._notify_checkpoint_passed(checkpoint_id)
                else:
                    glide_pos = list(corr_pos) if (score_retry_succeeded and corr_pos is not None) else self._compute_exit_glide_position(checkpoint, next_cp)
                    hold_ori = (
                        self._marker_aimed_quaternion(glide_pos, checkpoint['marker_position'], checkpoint['quaternion'])
                        if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners'
                        else checkpoint['quaternion']
                    )
                    self._start_hover_hold(glide_pos, hold_ori)
                    try:
                        ok_event = self._notify_checkpoint_passed(checkpoint_id)
                    finally:
                        self._stop_hover_hold()
                        with self._state_lock:
                            self._last_hover_int_err = [0.0, 0.0, 0.0]
                if not ok_event:
                    failed.append(checkpoint_id)
                    with self._state_lock:
                        if not self._checkpoint_safe:
                            failed.extend(i['checkpoint_id'] for i in pending if i['checkpoint_id'] not in failed)
                            break

            final_estimate = self._estimate_checkpoint_score(checkpoint)
            leg_duration = max(0.0, self._now_sec() - leg_started_sim)
            leg_wall = max(0.0, time.monotonic() - leg_started_wall)
            leg_distance = self._distance_between(start_leg_pos, nav_target_pos) if start_leg_pos is not None else float('nan')
            mode_label = self._last_leg_mode if movement_ok else 'stop'
            with self._state_lock:
                wrench_active = self._wrench_runtime and self._ctl_status == CtlStatusType.STAND_BY
            rospy.loginfo(
                'LEG checkpoint=%d distance=%.3fm duration=%.2fs wall=%.2fs mode=%s %s retries=%s ctl_wrench_active=%s',
                checkpoint_id, leg_distance, leg_duration, leg_wall, mode_label,
                self._format_score_log(final_estimate), (move_retry_attempted or score_retry_attempted), wrench_active)

        self._stop_hover_hold()
        total_sim = max(0.0, self._now_sec() - self._mission_started_at)
        total_wall = max(0.0, time.monotonic() - mission_started_wall)
        with self._state_lock:
            wrench_confirmed = self._wrench_runtime and self._ctl_status == CtlStatusType.STAND_BY
        rospy.loginfo(
            'CONTROLLER_FINAL wrench_runtime=%s ctl_status=%s fallback_command=%s confirmed_standby=%s total_sim=%.2fs total_wall=%.2fs',
            self._wrench_runtime, self._ctl_status, not self._wrench_runtime, wrench_confirmed, total_sim, total_wall)
        rospy.loginfo('Checkpoint attempts complete: attempted=%d evaluated=%d failed=%s', len(attempted), len(evaluated), failed)
        if rospy.is_shutdown():
            return False
        with self._state_lock:
            if self._stop_requested:
                return False
        return self._notify_mission_finished()

    def _callback_start(self, msg):
        with self._state_lock:
            if self._started:
                return
            self._started = True
        threading.Thread(target=self._mission_worker, name='krpc_mission_worker', daemon=True).start()

    def _mission_worker(self):
        try:
            if not self._run_mission():
                rospy.logerr('Mission did not finish successfully')
        except Exception as exc:
            self._stop_hover_hold()
            self._publish_zero_wrench()
            rospy.logerr('Mission stopped: %s', exc)

    def _stop_processing(self, request):
        try:
            with self._state_lock:
                action_active = self._action_active
                self._stop_requested = True
            self._stop_hover_hold()
            self._publish_zero_wrench()
            with self._action_lock:
                command_active = self._is_action_active_state(self._command_client.get_state())
                checkpoint_active = self._is_action_active_state(self._checkpoint_client.get_state())
                if action_active or command_active:
                    self._command_client.cancel_goal()
                if checkpoint_active:
                    self._checkpoint_client.cancel_goal()
            if action_active or command_active:
                self._command_client.wait_for_result(rospy.Duration(self.STOP_CANCEL_WAIT))
            if checkpoint_active:
                self._checkpoint_client.wait_for_result(rospy.Duration(self.STOP_CANCEL_WAIT))
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('Could not stop mission processing: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()