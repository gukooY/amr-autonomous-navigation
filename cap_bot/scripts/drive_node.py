#!/usr/bin/env python3
"""
drive_node — 자율주행 통합 노드 (cap_bot) [v34 - 진입로 도착 후 사전 Yaw 정렬]

[v34 변경점]
- 우측 진입로(ENTRY_RIGHT) X좌표 3.6 -> 3.65로 수정.
- 진입로 도달 시 직진/후진 PID를 바로 켜서 궤적이 크게 부풀어 오르는 충돌 위험 방지.
- PHASE_ENTRY_ALIGN 페이즈 추가: Nav2 종료 후 제자리에서 Yaw 0.0도 정렬 우선 수행.
"""

import json
import math
import threading

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import String, Bool, Float32
from geometry_msgs.msg import Twist, Quaternion, PoseStamped
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from nav_msgs.msg import Path
from action_msgs.msg import GoalStatus
from tf2_ros import Buffer, TransformListener

# ============================================================
# 진입로 / 랙 좌표 및 각도
# ============================================================
ENTRY_Y = -3.33

RACK_X = {
    "Rack1":  0.91,  "Rack2":  0.91,
    "Rack3":  1.53,  "Rack4":  1.53,
    "Rack5":  2.13,  "Rack6":  2.13,
    "Rack7":  2.75,  "Rack8":  2.75,
    "Rack9":  3.345,  "Rack10": 3.345,
}

RACK_YAW_DEG = {
    "Rack1":  (0.0, 0.0),
    "Rack2":  (0.0, 0.0),
    "Rack3":  (0.0, 0.0),
    "Rack4":  (0.0, 0.0),
    "Rack5":  (0.5, 0.5),
    "Rack6":  (0.5, 0.5),
    "Rack7":  (0.0, 0.0),
    "Rack8":  (0.0, 0.0),
    "Rack9":  (0.0, 0.0),
    "Rack10": (0.0, 0.0),
}

ENTRY_LEFT  = (0.0, ENTRY_Y, 0.0)
ENTRY_RIGHT = (3.65, ENTRY_Y, 0.0)  # ★ 3.6 -> 3.65 로 수정됨

# ============================================================
# 무인충전기(Home) 좌표 설정
# ============================================================
HOME_DOCK_X = 1.94
HOME_DOCK_Y = 0.20
HOME_PRE_Y  = -0.180
HOME_YAW    = math.pi / 2.0

# ============================================================
# 도킹 설정 상수
# ============================================================
DOCK_SPEED_MAX   = 0.08
DOCK_SPEED_MIN   = 0.03
DOCK_MAX_ANG     = 0.30
DOCK_MIN_ANG     = 0.05

DOCK_KP_X        = 0.8
DOCK_KD_X        = 0.4
DOCK_KP_Y        = 2.0
DOCK_KI_Y        = 0.1
DOCK_KD_Y        = 0.5
DOCK_KP_YAW      = 0.9
DOCK_KD_YAW      = 0.5

DOCK_TOL_X       = 0.005
DOCK_TOL_YAW     = math.radians(0.5)
DOCK_TOL_CTE_DRIVE = 0.02

DOCK_SAFETY_DIST = 0.4
DOCK_SAFETY_TIMEOUT_SEC = 30.0

DOCK_TOL_X_KEEP   = 0.015
DOCK_TOL_YAW_KEEP = math.radians(1.5)

UNDOCK_SPEED_FIXED = 0.06
UNDOCK_TOL_Y       = 0.01
UNDOCK_TOL_YAW     = math.radians(5.0)

PRESPIN_LOOKAHEAD_DIST = 1.0
PRESPIN_YAW_THRESHOLD  = math.radians(8.6)
SPIN_SAFETY_RADIUS     = 0.35

PRESPIN_MAX_RETRY      = 3
PRESPIN_RETRY_WAIT_SEC = 3.0

NAV_WATCHDOG_PERIOD_SEC    = 0.5
NAV_WATCHDOG_LOOKAHEAD     = 1.0
NAV_WATCHDOG_YAW_THRESHOLD = math.radians(70.0)
NAV_WATCHDOG_COOLDOWN_SEC  = 4.0

HOME_INSERT_SAFETY_DIST = 0.10

HOME_KP_Y = 0.6
HOME_KD_Y = 0.3
HOME_INSERT_V_MIN = 0.025

# ============================================================
# 상태 매핑 및 페이즈 상수
# ============================================================
_FMS_STATE_MAP = {
    "DRIVING":          "DRIVING",
    "DRIVING_TO_ENTRY": "DRIVING",
    "PRESPIN":          "DRIVING",
    "DIRECT_DOCKING":   "DRIVING",
    "UNDOCKING":        "DRIVING",
    "RETURNING_HOME":   "DRIVING",
    "ARRIVED":          "ARRIVED",
    "ALIGNMENT_DONE":   "ALIGNMENT_DONE",
    "ERROR":            "ERROR",
    "IDLE":             "IDLE",
    "MANUAL":           "IDLE",
}

_AUTONOMOUS_STATES = frozenset({
    "DRIVING", "DRIVING_TO_ENTRY", "UNDOCKING", "PRESPIN",
    "DIRECT_DOCKING", "ARRIVED", "ALIGNMENT_DONE", "ERROR", "RETURNING_HOME",
})

PHASE_ENTRY_ALIGN = "PHASE_ENTRY_ALIGN"  # ★ 진입로 사전 정렬 페이즈 추가
PHASE_RACK_DRIVE  = "PHASE_RACK_DRIVE"
PHASE_RACK_ALIGN  = "PHASE_RACK_ALIGN"
PHASE_SCANNER_ALIGN = "PHASE_SCANNER_ALIGN"
PHASE_HOME_ALIGN  = "HOME_ALIGN"
PHASE_HOME_INSERT = "HOME_INSERT"


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0; q.y = 0.0; q.z = math.sin(yaw / 2.0); q.w = math.cos(yaw / 2.0)
    return q

def quat_to_yaw(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)

def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))

def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')

        cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        self.declare_parameter('dock_speed_max', DOCK_SPEED_MAX)
        self.declare_parameter('dock_speed_min', DOCK_SPEED_MIN)
        self.declare_parameter('dock_max_ang',   DOCK_MAX_ANG)
        self.declare_parameter('dock_min_ang',   DOCK_MIN_ANG)
        self.declare_parameter('dock_kp_x',   DOCK_KP_X)
        self.declare_parameter('dock_kd_x',   DOCK_KD_X)
        self.declare_parameter('dock_kp_y',   DOCK_KP_Y)
        self.declare_parameter('dock_ki_y',   DOCK_KI_Y)
        self.declare_parameter('dock_kd_y',   DOCK_KD_Y)
        self.declare_parameter('dock_kp_yaw', DOCK_KP_YAW)
        self.declare_parameter('dock_kd_yaw', DOCK_KD_YAW)
        self.declare_parameter('dock_tol_x',        DOCK_TOL_X)
        self.declare_parameter('dock_tol_yaw',      DOCK_TOL_YAW)
        self.declare_parameter('dock_tol_x_keep',   DOCK_TOL_X_KEEP)
        self.declare_parameter('dock_tol_yaw_keep', DOCK_TOL_YAW_KEEP)
        self.declare_parameter('dock_tol_cte_drive', DOCK_TOL_CTE_DRIVE)
        self.declare_parameter('dock_safety_dist',        DOCK_SAFETY_DIST)
        self.declare_parameter('dock_safety_timeout_sec', DOCK_SAFETY_TIMEOUT_SEC)
        self.declare_parameter('undock_speed_fixed', UNDOCK_SPEED_FIXED)
        self.declare_parameter('undock_tol_y',     UNDOCK_TOL_Y)
        self.declare_parameter('undock_tol_yaw',   UNDOCK_TOL_YAW)
        self.declare_parameter('manual_cmd_deadband', 0.02)
        self.declare_parameter('spin_safety_radius', SPIN_SAFETY_RADIUS)
        self.declare_parameter('home_insert_safety_dist', HOME_INSERT_SAFETY_DIST)
        self.declare_parameter('home_kp_y', HOME_KP_Y)
        self.declare_parameter('home_kd_y', HOME_KD_Y)
        self.declare_parameter('home_insert_v_min', HOME_INSERT_V_MIN)

        self.p = self._load_params()

        self.state          = "IDLE"
        self.max_speed      = 1.0
        self.emergency      = False

        self.current_goal_h = None
        self._goal_epoch    = 0

        self._docking_timer    = None
        self._undocking_timer  = None
        self._prespin_timer    = None
        self._pause_timer      = None
        self._dock_done_start  = None

        self._dock_phase       = None
        self._dock_start_time  = None
        self._blind_push_start = None

        self._smooth_v_lin = 0.0
        self._smooth_v_ang = 0.0

        self._dock_last_x    = None
        self._dock_last_cte  = None
        self._dock_last_dyaw = None
        self._dock_last_time = None
        self._dock_integral_cte = 0.0

        self._home_last_y_err = None

        self._cached_path           = None
        self._allow_prespin         = True
        self._entry_switched        = False

        self._nav_watchdog_timer     = None
        self._last_correction_time   = None
        self._intentional_nav_cancel = False

        self._pending_goal     = None
        self._target_rack_goal = None
        self._need_alignment   = False

        self._main_intent = None
        self._current_rack_id = None

        self._prespin_target_yaw   = 0.0
        self._prespin_next_goal    = None
        self._prespin_safety_start = None
        self._prespin_retry_count  = 0
        self._prespin_wait_timer   = None

        self._prespin_last_dyaw    = None
        self._prespin_last_time    = None

        self._front_dist       = 999.0
        self._rear_dist        = 999.0
        self._min_dist         = 999.0
        self._min_angle        = 0.0
        self._safety_warned    = False
        self._dock_safety_start = None
        self._undock_log_last_time = None

        self._scanner_case = 0
        self._pulse_start_time = None

        self.state_pub   = self.create_publisher(String, '/robot/drive_state', 10)
        self.cmd_vel_pub = self.create_publisher(Twist,  '/cmd_vel',            10)

        self.create_subscription(String,      '/robot/task_info',      self.task_info_cb,   10, callback_group=cb)
        self.create_subscription(PoseStamped, '/smart_goal',           self.smart_goal_cb,  10, callback_group=cb)
        self.create_subscription(Twist,       '/robot/cmd_vel',        self.cmd_vel_cb,     10, callback_group=cb)
        self.create_subscription(Bool,        '/robot/emergency_stop', self.emergency_cb,   10, callback_group=cb)
        self.create_subscription(Bool,        '/robot/force_home',     self.force_home_cb,  10, callback_group=cb)
        self.create_subscription(Float32,     '/robot/max_speed',      self.max_speed_cb,   10, callback_group=cb)
        self.create_subscription(LaserScan,   '/scan',                 self.scan_cb, qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(String, '/scanner/alignment_case', self.scanner_case_cb, 10, callback_group=cb)
        self.create_subscription(Path, '/plan', self.plan_cb, 10, callback_group=cb)

        self.nav_client  = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=cb)

        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0, self._heartbeat)

        self._publish_state("IDLE")
        self.get_logger().info("drive_node v34 (Entry Pre-Align Yaw before PID) ready.")

    def _load_params(self):
        from types import SimpleNamespace
        g = lambda name: self.get_parameter(name).get_parameter_value().double_value
        return SimpleNamespace(
            dock_speed_max=g('dock_speed_max'), dock_speed_min=g('dock_speed_min'),
            dock_max_ang=g('dock_max_ang'), dock_min_ang=g('dock_min_ang'),
            dock_kp_x=g('dock_kp_x'), dock_kd_x=g('dock_kd_x'),
            dock_kp_y=g('dock_kp_y'), dock_ki_y=g('dock_ki_y'), dock_kd_y=g('dock_kd_y'),
            dock_kp_yaw=g('dock_kp_yaw'), dock_kd_yaw=g('dock_kd_yaw'),
            dock_tol_x=g('dock_tol_x'), dock_tol_yaw=g('dock_tol_yaw'),
            dock_tol_x_keep=g('dock_tol_x_keep'), dock_tol_yaw_keep=g('dock_tol_yaw_keep'),
            dock_tol_cte_drive=g('dock_tol_cte_drive'),
            dock_safety_dist=g('dock_safety_dist'), dock_safety_timeout_sec=g('dock_safety_timeout_sec'),
            undock_speed_fixed=g('undock_speed_fixed'),
            undock_tol_y=g('undock_tol_y'), undock_tol_yaw=g('undock_tol_yaw'),
            manual_cmd_deadband=g('manual_cmd_deadband'),
            spin_safety_radius=g('spin_safety_radius'),
            home_insert_safety_dist=g('home_insert_safety_dist'),
            home_kp_y=g('home_kp_y'), home_kd_y=g('home_kd_y'),
            home_insert_v_min=g('home_insert_v_min'),
        )

    def plan_cb(self, msg: Path):
        if self.state not in ("DRIVING", "DRIVING_TO_ENTRY", "RETURNING_HOME"):
            return
        self._cached_path = msg
        self._nav_watchdog_tick()

    def scanner_case_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            new_case = data.get("case", 0)

            self._last_scanner_msg_time = self.get_clock().now()
            
            if getattr(self, '_last_logged_case', None) != new_case:
                self.get_logger().info(f"📡 스캐너 미세 정렬 케이스 수신: {new_case}")
                self._last_logged_case = new_case
                
            self._scanner_case = new_case
        except Exception as e:
            self.get_logger().warn(f"스캐너 케이스 파싱 실패: {e}")

    def _get_fms_state(self, internal_state: str) -> str:
        return _FMS_STATE_MAP.get(internal_state, "IDLE")

    def _publish_state(self, s: str):
        with self._lock:
            self.state = s
        fms_state = self._get_fms_state(s)
        msg = String()
        msg.data = fms_state
        self.state_pub.publish(msg)
        self.get_logger().info(f"[STATE] 내부: {s} → FMS: {fms_state}")

    def _heartbeat(self):
        fms_state = self._get_fms_state(self.state)
        msg = String()
        msg.data = fms_state
        self.state_pub.publish(msg)

    def _is_autonomous(self) -> bool:
        return self.state in _AUTONOMOUS_STATES

    def _stop_motors(self):
        self.cmd_vel_pub.publish(Twist())

    def _cancel_nav(self):
        self._goal_epoch += 1

        for attr in ('_docking_timer', '_undocking_timer', '_prespin_timer', '_pause_timer', '_prespin_wait_timer', '_nav_watchdog_timer'):
            t = getattr(self, attr, None)
            if t is not None:
                t.cancel()
                setattr(self, attr, None)

        self._dock_done_start = None
        self._dock_phase = None
        self._prespin_safety_start = None
        self._prespin_retry_count = 0
        self._undock_log_last_time = None
        self._prespin_last_dyaw = None
        self._prespin_last_time = None
        self._entry_switched = False
        self._dock_integral_cte = 0.0
        self._blind_push_start = None
        self._home_last_y_err = None

        self._scanner_case = 0
        self._pulse_start_time = None

        self._last_correction_time = None
        self._intentional_nav_cancel = False

        with self._lock:
            h = self.current_goal_h
            self.current_goal_h = None
        if h is not None:
            try:
                h.cancel_goal_async()
            except Exception:
                pass

        with self._lock:
            self._pending_goal     = None
            self._target_rack_goal = None
        self._need_alignment   = False
        self._cached_path      = None
        self._dock_safety_start = None
        self._main_intent = None

    def _get_current_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time(), Duration(seconds=1.0))
            return t.transform.translation, t.transform.rotation
        except Exception:
            return None, None

    def scan_cb(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        n = len(ranges)
        if n == 0: return

        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
        valid = (ranges >= 0.05) & np.isfinite(ranges)

        front_mask = valid & (np.abs(angles) < 0.26)
        rear_mask  = valid & (np.abs(np.abs(angles) - math.pi) < 0.26)

        self._front_dist = float(ranges[front_mask].min()) if front_mask.any() else 999.0
        self._rear_dist  = float(ranges[rear_mask].min())  if rear_mask.any() else 999.0

        if valid.any():
            valid_ranges = ranges[valid]
            valid_angles = angles[valid]
            min_idx = int(np.argmin(valid_ranges))
            self._min_dist  = float(valid_ranges[min_idx])
            self._min_angle = float(valid_angles[min_idx])
        else:
            self._min_dist = 999.0
            self._min_angle = 0.0

    def task_info_cb(self, msg: String):
        try:
            data    = json.loads(msg.data)
            rack_id = data['rack_id']['cam1']
        except Exception:
            self._publish_state("ERROR")
            return

        if rack_id not in RACK_X or rack_id not in RACK_YAW_DEG:
            self._publish_state("ERROR")
            return

        self._cancel_nav()
        rx = RACK_X[rack_id]
        self._current_rack_id = rack_id

        pos, ori = self._get_current_pose()
        if pos is None:
            self._publish_state("ERROR")
            return

        cur_x, cur_y, cur_yaw = pos.x, pos.y, quat_to_yaw(ori)

        is_at_home = (
            cur_y > 0.10
            and abs(cur_x - HOME_DOCK_X) < 0.30
            and abs(normalize_angle(cur_yaw - HOME_YAW)) < math.radians(30.0)
        )
        rack_num = int(rack_id.replace("Rack", ""))

        is_in_aisle = abs(cur_y - ENTRY_Y) < 0.40 and (ENTRY_LEFT[0] - 0.30) < cur_x < (ENTRY_RIGHT[0] + 0.30)

        if is_in_aisle:
            base_yaw = 0.0
            self.get_logger().info(f"📍 통로 내부. 랙 {rack_num} 앞으로 이동(1단계) 후 독립 정렬(2단계)을 수행합니다.")
            self._main_intent = "DIRECT_DOCKING"
            self._publish_state("DIRECT_DOCKING")
            self._start_direct_docking(rx, ENTRY_Y, base_yaw, phase=PHASE_RACK_DRIVE)
            return

        dist_to_left  = abs(cur_x - ENTRY_LEFT[0])
        dist_to_right = abs(cur_x - ENTRY_RIGHT[0])

        if is_at_home and 1 <= rack_num <= 6:
            ex, ey, eyaw = ENTRY_LEFT
        elif dist_to_left <= dist_to_right:
            ex, ey, eyaw = ENTRY_LEFT
        else:
            ex, ey, eyaw = ENTRY_RIGHT

        with self._lock:
            self._target_rack_goal = (rx, ey, eyaw)
            self._pending_goal     = (ex, ey, eyaw)
        self._need_alignment = True

        self._main_intent = "DRIVING_TO_ENTRY"
        self._publish_state("DRIVING_TO_ENTRY")

        if is_at_home:
            self.get_logger().info("🏠 홈 감지 → 시원한 후진 출차 시작.")
            self._start_undocking()
        else:
            self._allow_prespin = True
            self._request_path(ex, ey, eyaw)

    def smart_goal_cb(self, msg: PoseStamped):
        self._cancel_nav()
        x, y, yaw = msg.pose.position.x, msg.pose.position.y, quat_to_yaw(msg.pose.orientation)
        self._main_intent = "DRIVING"
        self._publish_state("DRIVING")
        with self._lock:
            self._pending_goal = (x, y, yaw)
        self._need_alignment = False
        self._allow_prespin = True
        self._request_path(x, y, yaw)

    def force_home_cb(self, msg: Bool):
        if not msg.data: return
        self._cancel_nav()

        ex, ey, eyaw = HOME_DOCK_X, HOME_PRE_Y, HOME_YAW
        self._main_intent = "RETURNING_HOME"
        self._publish_state("RETURNING_HOME")
        with self._lock:
            self._pending_goal = (ex, ey, eyaw)
        self._need_alignment = False
        self._allow_prespin = True
        self.get_logger().info("🏠 홈 복귀 → 1단계: 대기 지점 주행 개시.")
        self._request_path(ex, ey, eyaw)

    def _request_path(self, x: float, y: float, yaw: float):
        if not self.path_client.wait_for_server(timeout_sec=2.0):
            self._send_nav_goal(x, y, yaw)
            return

        pos, ori = self._get_current_pose()
        if pos is None:
            self._send_nav_goal(x, y, yaw)
            return

        start = PoseStamped()
        start.header.frame_id = 'map'
        start.pose.position.x = pos.x
        start.pose.position.y = pos.y
        start.pose.orientation = ori

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y
        goal_pose.pose.orientation = yaw_to_quat(yaw)

        path_goal = ComputePathToPose.Goal(start=start, goal=goal_pose, use_start=True, planner_id='GridBased')

        epoch = self._goal_epoch
        send_future = self.path_client.send_goal_async(path_goal)
        send_future.add_done_callback(lambda fut: self._path_response_cb(fut, epoch))

    def _path_response_cb(self, future, epoch):
        if epoch != self._goal_epoch: return
        try:
            handle = future.result()
            if not handle.accepted:
                with self._lock: pg = self._pending_goal
                if pg is not None: self._send_nav_goal(*pg)
                return
            result_future = handle.get_result_async()
            result_future.add_done_callback(lambda fut: self._path_result_cb(fut, epoch))
        except Exception:
            pass

    def _path_result_cb(self, future, epoch):
        if epoch != self._goal_epoch: return
        with self._lock: pg = self._pending_goal
        if pg is None: return
        x, y, yaw = pg

        try: path = future.result().result.path
        except Exception:
            self._send_nav_goal(x, y, yaw)
            return

        pos, ori = self._get_current_pose()
        if pos is None or len(path.poses) < 2:
            self._send_nav_goal(x, y, yaw)
            return

        is_targeting_entry = (x == ENTRY_LEFT[0] or x == ENTRY_RIGHT[0])

        if self._main_intent == "DRIVING_TO_ENTRY" and not self._entry_switched and is_targeting_entry:
            path_len = 0.0
            for i in range(1, len(path.poses)):
                p1 = path.poses[i-1].pose.position
                p2 = path.poses[i].pose.position
                path_len += math.hypot(p2.x - p1.x, p2.y - p1.y)

            direct_dist = math.hypot(x - pos.x, y - pos.y)

            if path_len > direct_dist + 2.0:
                self.get_logger().warn(f"🚧 장애물 우회 감지! 반대편 진입로로 스위칭합니다.")
                self._entry_switched = True

                if x == ENTRY_LEFT[0]:
                    new_ex, new_ey, new_eyaw = ENTRY_RIGHT
                else:
                    new_ex, new_ey, new_eyaw = ENTRY_LEFT

                with self._lock:
                    self._pending_goal = (new_ex, new_ey, new_eyaw)
                    if self._target_rack_goal:
                        tr = self._target_rack_goal
                        self._target_rack_goal = (tr[0], tr[1], new_eyaw)

                self._request_path(new_ex, new_ey, new_eyaw)
                return

        self._cached_path = path
        cur_yaw = quat_to_yaw(ori)

        target_pose = path.poses[-1]
        for p in path.poses:
            if math.hypot(p.pose.position.x - pos.x, p.pose.position.y - pos.y) > PRESPIN_LOOKAHEAD_DIST:
                target_pose = p
                break

        target_yaw = math.atan2(target_pose.pose.position.y - pos.y, target_pose.pose.position.x - pos.x)
        diff = normalize_angle(target_yaw - cur_yaw)

        if abs(diff) > PRESPIN_YAW_THRESHOLD and self._allow_prespin:
            self.get_logger().info(f"🔄 다이렉트 스핀 시작 (목표: {math.degrees(target_yaw):.1f}°)")
            self._start_internal_prespin(target_yaw, x, y, yaw)
        else:
            self._send_nav_goal(x, y, yaw)

    def _start_internal_prespin(self, target_yaw, nx, ny, nyaw):
        self._publish_state("PRESPIN")
        self._prespin_target_yaw = target_yaw
        self._prespin_next_goal  = (nx, ny, nyaw)
        self._prespin_safety_start = None
        self._prespin_retry_count = 0
        self._prespin_last_dyaw = None
        self._prespin_last_time = None

        self._prespin_timer = self.create_timer(0.05, self._internal_prespin_tick)

    def _internal_prespin_tick(self):
        if self.state != "PRESPIN": return

        now = self.get_clock().now()

        if self._min_dist < self.p.spin_safety_radius:
            self._stop_motors()
            if self._prespin_safety_start is None:
                self._prespin_safety_start = now
            else:
                stuck = (now - self._prespin_safety_start).nanoseconds * 1e-9
                if stuck > PRESPIN_RETRY_WAIT_SEC:
                    self._handle_prespin_stuck()
            return

        if self._prespin_safety_start is not None:
            self._prespin_safety_start = None

        pos, ori = self._get_current_pose()
        if pos is None: return
        cur_yaw = quat_to_yaw(ori)
        dyaw = normalize_angle(self._prespin_target_yaw - cur_yaw)

        if abs(dyaw) < math.radians(3.0):
            self._stop_motors()
            if self._prespin_timer is not None:
                self._prespin_timer.cancel()
                self._prespin_timer = None
                self.get_logger().info("✅ 스핀 완료. 모멘텀 안정화 대기(0.8초)...")
                self._pause_timer = self.create_timer(0.8, self._on_prespin_pause_done)
            return

        dt = 0.05
        if self._prespin_last_time is not None:
            dt = (now - self._prespin_last_time).nanoseconds * 1e-9
        self._prespin_last_time = now

        dyaw_dt = 0.0
        if self._prespin_last_dyaw is not None and dt > 0:
            dyaw_dt = normalize_angle(dyaw - self._prespin_last_dyaw) / dt
        self._prespin_last_dyaw = dyaw

        v_ang_raw = dyaw * 1.5 + dyaw_dt * 0.3

        if v_ang_raw > 0:
            v_ang = clamp(v_ang_raw, 0.05, 0.6)
        elif v_ang_raw < 0:
            v_ang = clamp(v_ang_raw, -0.6, -0.05)
        else:
            v_ang = 0.0

        twist = Twist()
        twist.angular.z = v_ang
        self.cmd_vel_pub.publish(twist)

    def _on_prespin_pause_done(self):
        if self._pause_timer is not None:
            self._pause_timer.cancel()
            self._pause_timer = None

        self._allow_prespin = False

        if self._main_intent:
            self._publish_state(self._main_intent)
        self._request_path(*self._prespin_next_goal)

    def _handle_prespin_stuck(self):
        if self._prespin_timer is not None:
            self._prespin_timer.cancel()
            self._prespin_timer = None
        self._stop_motors()
        self._prespin_safety_start = None

        self._prespin_retry_count += 1
        if self._prespin_retry_count >= PRESPIN_MAX_RETRY:
            self._publish_state("ERROR")
            return

        self._prespin_wait_timer = self.create_timer(PRESPIN_RETRY_WAIT_SEC, self._prespin_wait_done)

    def _prespin_wait_done(self):
        if self._prespin_wait_timer is not None:
            self._prespin_wait_timer.cancel()
            self._prespin_wait_timer = None

        if self.state != "PRESPIN": return
        self._prespin_safety_start = None
        self._prespin_timer = self.create_timer(0.05, self._internal_prespin_tick)

    # ============================================================
    # Nav2 진행 중 yaw 워치독
    # ============================================================
    def _start_nav_watchdog(self):
        if self._nav_watchdog_timer is not None:
            return
        self._nav_watchdog_timer = self.create_timer(
            NAV_WATCHDOG_PERIOD_SEC, self._nav_watchdog_tick
        )

    def _stop_nav_watchdog(self):
        if self._nav_watchdog_timer is not None:
            self._nav_watchdog_timer.cancel()
            self._nav_watchdog_timer = None

    def _nav_watchdog_tick(self):
        if self.state not in ("DRIVING", "DRIVING_TO_ENTRY", "RETURNING_HOME"):
            return
        if self._cached_path is None:
            return

        now = self.get_clock().now()

        if self._last_correction_time is not None:
            since = (now - self._last_correction_time).nanoseconds * 1e-9
            if since < NAV_WATCHDOG_COOLDOWN_SEC:
                return

        pos, ori = self._get_current_pose()
        if pos is None:
            return
        cur_yaw = quat_to_yaw(ori)

        min_dist = float('inf')
        closest_idx = 0
        for i, p in enumerate(self._cached_path.poses):
            d = math.hypot(
                p.pose.position.x - pos.x,
                p.pose.position.y - pos.y,
            )
            if d < min_dist:
                min_dist = d
                closest_idx = i

        target_pose = None
        for i in range(closest_idx, len(self._cached_path.poses)):
            p = self._cached_path.poses[i]
            d = math.hypot(
                p.pose.position.x - pos.x,
                p.pose.position.y - pos.y,
            )
            if d > NAV_WATCHDOG_LOOKAHEAD:
                target_pose = p
                break

        if target_pose is None:
            return

        target_yaw = math.atan2(
            target_pose.pose.position.y - pos.y,
            target_pose.pose.position.x - pos.x,
        )
        diff = normalize_angle(target_yaw - cur_yaw)

        if abs(diff) <= NAV_WATCHDOG_YAW_THRESHOLD:
            return

        self.get_logger().warn(
            f"🔄 워치독: Nav2 진행 중 yaw {math.degrees(diff):+.0f}° 어긋남 "
            f"→ Nav2 취소 후 내부 prespin으로 보강"
        )
        self._last_correction_time = now
        self._cached_path = None

        self._intentional_nav_cancel = True
        with self._lock:
            h = self.current_goal_h
            self.current_goal_h = None
        if h is not None:
            try:
                h.cancel_goal_async()
            except Exception as e:
                self.get_logger().warn(f"워치독 cancel 실패: {e}")

        self._stop_nav_watchdog()

        with self._lock:
            pg = self._pending_goal
        if pg is None:
            self.get_logger().warn("워치독: pending_goal 없음 — prespin 생략")
            return
        nx, ny, nyaw = pg
        self._start_internal_prespin(target_yaw, nx, ny, nyaw)

    def _send_nav_goal(self, x: float, y: float, yaw: float):
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self._publish_state("ERROR")
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation = yaw_to_quat(yaw)

        epoch = self._goal_epoch
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(lambda fut: self._goal_response_cb(fut, epoch))

    def _goal_response_cb(self, future, epoch):
        if epoch != self._goal_epoch: return
        try:
            handle = future.result()
            if not handle.accepted: return
            with self._lock: self.current_goal_h = handle
            self._start_nav_watchdog()
            result_future = handle.get_result_async()
            result_future.add_done_callback(lambda fut: self._goal_result_cb(fut, epoch))
        except Exception:
            pass

    def _goal_result_cb(self, future, epoch):
        if epoch != self._goal_epoch: return
        with self._lock: self.current_goal_h = None
        self._stop_nav_watchdog()

        try: status = future.result().status
        except Exception: status = -1

        if status == GoalStatus.STATUS_CANCELED and self._intentional_nav_cancel:
            self._intentional_nav_cancel = False
            self.get_logger().info("Nav2 goal 워치독 취소 확인 — prespin으로 인계 중.")
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            intent = self._main_intent
            if intent == "DRIVING_TO_ENTRY":
                with self._lock: tr = self._target_rack_goal
                if tr:
                    # ★ 변경됨: 랙 진입 전, 제자리에서 방향(Yaw) 정렬을 우선 수행하도록 PHASE_ENTRY_ALIGN 지시
                    self.get_logger().info("목표 진입로 도달. 랙 진입 전 제자리에서 방향(Yaw) 정렬을 시작합니다.")
                    self._start_direct_docking(tr[0], tr[1], tr[2], phase=PHASE_ENTRY_ALIGN)
                else:
                    self._publish_state("ERROR")

            elif intent == "RETURNING_HOME":
                self.get_logger().info("대기 지점 도달. 제자리 각도(Yaw) 정렬부터 시작합니다.")
                self._start_direct_docking(HOME_DOCK_X, HOME_PRE_Y, HOME_YAW, phase=PHASE_HOME_ALIGN)

            else:
                self._publish_state("ARRIVED" if self._need_alignment else "IDLE")
            return

        self._publish_state("ERROR")

    def _start_undocking(self):
        self._publish_state("UNDOCKING")
        self._safety_warned = False
        self._dock_safety_start = None
        self._undocking_timer = self.create_timer(0.05, self._undocking_tick)

    def _undocking_tick(self):
        if self.state != "UNDOCKING": return

        pos, ori = self._get_current_pose()
        if pos is None:
            self._stop_motors()
            return

        cx, cy = pos.x, pos.y
        cyaw = quat_to_yaw(ori)

        dyaw = normalize_angle(HOME_YAW - cyaw)

        y_arrived   = abs(cy - HOME_PRE_Y) < self.p.undock_tol_y
        yaw_arrived = abs(dyaw)            < self.p.undock_tol_yaw

        if y_arrived and yaw_arrived:
            self._stop_motors()
            if self._undocking_timer is not None:
                self._undocking_timer.cancel()
                self._undocking_timer = None
                self._undock_log_last_time = None
                self.get_logger().info(f"✅ 시원한 후진 출차 완료. Nav2 주행 시작.")
                if self._main_intent:
                    self._publish_state(self._main_intent)
                with self._lock: pg = self._pending_goal
                if pg: self._request_path(*pg)
            return

        if cy > HOME_PRE_Y:
            v_lin = -self.p.undock_speed_fixed
        else:
            v_lin = 0.0

        v_ang = (dyaw * self.p.dock_kp_yaw)
        v_ang = clamp(v_ang, -self.p.dock_max_ang, self.p.dock_max_ang)

        twist = Twist()
        twist.linear.x = v_lin
        twist.angular.z = v_ang
        self.cmd_vel_pub.publish(twist)

    def _start_direct_docking(self, gx: float, gy: float, gyaw: float, phase=PHASE_RACK_DRIVE):
        self._publish_state("DIRECT_DOCKING")
        self._dock_phase = phase
        with self._lock:
            self._pending_goal = (gx, gy, gyaw)

        self._dock_start_time = self.get_clock().now()
        self._blind_push_start = None

        self._smooth_v_lin = 0.0
        self._smooth_v_ang = 0.0

        self._safety_warned = False
        self._dock_safety_start = None
        self._dock_done_start = None
        self._dock_last_x, self._dock_last_cte, self._dock_last_dyaw, self._dock_last_time = None, None, None, None
        self._dock_integral_cte = 0.0
        self._home_last_y_err = None
        
        self._scanner_case = 0
        self._pulse_start_time = None

        self._last_scanner_msg_time = None
        self._scanner_timeout_warned = False

        self._docking_timer = self.create_timer(0.05, self._direct_docking_tick)

    def _direct_docking_tick(self):
        if self.state not in ("DIRECT_DOCKING", "ARRIVED"): return
        now = self.get_clock().now()

        if self._dock_phase == "HOME_BLIND_PUSH":
            if (now - self._blind_push_start).nanoseconds * 1e-9 >= 1.0:
                self._stop_motors()
                if self._docking_timer is not None:
                    self._docking_timer.cancel()
                    self._docking_timer = None
                self._dock_phase = None
                self._publish_state("IDLE")
                self.get_logger().info("🎉 충전기 블라인드 도킹(1초 직진) 완료!")
                return
            else:
                twist = Twist()
                twist.linear.x = 0.04
                twist.angular.z = 0.0
                self.cmd_vel_pub.publish(twist)
                return

        if (now - self._dock_start_time).nanoseconds * 1e-9 < 0.8:
            self.cmd_vel_pub.publish(Twist())
            self._dock_last_time = now
            return

        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time(), Duration(seconds=0.1))
            cx, cy, cyaw = t.transform.translation.x, t.transform.translation.y, quat_to_yaw(t.transform.rotation)
        except Exception:
            self._stop_motors()
            return

        with self._lock: pg = self._pending_goal
        if pg is None: return

        gx, gy, gyaw = pg

        if self._dock_phase == PHASE_HOME_INSERT:
            dt = 0.05
            if self._dock_last_time is not None:
                dt = (now - self._dock_last_time).nanoseconds * 1e-9
            self._dock_last_time = now

            if self._front_dist < self.p.home_insert_safety_dist:
                self._stop_motors()
                if self._dock_safety_start is None: self._dock_safety_start = now
                if not self._safety_warned:
                    self.get_logger().warn(f"🚨 홈 진입 중 장애물 감지. 대기 중...")
                    self._safety_warned = True
                if (now - self._dock_safety_start).nanoseconds * 1e-9 > self.p.dock_safety_timeout_sec:
                    if self._docking_timer is not None:
                        self._docking_timer.cancel()
                        self._docking_timer = None
                    self._publish_state("ERROR")
                return

            if self._safety_warned:
                self.get_logger().info("장애물 해소. 재개.")
                self._safety_warned = False
            self._dock_safety_start = None

            y_err = HOME_DOCK_Y - cy

            if y_err <= 0.0:
                self.get_logger().info("✅ Y 도달. 3단계: 1초간 블라인드 직진 푸시 시작!")
                self._dock_phase = "HOME_BLIND_PUSH"
                self._blind_push_start = now
                return

            dy_err_dt = 0.0
            if self._home_last_y_err is not None and dt > 0:
                dy_err_dt = (y_err - self._home_last_y_err) / dt
            self._home_last_y_err = y_err

            target_v_lin = self.p.home_kp_y * y_err - self.p.home_kd_y * dy_err_dt
            target_v_lin = clamp(target_v_lin, self.p.home_insert_v_min, self.p.dock_speed_max)
            target_v_ang = 0.0  

            max_dv, max_dw = 0.005, 0.02
            if target_v_lin > self._smooth_v_lin + max_dv: self._smooth_v_lin += max_dv
            elif target_v_lin < self._smooth_v_lin - max_dv: self._smooth_v_lin -= max_dv
            else: self._smooth_v_lin = target_v_lin

            if target_v_ang > self._smooth_v_ang + max_dw: self._smooth_v_ang += max_dw
            elif target_v_ang < self._smooth_v_ang - max_dw: self._smooth_v_ang -= max_dw
            else: self._smooth_v_ang = target_v_ang

            twist = Twist()
            twist.linear.x  = self._smooth_v_lin
            twist.angular.z = self._smooth_v_ang
            self.cmd_vel_pub.publish(twist)
            return

        elif self._dock_phase == PHASE_SCANNER_ALIGN:
            if self._last_scanner_msg_time is not None:
                elapsed_since_last_msg = (now - self._last_scanner_msg_time).nanoseconds * 1e-9
                if elapsed_since_last_msg > 0.3:
                    self._stop_motors()
                    if not self._scanner_timeout_warned:
                        self.get_logger().warn("⚠️ 스캐너 데이터 수신 끊김 (0.3초 초과). 제자리 대기 중...")
                        self._scanner_timeout_warned = True
                    return 
                else:
                    self._scanner_timeout_warned = False 

            if self._scanner_case == 5:
                self._stop_motors()
                if self._docking_timer is not None:
                    self._docking_timer.cancel()
                    self._docking_timer = None
                with self._lock: self._pending_goal = None
                self.get_logger().info("🎉 스캐너 기반 최종 미세 정렬 완료 (ALIGNMENT_DONE).")
                self._publish_state("ALIGNMENT_DONE")
                return

            effective_safety = self.p.dock_safety_dist
            safety_dist = self._rear_dist if self._scanner_case == 4 else self._front_dist
            
            if safety_dist < effective_safety:
                self._stop_motors()
                return

            pulse_period = 0.5
            move_duration = 0.2

            if self._pulse_start_time is None:
                self._pulse_start_time = now

            elapsed_pulse = (now - self._pulse_start_time).nanoseconds * 1e-9

            if elapsed_pulse > pulse_period:
                self._pulse_start_time = now
                elapsed_pulse = 0.0

            target_v_lin, target_v_ang = 0.0, 0.0

            if elapsed_pulse < move_duration:
                if self._scanner_case == 1:   
                    target_v_ang = -0.1
                elif self._scanner_case == 2: 
                    target_v_ang = 0.1
                elif self._scanner_case == 3: 
                    target_v_lin = 0.02
                elif self._scanner_case == 4: 
                    target_v_lin = -0.02
            
            self._smooth_v_lin = target_v_lin
            self._smooth_v_ang = target_v_ang

            twist = Twist()
            twist.linear.x = self._smooth_v_lin
            twist.angular.z = self._smooth_v_ang
            self.cmd_vel_pub.publish(twist)
            return

        effective_gy = gy
        if abs(gy - ENTRY_Y) < 0.01:
            local_x_rough = math.cos(cyaw) * (gx - cx) + math.sin(cyaw) * (gy - cy)
            if local_x_rough < 0:
                effective_gy = -3.30

        dx = gx - cx
        dy = effective_gy - cy

        local_x = math.cos(cyaw) * dx + math.sin(cyaw) * dy
        cte = math.sin(gyaw) * dx - math.cos(gyaw) * dy
        dyaw = normalize_angle(gyaw - cyaw)

        dt = 0.05
        if self._dock_last_time is not None:
            dt = (now - self._dock_last_time).nanoseconds * 1e-9
        self._dock_last_time = now

        dx_dt, dcte_dt, dyaw_dt = 0.0, 0.0, 0.0
        if self._dock_last_x is not None and dt > 0:
            dx_dt   = (local_x - self._dock_last_x) / dt
            dcte_dt = (cte     - self._dock_last_cte) / dt
            dyaw_dt = normalize_angle(dyaw - self._dock_last_dyaw) / dt

        self._dock_last_x, self._dock_last_cte, self._dock_last_dyaw = local_x, cte, dyaw

        is_reversing = local_x < 0
        safety_dist = self._rear_dist if is_reversing else self._front_dist
        effective_safety = self.p.dock_safety_dist

        if safety_dist < effective_safety:
            self._stop_motors()
            if self._dock_safety_start is None: self._dock_safety_start = now
            if not self._safety_warned:
                self.get_logger().warn(f"🚨 장애물 감지. 대기 중...")
                self._safety_warned = True
            if (now - self._dock_safety_start).nanoseconds * 1e-9 > self.p.dock_safety_timeout_sec:
                if self._docking_timer is not None:
                    self._docking_timer.cancel()
                    self._docking_timer = None
                self._publish_state("ERROR")
            return

        if self._safety_warned:
            self.get_logger().info("장애물 해소. 재개.")
            self._safety_warned = False
        self._dock_safety_start = None

        is_arrived = False

        # ★ 추가됨: 진입로 도착 직후 Yaw 제자리 정렬 페이즈
        if self._dock_phase == PHASE_ENTRY_ALIGN:
            # 대략 3도 이내로 진입로 방향(0.0)과 맞춤
            is_arrived = abs(dyaw) < math.radians(3.0)
            if is_arrived:
                if self._dock_done_start is None:
                    self._dock_done_start = now
                elif (now - self._dock_done_start).nanoseconds * 1e-9 >= 0.5:
                    self._dock_done_start = None
                    self.get_logger().info("✅ 진입로 방향 정렬 완료. 랙을 향해 직진/후진(1단계) 시작.")
                    self._dock_phase = PHASE_RACK_DRIVE
                    self._smooth_v_lin = 0.0
                    self._smooth_v_ang = 0.0
                    return
            else:
                self._dock_done_start = None

        elif self._dock_phase == PHASE_HOME_ALIGN:
            is_arrived = abs(dyaw) < self.p.dock_tol_yaw
            if is_arrived:
                if self._dock_done_start is None:
                    self._dock_done_start = now
                elif (now - self._dock_done_start).nanoseconds * 1e-9 >= 0.5:
                    self._dock_done_start = None
                    self.get_logger().info("✅ 제자리 정렬 완료. 2단계: Y-only PD 진입 시작.")
                    self._dock_phase = PHASE_HOME_INSERT
                    self._home_last_y_err = None  
                    self._smooth_v_lin = 0.0
                    self._smooth_v_ang = 0.0
                    with self._lock:
                        self._pending_goal = (HOME_DOCK_X, HOME_DOCK_Y, HOME_YAW)
                    return
            else:
                self._dock_done_start = None

        elif self._dock_phase == PHASE_RACK_DRIVE:
            x_ok   = abs(local_x) < self.p.dock_tol_x
            cte_ok = abs(cte)     < self.p.dock_tol_cte_drive

            if x_ok and cte_ok:
                self._stop_motors()
                self.get_logger().info(
                    f"✅ 1단계: 랙 앞 도달 (local_x={local_x*1000:.1f}mm, cte={cte*1000:.1f}mm). "
                    "2단계: 미세 각도 정렬 시작."
                )

                self._dock_phase = PHASE_RACK_ALIGN
                self._dock_integral_cte = 0.0

                is_left_approach = math.cos(cyaw) >= 0
                target_deg = (RACK_YAW_DEG[self._current_rack_id][0]
                              if is_left_approach
                              else RACK_YAW_DEG[self._current_rack_id][1])

                with self._lock:
                    self._pending_goal = (gx, gy, math.radians(target_deg))
                return

        elif self._dock_phase == PHASE_RACK_ALIGN:
            if self._dock_done_start is None:
                is_yaw_arrived = abs(dyaw) < self.p.dock_tol_yaw
            else:
                is_yaw_arrived = abs(dyaw) < self.p.dock_tol_yaw_keep

            if is_yaw_arrived:
                is_arrived = True
                self._stop_motors()
                if self._dock_done_start is None:
                    self._dock_done_start = now
                elif (now - self._dock_done_start).nanoseconds * 1e-9 >= 0.5:
                    self._dock_done_start = None
                    self.get_logger().info("✅ 2단계: 랙 기본 정렬 완료. ARRIVED 퍼블리시 및 스캐너 미세 정렬 시작.")
                    self._publish_state("ARRIVED") 
                    
                    self._dock_phase = PHASE_SCANNER_ALIGN
                    self._scanner_case = 0
                    self._pulse_start_time = None
                return
            else:
                self._dock_done_start = None

        target_v_lin = 0.0
        target_v_ang = 0.0

        if not is_arrived:
            base_v_lin = local_x * self.p.dock_kp_x + dx_dt * self.p.dock_kd_x
            direction = 1.0 if local_x >= 0 else -1.0

            # ★ 제자리 각도 회전만 수행하는 페이즈들에 PHASE_ENTRY_ALIGN 추가
            if self._dock_phase in (PHASE_HOME_ALIGN, PHASE_RACK_ALIGN, PHASE_ENTRY_ALIGN):
                target_v_lin = 0.0
                yaw_correction = dyaw * self.p.dock_kp_yaw + dyaw_dt * self.p.dock_kd_yaw
                target_v_ang = clamp(yaw_correction, -self.p.dock_max_ang, self.p.dock_max_ang)

            elif self._dock_phase == PHASE_RACK_DRIVE:
                if base_v_lin > 0:
                    target_v_lin = clamp(base_v_lin, self.p.dock_speed_min, self.p.dock_speed_max)
                elif base_v_lin < 0:
                    target_v_lin = clamp(base_v_lin, -self.p.dock_speed_max, -self.p.dock_speed_min)

                if self._dock_integral_cte is None: self._dock_integral_cte = 0.0
                self._dock_integral_cte += cte * dt
                self._dock_integral_cte = clamp(self._dock_integral_cte, -0.2, 0.2)

                y_correction = (-cte * self.p.dock_kp_y
                                - self._dock_integral_cte * self.p.dock_ki_y
                                - dcte_dt * self.p.dock_kd_y) * direction
                yaw_correction = dyaw * self.p.dock_kp_yaw + dyaw_dt * self.p.dock_kd_yaw

                v_ang_raw = yaw_correction + y_correction
                target_v_ang = clamp(v_ang_raw, -self.p.dock_max_ang, self.p.dock_max_ang)

        else:
            target_v_lin = 0.0
            v_target = dyaw * self.p.dock_kp_yaw + dyaw_dt * self.p.dock_kd_yaw

            if abs(dyaw) < self.p.dock_tol_yaw:
                target_v_ang = 0.0
            else:
                if v_target > 0: v_target = max(v_target, self.p.dock_min_ang)
                elif v_target < 0: v_target = min(v_target, -self.p.dock_min_ang)
                target_v_ang = clamp(v_target, -self.p.dock_max_ang, self.p.dock_max_ang)

        max_dv = 0.005
        max_dw = 0.02

        if target_v_lin > self._smooth_v_lin + max_dv: self._smooth_v_lin += max_dv
        elif target_v_lin < self._smooth_v_lin - max_dv: self._smooth_v_lin -= max_dv
        else: self._smooth_v_lin = target_v_lin

        if target_v_ang > self._smooth_v_ang + max_dw: self._smooth_v_ang += max_dw
        elif target_v_ang < self._smooth_v_ang - max_dw: self._smooth_v_ang -= max_dw
        else: self._smooth_v_ang = target_v_ang

        twist = Twist()
        twist.linear.x  = self._smooth_v_lin
        twist.angular.z = self._smooth_v_ang
        self.cmd_vel_pub.publish(twist)

    def cmd_vel_cb(self, msg: Twist):
        dz = self.p.manual_cmd_deadband
        is_zero = (abs(msg.linear.x) < dz and abs(msg.angular.z) < dz)
        if is_zero and self._is_autonomous(): return
        if not is_zero:
            self._cancel_nav()
            if self.state != "MANUAL": self._publish_state("MANUAL")
        out = Twist()
        out.linear.x, out.angular.z = msg.linear.x * self.max_speed, msg.angular.z * self.max_speed
        self.cmd_vel_pub.publish(out)
        if is_zero and self.state == "MANUAL": self._publish_state("IDLE")

    def emergency_cb(self, msg: Bool):
        if msg.data:
            self._cancel_nav()
            self._stop_motors()
            self._publish_state("IDLE")

    def max_speed_cb(self, msg: Float32):
        self.max_speed = clamp(float(msg.data), 0.0, 1.0)


def main():
    rclpy.init()
    node = DriveNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try: executor.spin()
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        try: rclpy.shutdown()
        except Exception: pass

if __name__ == '__main__':
    main()