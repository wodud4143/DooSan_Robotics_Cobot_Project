#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plate_balance_5point_calibrated_v3.py

Doosan M0609 + ROS 2 Humble + RG2 + 원형 플레이트
비전 없이 5점(+Y/-Y/+Z/-Z/Center) 센서 캘리브레이션을 이용하는
실시간 분석 GUI 및 폐루프 제어기.

핵심 원리
---------
1. RT external_tcp_force를 Base 좌표계 wrench로 수신한다.
2. actual_tcp_position을 이용해 wrench를 Tool 좌표계로 회전한다.
3. Tool +X가 플레이트 법선, Tool Y-Z가 플레이트 평면이라고 가정한다.
4. 중심, +Y, -Y, +Z, -Z에서 동일 물체를 고정해 5점 캘리브레이션한다.
5. external_tcp_force(6축)와 external_joint_torque(6축)를 합친 12채널을
   노이즈 표준편차로 정규화하고, 대칭 차분 민감도 행렬의 역행렬로 위치를 추정한다.

       G_y = (s_{+Y} - s_{-Y}) / (2d)
       G_z = (s_{+Z} - s_{-Z}) / (2d)
       [y,z]^T = (G^T G + lambda I)^-1 G^T (s-s_center)

6. -Mz/Fx, My/Fx 해석식은 진단값으로만 남기고 제어에는 사용하지 않는다.
7. 사람의 촉각 균형 원리를 다음 구조로 반영한다.
   - Alpha-Beta 상태 추정: 위치와 속도 동시 추정
   - 간헐 제어: 중심 deadband 안에서는 제어를 쉬게 함
   - 빠른 반사: 바깥 방향 속도가 커질 때 짧은 속도 보정 증폭
   - 능동 촉각: 선택적으로 아주 작은 micro-dither를 중첩
8. servol()은 사용자가 GUI에서 제어 시작을 누른 뒤에만 호출하며 반환 코드를 검사한다.

ROS 2 토픽
-----------
입력(자동 검색):
  /dsr01/rt_topic/external_tcp_force
  /dsr01/rt_topic/actual_tcp_position
  /dsr01/rt_topic/actual_tcp_velocity
  또는 namespace 없는 /rt_topic/... 경로

출력:
  /dsr01/plate_human_balance/features  std_msgs/Float64MultiArray
  /dsr01/plate_human_balance/status    std_msgs/String(JSON)

명령:
  /dsr01/plate_human_balance/command   std_msgs/String

문자열 명령 예:
  preflight
  capture_empty
  capture_center
  capture_plus_y
  capture_minus_y
  capture_plus_z
  capture_minus_z
  monitor_start
  monitor_pause
  control_start
  control_stop
  level
  estop

JSON 명령 예:
  {"cmd":"control_start", "params":{"kp_y":0.010,"kp_z":0.010}}

실행 전 조건
------------
- 활성 TCP는 플레이트 중심 표면이어야 한다.
- Tool +X는 플레이트 법선, Tool Y-Z는 플레이트 평면이어야 한다.
- Tool Weight/COG, Tool Shape, Mount를 실제 장착 상태와 일치시킨다.
- 캘리브레이션은 실제 사용할 동일 골프공을 작은 고정 지그/점착제로 고정해 수행한다.
- Center, +Y, -Y, +Z, -Z 측정이 모두 성공하기 전에는 제어가 시작되지 않는다.
- 공 낙하 방지 트레이와 물리 비상정지를 준비한다.

실행
----
source /opt/ros/humble/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
ros2 run rokey plate_balance_single_fixed

필요 패키지
-----------
sudo apt install python3-tk python3-matplotlib
"""

from __future__ import annotations

import csv
import importlib
import json
import math
import os
import queue
import threading
import time
import traceback
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np
import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, Float64MultiArray, String

try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError as exc:
    raise RuntimeError("Tkinter가 없습니다: sudo apt install python3-tk") from exc

try:
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Circle
    from matplotlib import font_manager, rcParams
except ImportError as exc:
    raise RuntimeError(
        "matplotlib이 없습니다: sudo apt install python3-matplotlib"
    ) from exc


def configure_korean_matplotlib_font() -> None:
    candidates = (
        "Noto Sans CJK KR",
        "NanumGothic",
        "NanumGothicCoding",
        "Malgun Gothic",
        "DejaVu Sans",
    )
    installed = {item.name for item in font_manager.fontManager.ttflist}
    for name in candidates:
        if name in installed:
            rcParams["font.family"] = name
            break
    rcParams["axes.unicode_minus"] = False


configure_korean_matplotlib_font()


# =============================================================================
# 사용자 설정
# =============================================================================

ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")
NODE_NAME = "human_touch_plate_balance_gui"

PLATE_RADIUS_MM = 100.0
SAFE_RADIUS_MM = 78.0
WARNING_RADIUS_MM = 65.0
HARD_STOP_RADIUS_MM = 90.0
START_MAX_RADIUS_MM = 35.0
CENTER_RETURN_VERIFY_SEC = 1.0
CENTER_RETURN_MIN_SAMPLES = 15

RT_PREFIXES = (f"/{ROBOT_ID}/rt_topic", "/rt_topic")
RT_FIELDS = {
    "external_tcp_force": 6,
    "external_joint_torque": 6,
    "actual_tcp_position": 6,
    "actual_tcp_velocity": 6,
}

BACKEND_HZ = 100.0
BACKEND_DT = 1.0 / BACKEND_HZ
CONTROL_HZ = 20.0
CONTROL_DT = 1.0 / CONTROL_HZ
GUI_HZ = 20.0
GUI_DT = 1.0 / GUI_HZ
CSV_HZ = 20.0
CSV_DT = 1.0 / CSV_HZ

REFERENCE_CAPTURE_SEC = 4.0
REFERENCE_MIN_SAMPLES = 250
REFERENCE_TIMEOUT_SEC = 12.0
RT_FRESH_TIMEOUT_SEC = 0.12
MAX_FORCE_POSE_SKEW_SEC = 0.04

TOTAL_MIN_ABS_FX_N = 0.05
OBJECT_MIN_ABS_FX_N = 0.05
TOTAL_MAX_LATERAL_RATIO = 20.0
OBJECT_MAX_LATERAL_RATIO = 3.0
MAX_RAW_RADIUS_MM = 220.0
OBJECT_MIN_FX_SNR = 3.0

MEDIAN_WINDOW = 5
ALPHA_BETA_ALPHA = 0.58
ALPHA_BETA_BETA = 0.08
FILTER_MAX_DT = 0.12

SERVOL_LINEAR_VEL_MM_S = 12.0
SERVOL_ANGULAR_VEL_DEG_S = 2.0
SERVOL_LINEAR_ACC_MM_S2 = 30.0
SERVOL_ANGULAR_ACC_DEG_S2 = 7.0
SERVOL_TIME_SEC = 0.06

MAX_TCP_TRANSLATION_DRIFT_MM = 3.0
MAX_INVALID_CONTROL_SEC = 0.25
MAX_ACTUAL_LOCAL_TILT_MARGIN_DEG = 0.70

DEFAULT_METHOD = "CALIBRATED"
VALID_METHODS = ("CALIBRATED", "ANALYTIC")
DEFAULT_CALIBRATION_DISTANCE_MM = 50.0
CALIBRATION_RIDGE = 1.0e-3
MAX_CALIBRATION_CONDITION = 250.0
MAX_CALIBRATION_RMS_MM = 18.0
FEATURE_NOISE_FLOOR = np.asarray(
    [0.010, 0.010, 0.010, 0.0010, 0.0010, 0.0010,
     0.010, 0.010, 0.010, 0.0100, 0.0100, 0.0100],
    dtype=float,
)

LOG_DIR = Path.home() / "plate_balance_logs" / "human_touch_gui"
FEATURE_TOPIC = f"/{ROBOT_ID}/plate_human_balance/features"
STATUS_TOPIC = f"/{ROBOT_ID}/plate_human_balance/status"
COMMAND_TOPIC = f"/{ROBOT_ID}/plate_human_balance/command"


# =============================================================================
# 자료형
# =============================================================================

@dataclass
class RtSample:
    value: np.ndarray
    timestamp: float
    topic: str
    message_type: str


@dataclass
class ReferenceMeasurement:
    wrench_base_mean: np.ndarray
    wrench_tool_mean: np.ndarray
    wrench_tool_std: np.ndarray
    joint_torque_mean: np.ndarray
    joint_torque_std: np.ndarray
    feature_mean: np.ndarray
    feature_std: np.ndarray
    pose_base_mean: np.ndarray
    sample_count: int


@dataclass
class ControlParameters:
    method: str = DEFAULT_METHOD
    calibration_distance_mm: float = DEFAULT_CALIBRATION_DISTANCE_MM

    kp_y: float = 0.010
    kd_y: float = 0.0013
    kp_z: float = 0.010
    kd_z: float = 0.0013

    sign_y_to_tilt_z: float = +1.0
    sign_z_to_tilt_y: float = -1.0

    max_tilt_deg: float = 0.60
    max_tilt_rate_deg_s: float = 0.65

    deadband_enter_mm: float = 5.0
    deadband_exit_mm: float = 8.0
    deadband_speed_mm_s: float = 10.0

    reflex_enabled: bool = True
    reflex_outward_speed_mm_s: float = 35.0
    reflex_min_radius_mm: float = 12.0
    reflex_gain_multiplier: float = 2.2
    reflex_hold_sec: float = 0.12

    dither_enabled: bool = False
    dither_amplitude_deg: float = 0.05
    dither_frequency_hz: float = 1.7


# =============================================================================
# 수학 및 변환 함수
# =============================================================================

def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, float(value)))


def norm(value: Sequence[float]) -> float:
    return float(np.linalg.norm(np.asarray(value, dtype=float)))


def limit_vector_norm(value: np.ndarray, max_norm: float) -> np.ndarray:
    vector = np.asarray(value, dtype=float)
    length = norm(vector)
    if length <= max_norm or length < 1.0e-12:
        return vector.copy()
    return vector * (float(max_norm) / length)


def rate_limit_vector(
    target: np.ndarray,
    previous: np.ndarray,
    rate_per_sec: float,
    dt: float,
) -> np.ndarray:
    max_step = max(0.0, float(rate_per_sec) * max(float(dt), 1.0e-4))
    delta = np.asarray(target, dtype=float) - np.asarray(previous, dtype=float)
    delta = np.clip(delta, -max_step, max_step)
    return np.asarray(previous, dtype=float) + delta


def robust_mean(samples: Sequence[Sequence[float]]) -> np.ndarray:
    array = np.asarray(samples, dtype=float)
    if array.ndim != 2 or array.shape[0] == 0:
        raise RuntimeError("기준 측정 샘플이 없습니다.")

    median = np.median(array, axis=0)
    deviation = np.abs(array - median)
    mad = np.median(deviation, axis=0)
    scale = np.maximum(1.4826 * mad, 1.0e-10)
    valid = deviation <= 4.5 * scale
    filtered = np.where(valid, array, np.nan)
    result = np.nanmean(filtered, axis=0)
    fallback = np.mean(array, axis=0)
    result[~np.isfinite(result)] = fallback[~np.isfinite(result)]
    return result


def sample_std(samples: Sequence[Sequence[float]]) -> np.ndarray:
    array = np.asarray(samples, dtype=float)
    if array.ndim != 2 or array.shape[0] < 2:
        return np.zeros(array.shape[1], dtype=float)
    return np.std(array, axis=0, ddof=1)


def to_float_list(value: Any) -> List[float]:
    if value is None:
        raise RuntimeError("로봇 API가 None을 반환했습니다.")

    if isinstance(value, (tuple, list)) and len(value) == 2:
        first = value[0]
        if hasattr(first, "__iter__") and not isinstance(first, (str, bytes)):
            first_list = list(first)
            if len(first_list) >= 6:
                value = first_list

    if isinstance(value, np.ndarray):
        return [float(item) for item in value.reshape(-1).tolist()]

    if hasattr(value, "__iter__") and not isinstance(value, (str, bytes)):
        return [float(item) for item in list(value)]

    return [float(value)]


def fixed_array(value: Any, length: int = 6) -> np.ndarray:
    values = to_float_list(value)
    if len(values) < length:
        raise RuntimeError(f"{length}개 값 필요, 실제 {len(values)}개: {values}")
    output = np.asarray(values[:length], dtype=float)
    if not np.all(np.isfinite(output)):
        raise RuntimeError(f"비유한 로봇 값: {output.tolist()}")
    return output


def project_rotation(rotation: np.ndarray) -> np.ndarray:
    u_matrix, _, vt_matrix = np.linalg.svd(np.asarray(rotation, dtype=float))
    output = u_matrix @ vt_matrix
    if np.linalg.det(output) < 0.0:
        u_matrix[:, -1] *= -1.0
        output = u_matrix @ vt_matrix
    return output


def roty_deg(angle_deg: float) -> np.ndarray:
    angle = math.radians(float(angle_deg))
    c_value = math.cos(angle)
    s_value = math.sin(angle)
    return np.asarray(
        [[c_value, 0.0, s_value], [0.0, 1.0, 0.0], [-s_value, 0.0, c_value]],
        dtype=float,
    )


def rotz_deg(angle_deg: float) -> np.ndarray:
    angle = math.radians(float(angle_deg))
    c_value = math.cos(angle)
    s_value = math.sin(angle)
    return np.asarray(
        [[c_value, -s_value, 0.0], [s_value, c_value, 0.0], [0.0, 0.0, 1.0]],
        dtype=float,
    )


def zyz_to_rotm(abc_deg: Sequence[float]) -> np.ndarray:
    a_deg, b_deg, c_deg = [float(value) for value in abc_deg[:3]]
    return rotz_deg(a_deg) @ roty_deg(b_deg) @ rotz_deg(c_deg)


def wrapped_delta_deg(value: float, reference: float) -> float:
    return (float(value) - float(reference) + 180.0) % 360.0 - 180.0


def rotm_to_zyz_candidates(rotation: np.ndarray) -> List[np.ndarray]:
    matrix = project_rotation(rotation)
    b_angle = math.acos(clamp(float(matrix[2, 2]), -1.0, 1.0))
    sine_b = math.sin(b_angle)

    if abs(sine_b) > 1.0e-8:
        a_angle = math.atan2(matrix[1, 2], matrix[0, 2])
        c_angle = math.atan2(matrix[2, 1], -matrix[2, 0])
        return [
            np.degrees(np.asarray([a_angle, b_angle, c_angle])),
            np.degrees(
                np.asarray([a_angle + math.pi, -b_angle, c_angle + math.pi])
            ),
        ]

    combined = math.atan2(matrix[1, 0], matrix[0, 0])
    return [
        np.degrees(np.asarray([combined, b_angle, 0.0])),
        np.degrees(np.asarray([0.0, b_angle, combined])),
    ]


def rotm_to_zyz_near(
    rotation: np.ndarray,
    reference_abc_deg: Sequence[float],
) -> np.ndarray:
    reference = np.asarray(reference_abc_deg, dtype=float)
    best: Optional[np.ndarray] = None
    best_cost = math.inf

    for candidate in rotm_to_zyz_candidates(rotation):
        adjusted = candidate.copy()
        for index in (0, 2):
            adjusted[index] = reference[index] + wrapped_delta_deg(
                adjusted[index], reference[index]
            )

        cost = norm(
            [
                wrapped_delta_deg(adjusted[0], reference[0]),
                adjusted[1] - reference[1],
                wrapped_delta_deg(adjusted[2], reference[2]),
            ]
        )
        if cost < best_cost:
            best = adjusted
            best_cost = cost

    if best is None:
        raise RuntimeError("ZYZ Euler 변환 실패")
    return best


def rotate_wrench_base_to_tool(
    wrench_base: np.ndarray,
    rotation_base_from_tool: np.ndarray,
) -> np.ndarray:
    tool_from_base = np.asarray(rotation_base_from_tool, dtype=float).T
    wrench = np.asarray(wrench_base, dtype=float)
    return np.concatenate(
        [tool_from_base @ wrench[:3], tool_from_base @ wrench[3:]]
    )


def normalized_moment_position_mm(
    wrench_tool: np.ndarray,
    min_abs_fx_n: float,
    max_lateral_ratio: float,
) -> Tuple[np.ndarray, Dict[str, float]]:
    wrench = np.asarray(wrench_tool, dtype=float)
    fx_value = float(wrench[0])
    lateral_force = norm(wrench[1:3])
    lateral_ratio = lateral_force / max(abs(fx_value), 1.0e-9)

    if abs(fx_value) < float(min_abs_fx_n):
        raise RuntimeError(f"|Fx| 부족: {fx_value:.4f} N")
    if lateral_ratio > float(max_lateral_ratio):
        raise RuntimeError(f"횡력/Fx 비 과다: {lateral_ratio:.3f}")

    y_mm = -float(wrench[5]) / fx_value * 1000.0
    z_mm = +float(wrench[4]) / fx_value * 1000.0
    radius_mm = math.hypot(y_mm, z_mm)

    if radius_mm > MAX_RAW_RADIUS_MM:
        raise RuntimeError(f"원시 위치 반경 과다: {radius_mm:.1f} mm")

    return np.asarray([y_mm, z_mm], dtype=float), {
        "fx_n": fx_value,
        "lateral_force_n": lateral_force,
        "lateral_ratio": lateral_ratio,
        "raw_radius_mm": radius_mm,
    }


def radial_outward_speed(
    position_yz: np.ndarray,
    velocity_yz: np.ndarray,
) -> float:
    radius = norm(position_yz)
    if radius < 1.0e-6:
        return 0.0
    return float(np.dot(position_yz, velocity_yz) / radius)


def finite_text(value: Any, fmt: str = ".2f", fallback: str = "--") -> str:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return fallback
    if not math.isfinite(number):
        return fallback
    return format(number, fmt)


# =============================================================================
# 필터
# =============================================================================

class AlphaBetaFilter2D:
    def __init__(self) -> None:
        self.history: Deque[np.ndarray] = deque(maxlen=MEDIAN_WINDOW)
        self.position = np.zeros(2, dtype=float)
        self.velocity = np.zeros(2, dtype=float)
        self.last_timestamp: Optional[float] = None
        self.initialized = False

    def reset(self) -> None:
        self.history.clear()
        self.position[:] = 0.0
        self.velocity[:] = 0.0
        self.last_timestamp = None
        self.initialized = False

    def update(
        self,
        measurement: np.ndarray,
        timestamp: float,
    ) -> Tuple[np.ndarray, np.ndarray, float]:
        self.history.append(np.asarray(measurement, dtype=float).copy())
        median = np.median(np.asarray(self.history, dtype=float), axis=0)

        if not self.initialized:
            self.position = median.copy()
            self.velocity[:] = 0.0
            self.last_timestamp = float(timestamp)
            self.initialized = True
            return self.position.copy(), self.velocity.copy(), 0.0

        dt = clamp(
            float(timestamp) - float(self.last_timestamp),
            1.0e-3,
            FILTER_MAX_DT,
        )
        self.last_timestamp = float(timestamp)

        predicted = self.position + self.velocity * dt
        residual = median - predicted
        self.position = predicted + ALPHA_BETA_ALPHA * residual
        self.velocity = self.velocity + (ALPHA_BETA_BETA / dt) * residual
        return self.position.copy(), self.velocity.copy(), dt


# =============================================================================
# DSR_ROBOT2 및 RT 토픽
# =============================================================================

def import_dsr_robot2(node: rclpy.node.Node) -> Any:
    import DR_init

    DR_init.__dsr__id = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    DR_init.__dsr__node = node
    return importlib.import_module("DSR_ROBOT2")


class RtTopicCache:
    def __init__(self, node: rclpy.node.Node) -> None:
        self.node = node
        self.lock = threading.Lock()
        self.samples: Dict[str, RtSample] = {}
        self.subscriptions: Dict[Tuple[str, str, str], Any] = {}
        self.last_discovery = -math.inf

    def discover(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self.last_discovery < 1.0:
            return
        self.last_discovery = now

        available = {
            name: types
            for name, types in self.node.get_topic_names_and_types()
        }

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )

        for field, length in RT_FIELDS.items():
            for prefix in RT_PREFIXES:
                topic = f"{prefix}/{field}"
                types = available.get(topic, [])
                for type_name in types:
                    if type_name == "std_msgs/msg/Float32MultiArray":
                        message_class = Float32MultiArray
                    elif type_name == "std_msgs/msg/Float64MultiArray":
                        message_class = Float64MultiArray
                    else:
                        continue

                    key = (field, topic, type_name)
                    if key in self.subscriptions:
                        continue

                    self.subscriptions[key] = self.node.create_subscription(
                        message_class,
                        topic,
                        self._make_callback(field, length, topic, type_name),
                        qos,
                    )

    def _make_callback(
        self,
        field: str,
        length: int,
        topic: str,
        message_type: str,
    ) -> Callable[[Any], None]:
        def callback(message: Any) -> None:
            data = np.asarray(message.data, dtype=float).reshape(-1)
            if data.size < length:
                return
            value = data[:length].copy()
            if not np.all(np.isfinite(value)):
                return

            sample = RtSample(
                value=value,
                timestamp=time.monotonic(),
                topic=topic,
                message_type=message_type,
            )
            with self.lock:
                previous = self.samples.get(field)
                if previous is None or sample.timestamp >= previous.timestamp:
                    self.samples[field] = sample

        return callback

    def get(
        self,
        field: str,
        max_age_sec: float = RT_FRESH_TIMEOUT_SEC,
    ) -> Optional[RtSample]:
        with self.lock:
            sample = self.samples.get(field)
            if sample is None:
                return None
            output = RtSample(
                value=sample.value.copy(),
                timestamp=sample.timestamp,
                topic=sample.topic,
                message_type=sample.message_type,
            )

        if time.monotonic() - output.timestamp > max_age_sec:
            return None
        return output

    def summary(self) -> str:
        with self.lock:
            if not self.samples:
                return "RT topic 미수신"
            return ", ".join(
                f"{key}:{sample.topic}"
                for key, sample in sorted(self.samples.items())
            )


# =============================================================================
# 백엔드
# =============================================================================

class BalanceBackend:
    def __init__(
        self,
        command_queue: queue.Queue,
        ui_queue: queue.Queue,
    ) -> None:
        self.command_queue = command_queue
        self.ui_queue = ui_queue

        self.node = rclpy.create_node(NODE_NAME, namespace=ROBOT_ID)
        self.dsr = import_dsr_robot2(self.node)
        self.rt_cache = RtTopicCache(self.node)

        self.feature_pub = self.node.create_publisher(
            Float64MultiArray, FEATURE_TOPIC, 10
        )
        self.status_pub = self.node.create_publisher(String, STATUS_TOPIC, 10)
        self.command_sub = self.node.create_subscription(
            String, COMMAND_TOPIC, self.ros_command_callback, 10
        )

        self.params = ControlParameters()
        self.filter = AlphaBetaFilter2D()

        self.running = True
        self.monitor_enabled = False
        self.mode = "IDLE"  # IDLE, MONITOR, CONTROL, LEVELING, E_STOP

        self.empty_reference: Optional[ReferenceMeasurement] = None
        self.center_reference: Optional[ReferenceMeasurement] = None
        self.home_pose: Optional[np.ndarray] = None
        self.home_rotation: Optional[np.ndarray] = None
        self.center_total_raw: Optional[np.ndarray] = None
        self.center_object_raw: Optional[np.ndarray] = None
        self.total_calibration_valid = False
        self.object_calibration_valid = False

        self.direction_references: Dict[str, ReferenceMeasurement] = {}
        self.calibration_decoder: Optional[np.ndarray] = None
        self.calibration_noise: Optional[np.ndarray] = None
        self.calibration_condition = math.nan
        self.calibration_rms_mm = math.nan
        self.calibration_predictions: Dict[str, np.ndarray] = {}
        self.center_return_verified = False
        self.servol_call_count = 0
        self.last_servol_log_time = -math.inf

        self.last_force_timestamp = -math.inf
        self.last_valid_control_time = time.monotonic()
        self.last_control_time = -math.inf
        self.last_gui_time = -math.inf
        self.last_csv_time = -math.inf
        self.last_ros_time = -math.inf

        self.command_tilt_yz = np.zeros(2, dtype=float)  # [Tool Y, Tool Z]
        self.control_latched = False
        self.reflex_until = -math.inf
        self.level_stable_since: Optional[float] = None

        self.latest_state: Dict[str, Any] = {}
        self.last_error = ""
        self.loop_period_ms = math.nan
        self.servol_duration_ms = math.nan
        self.previous_loop_start: Optional[float] = None

        self.csv_file = None
        self.csv_writer = None
        self.csv_path: Optional[Path] = None

    # ------------------------------------------------------------------
    # UI/로그
    # ------------------------------------------------------------------

    def send_ui(self, event: str, **payload: Any) -> None:
        self.ui_queue.put({"event": event, **payload})

    def log(self, message: str) -> None:
        text = f"[{datetime.now():%H:%M:%S}] {message}"
        print(text, flush=True)
        self.send_ui("log", message=text)

    def reference_state(self) -> None:
        self.send_ui(
            "reference_state",
            empty_ready=self.empty_reference is not None,
            center_ready=self.center_reference is not None,
            direction_ready=sorted(self.direction_references.keys()),
            calibration_ready=self.calibration_decoder is not None,
            calibration_condition=self.calibration_condition,
            calibration_rms_mm=self.calibration_rms_mm,
            center_return_verified=self.center_return_verified,
            monitor_enabled=self.monitor_enabled,
            mode=self.mode,
            rt_summary=self.rt_cache.summary(),
            csv_path=None if self.csv_path is None else str(self.csv_path),
        )

    # ------------------------------------------------------------------
    # ROS 명령
    # ------------------------------------------------------------------

    def ros_command_callback(self, message: String) -> None:
        text = message.data.strip()
        try:
            if text.startswith("{"):
                payload = json.loads(text)
                command = str(payload.get("cmd", "")).strip().lower()
                self.command_queue.put((command, payload.get("params")))
            else:
                self.command_queue.put((text.lower(), None))
        except Exception as exc:
            self.log(f"ROS command 파싱 오류: {exc}")

    # ------------------------------------------------------------------
    # 로봇 값
    # ------------------------------------------------------------------

    def get_pose_base(self) -> Tuple[np.ndarray, float, str]:
        sample = self.rt_cache.get("actual_tcp_position")
        if sample is not None:
            return sample.value, sample.timestamp, sample.topic

        try:
            value = self.dsr.get_current_posx(ref=self.dsr.DR_BASE)
        except TypeError:
            value = self.dsr.get_current_posx(self.dsr.DR_BASE)
        return fixed_array(value), time.monotonic(), "DSR:get_current_posx"

    def get_velocity_base(self) -> Tuple[np.ndarray, float, str]:
        sample = self.rt_cache.get("actual_tcp_velocity")
        if sample is not None:
            return sample.value, sample.timestamp, sample.topic

        try:
            value = self.dsr.get_current_velx(ref=self.dsr.DR_BASE)
        except TypeError:
            value = self.dsr.get_current_velx(self.dsr.DR_BASE)
        return fixed_array(value), time.monotonic(), "DSR:get_current_velx"

    def get_wrench_base(self) -> Tuple[np.ndarray, float, str]:
        sample = self.rt_cache.get("external_tcp_force")
        if sample is not None:
            return sample.value, sample.timestamp, sample.topic

        if hasattr(self.dsr, "get_tool_force"):
            try:
                value = fixed_array(self.dsr.get_tool_force(self.dsr.DR_BASE))
                if np.all(np.isfinite(value)) and norm(value) > 1.0e-6:
                    return value, time.monotonic(), "DSR:get_tool_force(DR_BASE)"
            except Exception:
                pass

        raise RuntimeError(
            "유효한 external TCP wrench가 없습니다. "
            "external_tcp_force RT 토픽 또는 get_tool_force를 확인하십시오."
        )

    def get_external_joint_torque(self) -> Tuple[np.ndarray, float, str]:
        sample = self.rt_cache.get("external_joint_torque")
        if sample is None:
            raise RuntimeError(
                "external_joint_torque RT 토픽이 없습니다. "
                "rt_topic_keys에 external_joint_torque를 추가하십시오."
            )
        return sample.value, sample.timestamp, sample.topic

    def read_snapshot(self) -> Dict[str, Any]:
        wrench_base, force_time, force_topic = self.get_wrench_base()
        joint_torque, joint_time, joint_topic = self.get_external_joint_torque()
        pose_base, pose_time, pose_topic = self.get_pose_base()
        velocity_base, velocity_time, velocity_topic = self.get_velocity_base()

        force_age = time.monotonic() - min(force_time, joint_time)
        skew = max(abs(force_time - pose_time), abs(joint_time - pose_time))
        rotation = zyz_to_rotm(pose_base[3:6])
        wrench_tool = rotate_wrench_base_to_tool(wrench_base, rotation)
        sensor_feature = np.concatenate([wrench_tool, joint_torque])

        return {
            "wrench_base": wrench_base,
            "wrench_tool": wrench_tool,
            "joint_torque": joint_torque,
            "sensor_feature": sensor_feature,
            "pose_base": pose_base,
            "velocity_base": velocity_base,
            "force_timestamp": min(force_time, joint_time),
            "pose_timestamp": pose_time,
            "velocity_timestamp": velocity_time,
            "sensor_age_ms": force_age * 1000.0,
            "force_pose_skew_ms": skew * 1000.0,
            "force_topic": force_topic + " + " + joint_topic,
            "pose_topic": pose_topic,
            "velocity_topic": velocity_topic,
        }

    # ------------------------------------------------------------------
    # 기준 측정
    # ------------------------------------------------------------------

    def collect_reference(self, title: str) -> ReferenceMeasurement:
        self.monitor_enabled = False
        required = max(
            REFERENCE_MIN_SAMPLES,
            int(round(REFERENCE_CAPTURE_SEC * BACKEND_HZ)),
        )

        wrench_base_samples: List[np.ndarray] = []
        wrench_tool_samples: List[np.ndarray] = []
        joint_torque_samples: List[np.ndarray] = []
        feature_samples: List[np.ndarray] = []
        pose_samples: List[np.ndarray] = []
        last_timestamp = -math.inf
        started = time.monotonic()

        self.send_ui("measurement_started", title=title, total=required)
        self.log(title)

        while len(feature_samples) < required:
            if not self.running:
                raise RuntimeError("종료 요청")

            rclpy.spin_once(self.node, timeout_sec=0.002)
            self.rt_cache.discover()

            if time.monotonic() - started > REFERENCE_TIMEOUT_SEC:
                raise RuntimeError(
                    "기준 측정 시간 초과. external_tcp_force, "
                    "external_joint_torque, actual_tcp_position 토픽을 확인하십시오."
                )

            force = self.rt_cache.get("external_tcp_force")
            joint = self.rt_cache.get("external_joint_torque")
            pose = self.rt_cache.get("actual_tcp_position")

            if force is None or joint is None or pose is None:
                continue
            timestamp = min(force.timestamp, joint.timestamp)
            if timestamp <= last_timestamp:
                continue
            if max(abs(force.timestamp - pose.timestamp), abs(joint.timestamp - pose.timestamp)) > MAX_FORCE_POSE_SKEW_SEC:
                continue

            last_timestamp = timestamp
            rotation = zyz_to_rotm(pose.value[3:6])
            wrench_tool = rotate_wrench_base_to_tool(force.value, rotation)
            feature = np.concatenate([wrench_tool, joint.value])

            wrench_base_samples.append(force.value.copy())
            wrench_tool_samples.append(wrench_tool)
            joint_torque_samples.append(joint.value.copy())
            feature_samples.append(feature)
            pose_samples.append(pose.value.copy())

            self.send_ui(
                "measurement_progress",
                current=len(feature_samples),
                total=required,
                source=force.topic + " + " + joint.topic,
            )

        reference = ReferenceMeasurement(
            wrench_base_mean=robust_mean(wrench_base_samples),
            wrench_tool_mean=robust_mean(wrench_tool_samples),
            wrench_tool_std=sample_std(wrench_tool_samples),
            joint_torque_mean=robust_mean(joint_torque_samples),
            joint_torque_std=sample_std(joint_torque_samples),
            feature_mean=robust_mean(feature_samples),
            feature_std=sample_std(feature_samples),
            pose_base_mean=robust_mean(pose_samples),
            sample_count=len(feature_samples),
        )
        self.send_ui("measurement_finished")
        return reference

    def capture_empty(self) -> None:
        self.force_control_stop(qstop=False)
        self.empty_reference = self.collect_reference(
            "빈 판 기준을 측정합니다. 판과 로봇을 만지지 마십시오."
        )
        self.center_reference = None
        self.home_pose = None
        self.home_rotation = None
        self.center_total_raw = None
        self.center_object_raw = None
        self.total_calibration_valid = False
        self.object_calibration_valid = False
        self.direction_references.clear()
        self.calibration_decoder = None
        self.calibration_noise = None
        self.calibration_condition = math.nan
        self.calibration_rms_mm = math.nan
        self.calibration_predictions.clear()
        self.center_return_verified = False
        self.filter.reset()

        self.log(
            "빈 판 Tool wrench 평균: "
            + np.array2string(self.empty_reference.wrench_tool_mean, precision=6)
        )
        self.log(
            "빈 판 Tool wrench 표준편차: "
            + np.array2string(self.empty_reference.wrench_tool_std, precision=6)
        )
        self.reference_state()

    def capture_center(self) -> None:
        if self.empty_reference is None:
            raise RuntimeError("먼저 빈 판 기준을 측정하십시오.")

        self.force_control_stop(qstop=False)
        ref = self.collect_reference(
            "동일 골프공을 플레이트 중심에 고정하고 손을 뗀 상태로 측정합니다."
        )
        self.center_reference = ref
        self.home_pose = ref.pose_base_mean.copy()
        self.home_rotation = zyz_to_rotm(self.home_pose[3:6])
        self.direction_references.clear()
        self.calibration_decoder = None
        self.calibration_noise = None
        self.calibration_condition = math.nan
        self.calibration_rms_mm = math.nan
        self.calibration_predictions.clear()
        self.center_return_verified = False
        self.filter.reset()
        self.mode = "IDLE"
        self.monitor_enabled = False

        self.log(
            "중심 12채널 평균: "
            + np.array2string(ref.feature_mean, precision=6)
        )
        self.log(
            "중심 12채널 표준편차: "
            + np.array2string(ref.feature_std, precision=6)
        )
        self.log("중심 측정 완료. +Y, -Y, +Z, -Z를 차례로 측정하십시오.")
        self.reference_state()

    def capture_direction(self, direction: str) -> None:
        if self.center_reference is None:
            raise RuntimeError("먼저 중심 물체 기준을 측정하십시오.")
        labels = {
            "plus_y": "+Y",
            "minus_y": "-Y",
            "plus_z": "+Z",
            "minus_z": "-Z",
        }
        if direction not in labels:
            raise RuntimeError(f"잘못된 캘리브레이션 방향: {direction}")

        distance = float(self.params.calibration_distance_mm)
        if not 10.0 <= distance <= 85.0:
            raise RuntimeError("캘리브레이션 거리는 10~85 mm 범위여야 합니다.")

        self.force_control_stop(qstop=False)
        label = labels[direction]
        ref = self.collect_reference(
            f"동일 골프공을 중심에서 Tool {label} 방향 {distance:.1f} mm 위치에 고정하고 측정합니다."
        )
        self.direction_references[direction] = ref
        self.center_return_verified = False
        self.log(
            f"{label} 측정 완료: "
            + np.array2string(ref.feature_mean - self.center_reference.feature_mean, precision=6)
        )

        required = {"plus_y", "minus_y", "plus_z", "minus_z"}
        if required.issubset(self.direction_references):
            self.build_five_point_calibration()
        else:
            missing = sorted(required - set(self.direction_references))
            self.log("남은 방향: " + ", ".join(labels[item] for item in missing))
        self.reference_state()

    def build_five_point_calibration(self) -> None:
        if self.center_reference is None:
            raise RuntimeError("중심 기준이 없습니다.")
        refs = self.direction_references
        required = ("plus_y", "minus_y", "plus_z", "minus_z")
        if any(key not in refs for key in required):
            raise RuntimeError("4방향 측정이 모두 필요합니다.")

        distance = float(self.params.calibration_distance_mm)
        all_refs = [self.center_reference] + [refs[key] for key in required]
        stacked_std = np.vstack([ref.feature_std for ref in all_refs])
        noise = np.maximum(np.max(stacked_std, axis=0), FEATURE_NOISE_FLOOR)

        center = self.center_reference.feature_mean
        plus_y = refs["plus_y"].feature_mean
        minus_y = refs["minus_y"].feature_mean
        plus_z = refs["plus_z"].feature_mean
        minus_z = refs["minus_z"].feature_mean

        gy = ((plus_y - minus_y) / (2.0 * distance)) / noise
        gz = ((plus_z - minus_z) / (2.0 * distance)) / noise
        sensitivity = np.column_stack([gy, gz])
        gram = sensitivity.T @ sensitivity
        condition = float(np.linalg.cond(gram))
        ridge = CALIBRATION_RIDGE * max(float(np.trace(gram)) / 2.0, 1.0e-9)
        decoder = np.linalg.solve(gram + ridge * np.eye(2), sensitivity.T)

        targets = {
            "plus_y": np.asarray([+distance, 0.0]),
            "minus_y": np.asarray([-distance, 0.0]),
            "plus_z": np.asarray([0.0, +distance]),
            "minus_z": np.asarray([0.0, -distance]),
        }
        predictions: Dict[str, np.ndarray] = {}
        errors = []
        for key, target in targets.items():
            delta = (refs[key].feature_mean - center) / noise
            pred = decoder @ delta
            predictions[key] = pred
            errors.append(norm(pred - target))
        rms = float(math.sqrt(np.mean(np.square(errors))))

        self.log(
            "캘리브레이션 민감도 G[12x2]:\n"
            + np.array2string(sensitivity, precision=5, suppress_small=False)
        )
        for key in required:
            self.log(
                f"검증 {key}: pred={predictions[key].round(2).tolist()} mm, "
                f"target={targets[key].tolist()} mm, error={norm(predictions[key]-targets[key]):.2f} mm"
            )
        self.log(f"캘리브레이션 condition={condition:.2f}, RMS={rms:.2f} mm")

        if not math.isfinite(condition) or condition > MAX_CALIBRATION_CONDITION:
            raise RuntimeError(
                f"Y/Z 센서 민감도가 분리되지 않습니다: condition={condition:.2f} > "
                f"{MAX_CALIBRATION_CONDITION:.1f}"
            )
        if rms > MAX_CALIBRATION_RMS_MM:
            raise RuntimeError(
                f"4방향 재현 오차가 큽니다: RMS={rms:.2f} mm > "
                f"{MAX_CALIBRATION_RMS_MM:.1f} mm"
            )

        self.calibration_noise = noise
        self.calibration_decoder = decoder
        self.calibration_condition = condition
        self.calibration_rms_mm = rms
        self.calibration_predictions = predictions
        self.object_calibration_valid = True
        self.params.method = "CALIBRATED"
        self.filter.reset()
        self.mode = "MONITOR"
        self.monitor_enabled = True
        self.open_csv()
        self.log(
            "5점 캘리브레이션 완료. 공을 판 중심으로 되돌린 뒤 "
            "'중심 복귀 확인'을 실행하십시오."
        )

    def verify_center_return(self) -> None:
        """방향 보정 후 물체가 중심으로 복귀했는지 연속 샘플로 확인한다."""
        if self.calibration_decoder is None or self.center_reference is None:
            raise RuntimeError("먼저 5점 캘리브레이션을 완료하십시오.")
        if self.home_pose is None:
            raise RuntimeError("중심 기준 자세가 없습니다.")
        if self.mode in ("CONTROL", "LEVELING"):
            raise RuntimeError("제어 또는 수평 복귀 중에는 중심을 확인할 수 없습니다.")

        self.center_return_verified = False
        self.filter.reset()
        started = time.monotonic()
        valid_count = 0
        radii: List[float] = []
        observed_radii: List[float] = []

        while time.monotonic() - started < CENTER_RETURN_VERIFY_SEC:
            rclpy.spin_once(self.node, timeout_sec=0.002)
            self.rt_cache.discover()
            try:
                snapshot = self.read_snapshot()
                estimate = self.estimate(snapshot)
            except Exception:
                time.sleep(BACKEND_DT)
                continue

            pose_drift_mm = norm(snapshot["pose_base"][:3] - self.home_pose[:3])
            if estimate["selected_valid"]:
                observed_radii.append(float(estimate["radius_mm"]))
            if (
                estimate["selected_valid"]
                and estimate["radius_mm"] <= START_MAX_RADIUS_MM
                and snapshot["sensor_age_ms"] <= RT_FRESH_TIMEOUT_SEC * 1000.0
                and snapshot["force_pose_skew_ms"] <= MAX_FORCE_POSE_SKEW_SEC * 1000.0
                and pose_drift_mm <= MAX_TCP_TRANSLATION_DRIFT_MM
            ):
                valid_count += 1
                radii.append(float(estimate["radius_mm"]))
            time.sleep(BACKEND_DT)

        if valid_count < CENTER_RETURN_MIN_SAMPLES:
            latest_radius = math.nan if not observed_radii else observed_radii[-1]
            raise RuntimeError(
                "중심 복귀 확인 실패: "
                f"유효 샘플 {valid_count}/{CENTER_RETURN_MIN_SAMPLES}, "
                f"최근 반경 {finite_text(latest_radius, '.1f')} mm. "
                "공을 중심으로 옮기고 손을 뗀 뒤 다시 확인하십시오."
            )

        mean_radius = float(np.mean(radii))
        max_radius = float(np.max(radii))
        self.center_return_verified = True
        self.monitor_enabled = True
        self.mode = "MONITOR"
        self.log(
            f"중심 복귀 확인 완료: 평균 반경={mean_radius:.1f} mm, "
            f"최대 반경={max_radius:.1f} mm, samples={valid_count}"
        )
        self.reference_state()

    # ------------------------------------------------------------------
    # 추정
    # ------------------------------------------------------------------

    def one_method_estimate(
        self,
        wrench_tool: np.ndarray,
        center_raw: np.ndarray,
        min_abs_fx: float,
        max_lateral_ratio: float,
    ) -> Dict[str, Any]:
        try:
            raw_position, diagnostics = normalized_moment_position_mm(
                wrench_tool, min_abs_fx, max_lateral_ratio
            )
            position = raw_position - center_raw
            return {
                "valid": True,
                "reason": "OK",
                "raw_position_yz_mm": raw_position,
                "position_yz_mm": position,
                "diagnostics": diagnostics,
            }
        except Exception as exc:
            return {
                "valid": False,
                "reason": str(exc),
                "raw_position_yz_mm": np.full(2, math.nan),
                "position_yz_mm": np.full(2, math.nan),
                "diagnostics": {},
            }

    def estimate(self, snapshot: Dict[str, Any]) -> Dict[str, Any]:
        if self.center_reference is None:
            raise RuntimeError("중심 기준이 필요합니다.")

        current_tool = snapshot["wrench_tool"]
        analytic_center = np.zeros(2, dtype=float)
        try:
            center_analytic, _ = normalized_moment_position_mm(
                self.center_reference.wrench_tool_mean,
                TOTAL_MIN_ABS_FX_N,
                TOTAL_MAX_LATERAL_RATIO,
            )
            analytic = self.one_method_estimate(
                current_tool, center_analytic, TOTAL_MIN_ABS_FX_N, TOTAL_MAX_LATERAL_RATIO
            )
        except Exception as exc:
            analytic = {
                "valid": False,
                "reason": str(exc),
                "raw_position_yz_mm": np.full(2, math.nan),
                "position_yz_mm": np.full(2, math.nan),
                "diagnostics": {},
            }

        if self.calibration_decoder is not None and self.calibration_noise is not None:
            delta = (snapshot["sensor_feature"] - self.center_reference.feature_mean) / self.calibration_noise
            calibrated_position = self.calibration_decoder @ delta
            calibrated = {
                "valid": bool(np.all(np.isfinite(calibrated_position))),
                "reason": "OK",
                "raw_position_yz_mm": calibrated_position.copy(),
                "position_yz_mm": calibrated_position.copy(),
                "diagnostics": {
                    "condition": self.calibration_condition,
                    "rms_mm": self.calibration_rms_mm,
                },
            }
        else:
            calibrated = {
                "valid": False,
                "reason": "5점 캘리브레이션이 완료되지 않았습니다.",
                "raw_position_yz_mm": np.full(2, math.nan),
                "position_yz_mm": np.full(2, math.nan),
                "diagnostics": {},
            }

        estimates = {"ANALYTIC": analytic, "CALIBRATED": calibrated}
        selected = estimates[self.params.method]
        if selected["valid"]:
            position, velocity, filter_dt = self.filter.update(
                selected["position_yz_mm"], snapshot["force_timestamp"]
            )
            valid = True
            reason = "OK"
        else:
            position = self.filter.position.copy()
            velocity = self.filter.velocity.copy()
            filter_dt = 0.0
            valid = False
            reason = selected["reason"]

        radius = norm(position)
        speed = norm(velocity)
        outward = radial_outward_speed(position, velocity)

        return {
            "estimates": estimates,
            "selected_valid": valid,
            "selected_reason": reason,
            "filtered_position_yz_mm": position,
            "filtered_velocity_yz_mm_s": velocity,
            "radius_mm": radius,
            "speed_mm_s": speed,
            "outward_speed_mm_s": outward,
            "filter_dt_sec": filter_dt,
            "object_wrench_tool": current_tool - self.empty_reference.wrench_tool_mean if self.empty_reference is not None else current_tool.copy(),
        }

    # ------------------------------------------------------------------
    # 모션
    # ------------------------------------------------------------------

    def make_target_pose(self, tilt_y_deg: float, tilt_z_deg: float) -> np.ndarray:
        if self.home_pose is None or self.home_rotation is None:
            raise RuntimeError("중심 기준 자세가 없습니다.")

        local_rotation = roty_deg(tilt_y_deg) @ rotz_deg(tilt_z_deg)
        target_rotation = self.home_rotation @ local_rotation
        target_abc = rotm_to_zyz_near(target_rotation, self.home_pose[3:6])

        target = self.home_pose.copy()
        target[3:6] = target_abc
        return target

    def call_servol(self, target_pose: np.ndarray) -> None:
        if not hasattr(self.dsr, "servol"):
            raise RuntimeError("현재 DSR_ROBOT2에 servol()이 없습니다.")

        target_arg: Any = target_pose.tolist()
        if hasattr(self.dsr, "posx"):
            try:
                target_arg = self.dsr.posx(target_pose.tolist())
            except Exception:
                target_arg = target_pose.tolist()

        started = time.monotonic()
        result = self.dsr.servol(
            target_arg,
            vel=[SERVOL_LINEAR_VEL_MM_S, SERVOL_ANGULAR_VEL_DEG_S],
            acc=[SERVOL_LINEAR_ACC_MM_S2, SERVOL_ANGULAR_ACC_DEG_S2],
            time=SERVOL_TIME_SEC,
        )
        self.servol_duration_ms = (time.monotonic() - started) * 1000.0
        self.servol_call_count += 1
        if isinstance(result, (int, float)) and result < 0:
            raise RuntimeError(f"servol 실패 반환값: {result}")
        now = time.monotonic()
        if self.servol_call_count <= 3 or now - self.last_servol_log_time >= 1.0:
            self.last_servol_log_time = now
            self.log(
                f"SERVOL#{self.servol_call_count} ret={result}, "
                f"targetABC={np.asarray(target_pose[3:6]).round(4).tolist()}, "
                f"duration={self.servol_duration_ms:.2f} ms"
            )

    def safe_robot_stop(self) -> None:
        candidates = [name for name in ("stop", "move_stop") if hasattr(self.dsr, name)]
        for name in candidates:
            function = getattr(self.dsr, name)
            try:
                stop_mode = getattr(self.dsr, "DR_QSTOP", 0)
                function(stop_mode)
                return
            except Exception:
                continue

    def force_control_stop(self, qstop: bool) -> None:
        if qstop and self.mode in ("CONTROL", "LEVELING"):
            self.safe_robot_stop()
        self.mode = "MONITOR" if self.center_reference is not None else "IDLE"
        self.command_tilt_yz[:] = 0.0
        self.control_latched = False
        self.reflex_until = -math.inf
        self.level_stable_since = None
        self.reference_state()

    def start_control(self, parameters: Optional[Dict[str, Any]]) -> None:
        if self.center_reference is None or self.home_pose is None:
            raise RuntimeError("빈 판과 중심 기준 측정을 먼저 수행하십시오.")
        if self.calibration_decoder is None:
            raise RuntimeError("Center/+Y/-Y/+Z/-Z 5점 캘리브레이션을 먼저 완료하십시오.")
        if not self.center_return_verified:
            raise RuntimeError(
                "방향 보정 후 중심 복귀가 확인되지 않았습니다. 공을 중심으로 옮기고 "
                "'중심 복귀 확인'을 실행하십시오."
            )
        if parameters:
            self.apply_parameters(parameters)

        snapshot = self.read_snapshot()
        estimate = self.estimate(snapshot)
        if not estimate["selected_valid"]:
            raise RuntimeError("현재 위치 추정이 유효하지 않습니다.")
        if estimate["radius_mm"] > START_MAX_RADIUS_MM:
            raise RuntimeError(
                f"제어 시작 반경 초과: {estimate['radius_mm']:.1f} mm > "
                f"{START_MAX_RADIUS_MM:.1f} mm"
            )
        if snapshot["sensor_age_ms"] > RT_FRESH_TIMEOUT_SEC * 1000.0:
            raise RuntimeError("RT wrench가 오래되었습니다.")
        if snapshot["force_pose_skew_ms"] > MAX_FORCE_POSE_SKEW_SEC * 1000.0:
            raise RuntimeError("force/pose 시간차가 큽니다.")

        self.monitor_enabled = True
        self.mode = "CONTROL"
        self.command_tilt_yz[:] = 0.0
        self.control_latched = False
        self.last_valid_control_time = time.monotonic()
        self.log("능동 균형 제어 시작")
        self.reference_state()

    def start_leveling(self) -> None:
        if self.home_pose is None:
            raise RuntimeError("중심 기준 자세가 없습니다.")
        self.monitor_enabled = True
        self.mode = "LEVELING"
        self.level_stable_since = None
        self.control_latched = False
        self.log("수평 복귀 시작")
        self.reference_state()

    def actuator_tilt_test(self, axis: str, sign: float) -> None:
        if self.home_pose is None:
            raise RuntimeError("중심 기준 자세가 없습니다.")
        amplitude = 0.20 * (1.0 if sign >= 0.0 else -1.0)
        if axis == "y":
            tilt_y, tilt_z = amplitude, 0.0
        elif axis == "z":
            tilt_y, tilt_z = 0.0, amplitude
        else:
            raise RuntimeError(f"잘못된 테스트 축: {axis}")
        self.force_control_stop(qstop=False)
        target = self.make_target_pose(tilt_y, tilt_z)
        self.log(f"액추에이터 테스트: Tool {axis.upper()} {amplitude:+.2f} deg")
        self.call_servol(target)
        self.command_tilt_yz[:] = [tilt_y, tilt_z]
        self.monitor_enabled = True
        self.mode = "MONITOR"
        self.reference_state()

    def control_step(
        self,
        snapshot: Dict[str, Any],
        estimate: Dict[str, Any],
        now: float,
    ) -> None:
        if now - self.last_control_time < CONTROL_DT:
            return
        dt = CONTROL_DT if not math.isfinite(self.last_control_time) else clamp(
            now - self.last_control_time, 0.01, 0.15
        )
        self.last_control_time = now

        if self.mode == "LEVELING":
            target = np.zeros(2, dtype=float)
            self.command_tilt_yz = rate_limit_vector(
                target,
                self.command_tilt_yz,
                self.params.max_tilt_rate_deg_s,
                dt,
            )
            self.call_servol(
                self.make_target_pose(
                    self.command_tilt_yz[0], self.command_tilt_yz[1]
                )
            )

            if norm(self.command_tilt_yz) < 0.02:
                if self.level_stable_since is None:
                    self.level_stable_since = now
                elif now - self.level_stable_since > 0.4:
                    self.mode = "MONITOR"
                    self.log("수평 복귀 완료")
                    self.reference_state()
            else:
                self.level_stable_since = None
            return

        if self.mode != "CONTROL":
            return

        if not estimate["selected_valid"]:
            if now - self.last_valid_control_time > MAX_INVALID_CONTROL_SEC:
                self.safe_robot_stop()
                self.mode = "E_STOP"
                raise RuntimeError("위치 추정 장시간 무효")
            return
        self.last_valid_control_time = now

        position = estimate["filtered_position_yz_mm"]
        velocity = estimate["filtered_velocity_yz_mm_s"]
        radius = estimate["radius_mm"]
        speed = estimate["speed_mm_s"]
        outward = estimate["outward_speed_mm_s"]

        if self.control_latched:
            if (
                radius <= self.params.deadband_enter_mm
                and speed <= self.params.deadband_speed_mm_s
            ):
                self.control_latched = False
        else:
            if radius >= self.params.deadband_exit_mm:
                self.control_latched = True

        if (
            self.params.reflex_enabled
            and radius >= self.params.reflex_min_radius_mm
            and outward >= self.params.reflex_outward_speed_mm_s
        ):
            self.reflex_until = max(
                self.reflex_until, now + self.params.reflex_hold_sec
            )

        reflex_active = now < self.reflex_until
        gain_multiplier = (
            self.params.reflex_gain_multiplier if reflex_active else 1.0
        )

        if self.control_latched or reflex_active:
            tilt_z = self.params.sign_y_to_tilt_z * (
                self.params.kp_y * position[0]
                + self.params.kd_y * gain_multiplier * velocity[0]
            )
            tilt_y = self.params.sign_z_to_tilt_y * (
                self.params.kp_z * position[1]
                + self.params.kd_z * gain_multiplier * velocity[1]
            )
            target = np.asarray([tilt_y, tilt_z], dtype=float)
        else:
            target = np.zeros(2, dtype=float)

        if self.params.dither_enabled:
            phase = 2.0 * math.pi * self.params.dither_frequency_hz * now
            target += self.params.dither_amplitude_deg * np.asarray(
                [math.sin(phase), math.cos(phase * 1.17)], dtype=float
            )

        target = limit_vector_norm(target, self.params.max_tilt_deg)
        self.command_tilt_yz = rate_limit_vector(
            target,
            self.command_tilt_yz,
            self.params.max_tilt_rate_deg_s,
            dt,
        )
        self.call_servol(
            self.make_target_pose(
                self.command_tilt_yz[0], self.command_tilt_yz[1]
            )
        )

    # ------------------------------------------------------------------
    # 상태/안전/로그
    # ------------------------------------------------------------------

    def actual_local_tilt_deg(self, pose: np.ndarray) -> np.ndarray:
        if self.home_rotation is None:
            return np.full(3, math.nan)
        current = zyz_to_rotm(pose[3:6])
        relative = self.home_rotation.T @ current
        # 작은 각도에서 회전행렬 반대칭 성분을 사용한 회전벡터 근사
        vector_rad = 0.5 * np.asarray(
            [
                relative[2, 1] - relative[1, 2],
                relative[0, 2] - relative[2, 0],
                relative[1, 0] - relative[0, 1],
            ]
        )
        return np.degrees(vector_rad)

    def safety_check(self, state: Dict[str, Any]) -> None:
        if self.mode not in ("CONTROL", "LEVELING"):
            return

        if state["sensor_age_ms"] > RT_FRESH_TIMEOUT_SEC * 1000.0:
            self.safe_robot_stop()
            self.mode = "E_STOP"
            raise RuntimeError("RT wrench timeout")

        if state["force_pose_skew_ms"] > MAX_FORCE_POSE_SKEW_SEC * 1000.0:
            self.safe_robot_stop()
            self.mode = "E_STOP"
            raise RuntimeError("force/pose timestamp skew")

        if state["radius_mm"] > HARD_STOP_RADIUS_MM:
            self.safe_robot_stop()
            self.mode = "E_STOP"
            raise RuntimeError(
                f"추정 반경 하드스톱: {state['radius_mm']:.1f} mm"
            )

        if state["tcp_translation_drift_mm"] > MAX_TCP_TRANSLATION_DRIFT_MM:
            self.safe_robot_stop()
            self.mode = "E_STOP"
            raise RuntimeError(
                f"TCP 병진 드리프트: {state['tcp_translation_drift_mm']:.2f} mm"
            )

        actual_tilt_norm = norm(state["actual_local_tilt_deg"])
        if actual_tilt_norm > (
            self.params.max_tilt_deg + MAX_ACTUAL_LOCAL_TILT_MARGIN_DEG
        ):
            self.safe_robot_stop()
            self.mode = "E_STOP"
            raise RuntimeError(f"실제 기울기 초과: {actual_tilt_norm:.2f} deg")

    def make_state(
        self,
        snapshot: Dict[str, Any],
        estimate: Dict[str, Any],
    ) -> Dict[str, Any]:
        pose = snapshot["pose_base"]
        if self.home_pose is None:
            translation_drift = math.nan
            actual_tilt = np.full(3, math.nan)
        else:
            translation_drift = norm(pose[:3] - self.home_pose[:3])
            actual_tilt = self.actual_local_tilt_deg(pose)

        total = estimate["estimates"]["ANALYTIC"]
        object_diff = estimate["estimates"]["CALIBRATED"]
        now = time.monotonic()

        return {
            "wall_time": datetime.now().isoformat(),
            "monotonic_time": now,
            "mode": self.mode,
            "monitor_enabled": self.monitor_enabled,
            "selected_method": self.params.method,
            "selected_valid": bool(estimate["selected_valid"]),
            "selected_reason": estimate["selected_reason"],
            "y_mm": float(estimate["filtered_position_yz_mm"][0]),
            "z_mm": float(estimate["filtered_position_yz_mm"][1]),
            "vy_mm_s": float(estimate["filtered_velocity_yz_mm_s"][0]),
            "vz_mm_s": float(estimate["filtered_velocity_yz_mm_s"][1]),
            "radius_mm": float(estimate["radius_mm"]),
            "speed_mm_s": float(estimate["speed_mm_s"]),
            "outward_speed_mm_s": float(estimate["outward_speed_mm_s"]),
            "total_y_mm": float(total["position_yz_mm"][0]),
            "total_z_mm": float(total["position_yz_mm"][1]),
            "total_valid": bool(total["valid"]),
            "object_y_mm": float(object_diff["position_yz_mm"][0]),
            "object_z_mm": float(object_diff["position_yz_mm"][1]),
            "object_valid": bool(object_diff["valid"]),
            "wrench_base": snapshot["wrench_base"].copy(),
            "wrench_tool": snapshot["wrench_tool"].copy(),
            "object_wrench_tool": estimate["object_wrench_tool"].copy(),
            "tcp_pose": pose.copy(),
            "tcp_velocity": snapshot["velocity_base"].copy(),
            "sensor_age_ms": float(snapshot["sensor_age_ms"]),
            "force_pose_skew_ms": float(snapshot["force_pose_skew_ms"]),
            "force_topic": snapshot["force_topic"],
            "pose_topic": snapshot["pose_topic"],
            "fx_n": float(snapshot["wrench_tool"][0]),
            "my_nm": float(snapshot["wrench_tool"][4]),
            "mz_nm": float(snapshot["wrench_tool"][5]),
            "command_tilt_y_deg": float(self.command_tilt_yz[0]),
            "command_tilt_z_deg": float(self.command_tilt_yz[1]),
            "actual_local_tilt_deg": actual_tilt.copy(),
            "tcp_translation_drift_mm": float(translation_drift),
            "intermittent_active": bool(self.control_latched),
            "reflex_active": bool(now < self.reflex_until),
            "dither_active": bool(
                self.params.dither_enabled and self.mode == "CONTROL"
            ),
            "loop_period_ms": float(self.loop_period_ms),
            "servol_duration_ms": float(self.servol_duration_ms),
            "last_error": self.last_error,
            "parameters": asdict(self.params),
        }

    @staticmethod
    def serializable(value: Any) -> Any:
        if isinstance(value, np.ndarray):
            return value.tolist()
        if isinstance(value, (np.floating, np.integer)):
            return value.item()
        if isinstance(value, dict):
            return {key: BalanceBackend.serializable(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [BalanceBackend.serializable(item) for item in value]
        return value

    def publish_ros(self, state: Dict[str, Any]) -> None:
        feature = Float64MultiArray()
        feature.data = [
            state["y_mm"],
            state["z_mm"],
            state["vy_mm_s"],
            state["vz_mm_s"],
            state["radius_mm"],
            state["speed_mm_s"],
            state["outward_speed_mm_s"],
            state["command_tilt_y_deg"],
            state["command_tilt_z_deg"],
            state["sensor_age_ms"],
            1.0 if state["selected_valid"] else 0.0,
            1.0 if state["intermittent_active"] else 0.0,
            1.0 if state["reflex_active"] else 0.0,
        ]
        self.feature_pub.publish(feature)

        message = String()
        message.data = json.dumps(
            self.serializable(state), ensure_ascii=False, separators=(",", ":")
        )
        self.status_pub.publish(message)

    def open_csv(self) -> None:
        if self.csv_file is not None:
            return
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        self.csv_path = LOG_DIR / f"balance_{datetime.now():%Y%m%d_%H%M%S}.csv"
        self.csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
        fields = [
            "wall_time",
            "mode",
            "method",
            "valid",
            "y_mm",
            "z_mm",
            "vy_mm_s",
            "vz_mm_s",
            "radius_mm",
            "speed_mm_s",
            "outward_speed_mm_s",
            "total_y_mm",
            "total_z_mm",
            "object_y_mm",
            "object_z_mm",
            "fx_n",
            "my_nm",
            "mz_nm",
            "cmd_tilt_y_deg",
            "cmd_tilt_z_deg",
            "intermittent_active",
            "reflex_active",
            "dither_active",
            "sensor_age_ms",
            "force_pose_skew_ms",
            "tcp_translation_drift_mm",
            "loop_period_ms",
            "servol_duration_ms",
        ]
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=fields)
        self.csv_writer.writeheader()
        self.csv_file.flush()
        self.log(f"CSV 저장 시작: {self.csv_path}")

    def write_csv(self, state: Dict[str, Any]) -> None:
        if self.csv_writer is None or self.csv_file is None:
            return
        self.csv_writer.writerow(
            {
                "wall_time": state["wall_time"],
                "mode": state["mode"],
                "method": state["selected_method"],
                "valid": int(state["selected_valid"]),
                "y_mm": state["y_mm"],
                "z_mm": state["z_mm"],
                "vy_mm_s": state["vy_mm_s"],
                "vz_mm_s": state["vz_mm_s"],
                "radius_mm": state["radius_mm"],
                "speed_mm_s": state["speed_mm_s"],
                "outward_speed_mm_s": state["outward_speed_mm_s"],
                "total_y_mm": state["total_y_mm"],
                "total_z_mm": state["total_z_mm"],
                "object_y_mm": state["object_y_mm"],
                "object_z_mm": state["object_z_mm"],
                "fx_n": state["fx_n"],
                "my_nm": state["my_nm"],
                "mz_nm": state["mz_nm"],
                "cmd_tilt_y_deg": state["command_tilt_y_deg"],
                "cmd_tilt_z_deg": state["command_tilt_z_deg"],
                "intermittent_active": int(state["intermittent_active"]),
                "reflex_active": int(state["reflex_active"]),
                "dither_active": int(state["dither_active"]),
                "sensor_age_ms": state["sensor_age_ms"],
                "force_pose_skew_ms": state["force_pose_skew_ms"],
                "tcp_translation_drift_mm": state["tcp_translation_drift_mm"],
                "loop_period_ms": state["loop_period_ms"],
                "servol_duration_ms": state["servol_duration_ms"],
            }
        )
        self.csv_file.flush()

    # ------------------------------------------------------------------
    # 파라미터/명령
    # ------------------------------------------------------------------

    def apply_parameters(self, parameters: Dict[str, Any]) -> None:
        for key, value in parameters.items():
            if not hasattr(self.params, key):
                continue
            current = getattr(self.params, key)
            if isinstance(current, bool):
                if isinstance(value, str):
                    parsed = value.strip().lower() in ("1", "true", "yes", "on")
                else:
                    parsed = bool(value)
                setattr(self.params, key, parsed)
            elif isinstance(current, str):
                setattr(self.params, key, str(value))
            else:
                setattr(self.params, key, float(value))

        if self.params.method not in VALID_METHODS:
            raise RuntimeError(f"잘못된 method: {self.params.method}")
        if not 10.0 <= self.params.calibration_distance_mm <= 85.0:
            raise RuntimeError("calibration_distance_mm는 10~85 mm 범위입니다.")
        if self.params.max_tilt_deg <= 0.0 or self.params.max_tilt_deg > 2.0:
            raise RuntimeError("max_tilt_deg는 0~2 deg 범위로 제한합니다.")
        if self.params.max_tilt_rate_deg_s <= 0.0 or self.params.max_tilt_rate_deg_s > 5.0:
            raise RuntimeError("max_tilt_rate_deg_s는 0~5 deg/s 범위로 제한합니다.")
        if self.params.deadband_enter_mm >= self.params.deadband_exit_mm:
            raise RuntimeError("deadband_enter_mm < deadband_exit_mm 이어야 합니다.")
        if self.params.dither_amplitude_deg < 0.0 or self.params.dither_amplitude_deg > 0.15:
            raise RuntimeError("dither_amplitude_deg는 0~0.15 deg 범위입니다.")

        self.log("제어 파라미터 적용: " + json.dumps(asdict(self.params), ensure_ascii=False))

    def preflight(self) -> None:
        self.rt_cache.discover(force=True)
        functions = {
            name: hasattr(self.dsr, name)
            for name in (
                "get_current_posx",
                "get_current_velx",
                "get_tool_force",
                "servol",
                "posx",
                "stop",
                "move_stop",
            )
        }
        report = {
            "robot_id": ROBOT_ID,
            "robot_model": ROBOT_MODEL,
            "functions": functions,
            "rt_summary": self.rt_cache.summary(),
            "topics": self.node.get_topic_names_and_types(),
        }
        self.log("PREFLIGHT|" + json.dumps(report, ensure_ascii=False, default=str))
        self.send_ui("preflight", report=report)

    def handle_command(self, command: str, payload: Any) -> None:
        normalized = command.strip().lower()
        aliases = {
            "start": "monitor_start",
            "resume": "monitor_start",
            "pause": "monitor_pause",
            "stop": "control_stop",
            "capture empty": "capture_empty",
            "capture center": "capture_center",
        }
        normalized = aliases.get(normalized, normalized)

        if normalized == "preflight":
            self.preflight()
        elif normalized == "capture_empty":
            self.capture_empty()
        elif normalized == "capture_center":
            self.capture_center()
        elif normalized == "capture_plus_y":
            self.capture_direction("plus_y")
        elif normalized == "capture_minus_y":
            self.capture_direction("minus_y")
        elif normalized == "capture_plus_z":
            self.capture_direction("plus_z")
        elif normalized == "capture_minus_z":
            self.capture_direction("minus_z")
        elif normalized == "verify_center_return":
            self.verify_center_return()
        elif normalized == "monitor_start":
            if self.calibration_decoder is None:
                raise RuntimeError("5점 캘리브레이션이 완료되지 않았습니다.")
            self.monitor_enabled = True
            if self.mode not in ("CONTROL", "LEVELING"):
                self.mode = "MONITOR"
            self.reference_state()
        elif normalized == "monitor_pause":
            if self.mode in ("CONTROL", "LEVELING"):
                raise RuntimeError("제어 중에는 먼저 제어를 정지하십시오.")
            self.monitor_enabled = False
            self.mode = "IDLE"
            self.reference_state()
        elif normalized == "apply_params":
            self.apply_parameters(payload or {})
        elif normalized == "control_start":
            self.start_control(payload if isinstance(payload, dict) else None)
        elif normalized == "control_stop":
            self.force_control_stop(qstop=False)
            self.log("제어 명령 정지(보호정지 아님)")
        elif normalized == "level":
            self.start_leveling()
        elif normalized == "test_tilt_y_pos":
            self.actuator_tilt_test("y", +1.0)
        elif normalized == "test_tilt_y_neg":
            self.actuator_tilt_test("y", -1.0)
        elif normalized == "test_tilt_z_pos":
            self.actuator_tilt_test("z", +1.0)
        elif normalized == "test_tilt_z_neg":
            self.actuator_tilt_test("z", -1.0)
        elif normalized == "estop":
            self.safe_robot_stop()
            self.mode = "E_STOP"
            self.monitor_enabled = False
            self.command_tilt_yz[:] = 0.0
            self.log("GUI 긴급 정지 명령")
            self.reference_state()
        elif normalized in ("shutdown", "quit", "exit"):
            self.running = False
        else:
            raise RuntimeError(f"알 수 없는 명령: {command}")

    # ------------------------------------------------------------------
    # 메인 루프
    # ------------------------------------------------------------------

    def run(self) -> None:
        self.log("백엔드 시작")
        self.reference_state()

        try:
            while self.running and rclpy.ok():
                loop_start = time.monotonic()
                if self.previous_loop_start is not None:
                    self.loop_period_ms = (
                        loop_start - self.previous_loop_start
                    ) * 1000.0
                self.previous_loop_start = loop_start

                rclpy.spin_once(self.node, timeout_sec=0.0)
                self.rt_cache.discover()

                while True:
                    try:
                        command, payload = self.command_queue.get_nowait()
                    except queue.Empty:
                        break
                    try:
                        self.handle_command(command, payload)
                    except Exception as exc:
                        self.last_error = str(exc)
                        self.log(f"명령 오류: {exc}")
                        self.send_ui(
                            "error",
                            message=str(exc),
                            traceback=traceback.format_exc(),
                        )
                        self.reference_state()

                if self.monitor_enabled and self.center_reference is not None:
                    try:
                        snapshot = self.read_snapshot()
                        if snapshot["force_timestamp"] > self.last_force_timestamp:
                            self.last_force_timestamp = snapshot["force_timestamp"]
                            estimate = self.estimate(snapshot)
                            now = time.monotonic()

                            state = self.make_state(snapshot, estimate)
                            self.safety_check(state)

                            # 현재 센서/자세 안전 조건 확인 후에만 새 모션을 전송한다.
                            if self.mode in ("CONTROL", "LEVELING"):
                                self.control_step(snapshot, estimate, now)

                            state = self.make_state(snapshot, estimate)
                            self.latest_state = state

                            if now - self.last_gui_time >= GUI_DT:
                                self.last_gui_time = now
                                self.send_ui(
                                    "state", state=self.serializable(state)
                                )
                            if now - self.last_csv_time >= CSV_DT:
                                self.last_csv_time = now
                                self.write_csv(state)
                            if now - self.last_ros_time >= GUI_DT:
                                self.last_ros_time = now
                                self.publish_ros(state)

                    except Exception as exc:
                        self.last_error = str(exc)
                        if self.mode in ("CONTROL", "LEVELING"):
                            self.safe_robot_stop()
                            self.mode = "E_STOP"
                            self.monitor_enabled = False
                            self.command_tilt_yz[:] = 0.0
                            self.log(f"안전 정지: {exc}")
                            self.reference_state()
                        self.send_ui("runtime_warning", message=str(exc))

                remaining = BACKEND_DT - (time.monotonic() - loop_start)
                if remaining > 0.0:
                    time.sleep(remaining)

        finally:
            try:
                if self.mode in ("CONTROL", "LEVELING"):
                    self.safe_robot_stop()
            except Exception:
                pass

            if self.csv_file is not None:
                self.csv_file.flush()
                self.csv_file.close()

            self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            self.send_ui("backend_stopped")


# =============================================================================
# GUI
# =============================================================================

class BalanceGUI:
    def __init__(
        self,
        root: tk.Tk,
        command_queue: queue.Queue,
        ui_queue: queue.Queue,
    ) -> None:
        self.root = root
        self.command_queue = command_queue
        self.ui_queue = ui_queue
        self.root.title("M0609 Human-Touch Ball-on-Plate")
        self.root.geometry("1480x920")
        self.root.minsize(1260, 760)

        self.latest_state: Dict[str, Any] = {}
        self.start_time = time.monotonic()
        self.history_seconds = 15.0
        history_len = int(self.history_seconds * GUI_HZ) + 20
        self.history_time: Deque[float] = deque(maxlen=history_len)
        self.history_y: Deque[float] = deque(maxlen=history_len)
        self.history_z: Deque[float] = deque(maxlen=history_len)
        self.history_r: Deque[float] = deque(maxlen=history_len)
        self.history_speed: Deque[float] = deque(maxlen=history_len)
        self.history_fx: Deque[float] = deque(maxlen=history_len)
        self.history_my: Deque[float] = deque(maxlen=history_len)
        self.history_mz: Deque[float] = deque(maxlen=history_len)

        self.status_vars: Dict[str, tk.StringVar] = {}
        self.param_vars: Dict[str, Any] = {}

        self._build_layout()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(30, self.poll_ui)

    # ------------------------------------------------------------------
    # 레이아웃
    # ------------------------------------------------------------------

    def _build_layout(self) -> None:
        outer = ttk.Panedwindow(self.root, orient=tk.HORIZONTAL)
        outer.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        left = ttk.Frame(outer, width=350)
        right = ttk.Frame(outer)
        outer.add(left, weight=0)
        outer.add(right, weight=1)

        self._build_control_panel(left)
        self._build_notebook(right)

    def _build_control_panel(self, parent: ttk.Frame) -> None:
        connection = ttk.LabelFrame(parent, text="1. 연결 및 기준 측정")
        connection.pack(fill=tk.X, padx=5, pady=5)

        ttk.Button(
            connection,
            text="Preflight",
            command=lambda: self.send_command("preflight"),
        ).pack(fill=tk.X, padx=5, pady=3)
        ttk.Button(
            connection,
            text="빈 판 기준 측정",
            command=lambda: self.send_command("capture_empty"),
        ).pack(fill=tk.X, padx=5, pady=3)
        ttk.Button(
            connection,
            text="중심 물체 기준 측정",
            command=lambda: self.send_command("capture_center"),
        ).pack(fill=tk.X, padx=5, pady=3)

        grid = ttk.Frame(connection)
        grid.pack(fill=tk.X, padx=4, pady=3)
        for text, cmd, row, col in (
            ("+Y 측정", "capture_plus_y", 0, 0),
            ("-Y 측정", "capture_minus_y", 0, 1),
            ("+Z 측정", "capture_plus_z", 1, 0),
            ("-Z 측정", "capture_minus_z", 1, 1),
        ):
            ttk.Button(grid, text=text, command=lambda c=cmd: self.send_command(c)).grid(
                row=row, column=col, sticky="ew", padx=2, pady=2
            )
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)

        ttk.Button(
            connection,
            text="중심 복귀 확인 (방향 측정 후)",
            command=lambda: self.send_command("verify_center_return"),
        ).pack(fill=tk.X, padx=5, pady=3)

        self.progress_var = tk.DoubleVar(value=0.0)
        self.progress = ttk.Progressbar(
            connection, maximum=100.0, variable=self.progress_var
        )
        self.progress.pack(fill=tk.X, padx=5, pady=4)
        self.progress_label = ttk.Label(connection, text="대기")
        self.progress_label.pack(fill=tk.X, padx=5, pady=(0, 4))

        monitor = ttk.LabelFrame(parent, text="2. 모니터/제어")
        monitor.pack(fill=tk.X, padx=5, pady=5)
        row = ttk.Frame(monitor)
        row.pack(fill=tk.X, padx=4, pady=3)
        ttk.Button(
            row,
            text="모니터 시작",
            command=lambda: self.send_command("monitor_start"),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        ttk.Button(
            row,
            text="모니터 일시정지",
            command=lambda: self.send_command("monitor_pause"),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        ttk.Button(
            monitor,
            text="능동 균형 제어 시작",
            command=self.start_control,
        ).pack(fill=tk.X, padx=5, pady=3)
        ttk.Button(
            monitor,
            text="제어 즉시 정지",
            command=lambda: self.send_command("control_stop"),
        ).pack(fill=tk.X, padx=5, pady=3)
        ttk.Button(
            monitor,
            text="수평 복귀",
            command=lambda: self.send_command("level"),
        ).pack(fill=tk.X, padx=5, pady=3)

        test_grid = ttk.Frame(monitor)
        test_grid.pack(fill=tk.X, padx=4, pady=3)
        for text, cmd, row, col in (
            ("Tool Y +0.2°", "test_tilt_y_pos", 0, 0),
            ("Tool Y -0.2°", "test_tilt_y_neg", 0, 1),
            ("Tool Z +0.2°", "test_tilt_z_pos", 1, 0),
            ("Tool Z -0.2°", "test_tilt_z_neg", 1, 1),
        ):
            ttk.Button(test_grid, text=text, command=lambda c=cmd: self.send_command(c)).grid(
                row=row, column=col, sticky="ew", padx=2, pady=2
            )
        test_grid.columnconfigure(0, weight=1)
        test_grid.columnconfigure(1, weight=1)
        ttk.Button(
            monitor,
            text="긴급 정지(QSTOP)",
            command=lambda: self.send_command("estop"),
        ).pack(fill=tk.X, padx=5, pady=5)

        params = ttk.LabelFrame(parent, text="3. 제어 파라미터")
        params.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self._add_combo(params, "method", "추정 방법", VALID_METHODS, DEFAULT_METHOD)
        self._add_entry(params, "calibration_distance_mm", "캘리브레이션 거리 mm", "50.0")
        self._add_entry(params, "kp_y", "Kp Y→Tilt Z", "0.010")
        self._add_entry(params, "kd_y", "Kd Y→Tilt Z", "0.0013")
        self._add_entry(params, "kp_z", "Kp Z→Tilt Y", "0.010")
        self._add_entry(params, "kd_z", "Kd Z→Tilt Y", "0.0013")
        self._add_combo(params, "sign_y_to_tilt_z", "+Y→Tool Z 부호", ("+1", "-1"), "+1")
        self._add_combo(params, "sign_z_to_tilt_y", "+Z→Tool Y 부호", ("-1", "+1"), "-1")
        self._add_entry(params, "max_tilt_deg", "최대 기울기 deg", "0.60")
        self._add_entry(params, "max_tilt_rate_deg_s", "최대 변화율 deg/s", "0.65")
        self._add_entry(params, "deadband_enter_mm", "Deadband 진입 mm", "5.0")
        self._add_entry(params, "deadband_exit_mm", "Deadband 이탈 mm", "8.0")
        self._add_entry(params, "deadband_speed_mm_s", "Deadband 속도 mm/s", "10.0")

        reflex = tk.BooleanVar(value=True)
        self.param_vars["reflex_enabled"] = reflex
        ttk.Checkbutton(params, text="빠른 반사 사용", variable=reflex).pack(
            anchor=tk.W, padx=7, pady=2
        )
        self._add_entry(params, "reflex_outward_speed_mm_s", "반사 임계속도 mm/s", "35.0")
        self._add_entry(params, "reflex_min_radius_mm", "반사 최소반경 mm", "12.0")
        self._add_entry(params, "reflex_gain_multiplier", "반사 속도게인 배수", "2.2")

        dither = tk.BooleanVar(value=False)
        self.param_vars["dither_enabled"] = dither
        ttk.Checkbutton(params, text="Micro-dither 사용", variable=dither).pack(
            anchor=tk.W, padx=7, pady=2
        )
        self._add_entry(params, "dither_amplitude_deg", "Dither 진폭 deg", "0.05")
        self._add_entry(params, "dither_frequency_hz", "Dither 주파수 Hz", "1.7")

        ttk.Button(params, text="파라미터 적용", command=self.apply_params).pack(
            fill=tk.X, padx=5, pady=5
        )

    def _add_entry(
        self,
        parent: ttk.Frame,
        key: str,
        label: str,
        default: str,
    ) -> None:
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, padx=5, pady=1)
        ttk.Label(row, text=label, width=21).pack(side=tk.LEFT)
        variable = tk.StringVar(value=default)
        ttk.Entry(row, textvariable=variable, width=12).pack(side=tk.RIGHT)
        self.param_vars[key] = variable

    def _add_combo(
        self,
        parent: ttk.Frame,
        key: str,
        label: str,
        values: Sequence[str],
        default: str,
    ) -> None:
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, padx=5, pady=1)
        ttk.Label(row, text=label, width=21).pack(side=tk.LEFT)
        variable = tk.StringVar(value=default)
        combo = ttk.Combobox(
            row,
            textvariable=variable,
            values=list(values),
            state="readonly",
            width=10,
        )
        combo.pack(side=tk.RIGHT)
        self.param_vars[key] = variable

    def _build_notebook(self, parent: ttk.Frame) -> None:
        notebook = ttk.Notebook(parent)
        notebook.pack(fill=tk.BOTH, expand=True)

        plot_tab = ttk.Frame(notebook)
        diag_tab = ttk.Frame(notebook)
        log_tab = ttk.Frame(notebook)
        notebook.add(plot_tab, text="실시간 분석")
        notebook.add(diag_tab, text="진단 값")
        notebook.add(log_tab, text="로그")

        self._build_plots(plot_tab)
        self._build_diagnostics(diag_tab)
        self._build_log(log_tab)

    def _build_plots(self, parent: ttk.Frame) -> None:
        self.figure = Figure(figsize=(10.5, 7.5), dpi=100)
        self.ax_plate = self.figure.add_subplot(221)
        self.ax_position = self.figure.add_subplot(222)
        self.ax_radius = self.figure.add_subplot(223)
        self.ax_wrench = self.figure.add_subplot(224)
        self.figure.tight_layout(pad=2.0)

        self.ax_plate.set_title("플레이트 상면(Tool Y-Z)")
        self.ax_plate.set_aspect("equal", adjustable="box")
        limit = PLATE_RADIUS_MM + 10.0
        self.ax_plate.set_xlim(-limit, limit)
        self.ax_plate.set_ylim(-limit, limit)
        self.ax_plate.set_xlabel("Tool Y [mm]")
        self.ax_plate.set_ylabel("Tool Z [mm]")
        self.ax_plate.grid(True)
        self.ax_plate.add_patch(Circle((0, 0), PLATE_RADIUS_MM, fill=False))
        self.ax_plate.add_patch(Circle((0, 0), SAFE_RADIUS_MM, fill=False, linestyle="--"))
        self.ax_plate.add_patch(Circle((0, 0), WARNING_RADIUS_MM, fill=False, linestyle=":"))
        (self.point_selected,) = self.ax_plate.plot([], [], "o", label="filtered")
        (self.point_total,) = self.ax_plate.plot([], [], "x", label="ANALYTIC")
        (self.point_object,) = self.ax_plate.plot([], [], "+", label="CALIBRATED")
        self.command_line, = self.ax_plate.plot([], [], "-", label="tilt cmd")
        self.ax_plate.legend(loc="upper right", fontsize=8)

        self.ax_position.set_title("추정 위치")
        self.ax_position.set_xlabel("최근 시간 [s]")
        self.ax_position.set_ylabel("mm")
        self.ax_position.grid(True)
        (self.line_y,) = self.ax_position.plot([], [], label="Y")
        (self.line_z,) = self.ax_position.plot([], [], label="Z")
        self.ax_position.legend(loc="upper left")

        self.ax_radius.set_title("반경/속도")
        self.ax_radius.set_xlabel("최근 시간 [s]")
        self.ax_radius.grid(True)
        (self.line_radius,) = self.ax_radius.plot([], [], label="radius mm")
        (self.line_speed,) = self.ax_radius.plot([], [], label="speed mm/s")
        self.ax_radius.legend(loc="upper left")

        self.ax_wrench.set_title("Tool wrench 핵심 채널")
        self.ax_wrench.set_xlabel("최근 시간 [s]")
        self.ax_wrench.grid(True)
        (self.line_fx,) = self.ax_wrench.plot([], [], label="Fx [N]")
        (self.line_my,) = self.ax_wrench.plot([], [], label="My [Nm]")
        (self.line_mz,) = self.ax_wrench.plot([], [], label="Mz [Nm]")
        self.ax_wrench.legend(loc="upper left")

        self.canvas = FigureCanvasTkAgg(self.figure, master=parent)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _build_diagnostics(self, parent: ttk.Frame) -> None:
        frame = ttk.Frame(parent)
        frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        fields = [
            ("mode", "모드"),
            ("selected_method", "추정 방법"),
            ("selected_valid", "추정 유효"),
            ("selected_reason", "추정 상태"),
            ("y_mm", "Y [mm]"),
            ("z_mm", "Z [mm]"),
            ("radius_mm", "반경 [mm]"),
            ("vy_mm_s", "Vy [mm/s]"),
            ("vz_mm_s", "Vz [mm/s]"),
            ("outward_speed_mm_s", "바깥속도 [mm/s]"),
            ("total_y_mm", "ANALYTIC Y [mm]"),
            ("total_z_mm", "ANALYTIC Z [mm]"),
            ("object_y_mm", "CALIBRATED Y [mm]"),
            ("object_z_mm", "CALIBRATED Z [mm]"),
            ("fx_n", "Fx [N]"),
            ("my_nm", "My [Nm]"),
            ("mz_nm", "Mz [Nm]"),
            ("command_tilt_y_deg", "명령 Tool Y [deg]"),
            ("command_tilt_z_deg", "명령 Tool Z [deg]"),
            ("intermittent_active", "간헐 제어"),
            ("reflex_active", "빠른 반사"),
            ("dither_active", "Dither"),
            ("sensor_age_ms", "센서 age [ms]"),
            ("force_pose_skew_ms", "Force/Pose skew [ms]"),
            ("tcp_translation_drift_mm", "TCP 병진 drift [mm]"),
            ("loop_period_ms", "Backend period [ms]"),
            ("servol_duration_ms", "servol duration [ms]"),
            ("force_topic", "Wrench source"),
        ]

        for index, (key, label) in enumerate(fields):
            row = index % 14
            column = (index // 14) * 2
            ttk.Label(frame, text=label, width=23).grid(
                row=row, column=column, sticky=tk.W, padx=4, pady=3
            )
            variable = tk.StringVar(value="--")
            ttk.Label(frame, textvariable=variable, width=32).grid(
                row=row, column=column + 1, sticky=tk.W, padx=4, pady=3
            )
            self.status_vars[key] = variable

        self.reference_label = ttk.Label(
            frame,
            text="기준 상태: --",
            justify=tk.LEFT,
            wraplength=950,
        )
        self.reference_label.grid(
            row=15, column=0, columnspan=4, sticky=tk.W + tk.E, padx=4, pady=12
        )

    def _build_log(self, parent: ttk.Frame) -> None:
        self.log_text = tk.Text(parent, wrap=tk.WORD)
        scroll = ttk.Scrollbar(parent, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll.set)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

    # ------------------------------------------------------------------
    # 명령
    # ------------------------------------------------------------------

    def collect_params(self) -> Dict[str, Any]:
        output: Dict[str, Any] = {}
        for key, variable in self.param_vars.items():
            value = variable.get()
            if key in ("method",):
                output[key] = value
            elif key.startswith("sign_"):
                output[key] = float(value)
            elif isinstance(variable, tk.BooleanVar):
                output[key] = bool(value)
            else:
                output[key] = float(value)
        return output

    def send_command(self, command: str, payload: Any = None) -> None:
        self.command_queue.put((command, payload))

    def apply_params(self) -> None:
        try:
            self.send_command("apply_params", self.collect_params())
        except Exception as exc:
            messagebox.showerror("파라미터 오류", str(exc))

    def start_control(self) -> None:
        try:
            params = self.collect_params()
        except Exception as exc:
            messagebox.showerror("파라미터 오류", str(exc))
            return

        confirmed = messagebox.askyesno(
            "제어 시작 확인",
            f"공 또는 고정 추가 중심 {START_MAX_RADIUS_MM:.0f} mm 이내에 있고, 물리 비상정지와 "
            "낙하 방지 트레이가 준비됐습니까?",
        )
        if confirmed:
            self.send_command("control_start", params)

    # ------------------------------------------------------------------
    # UI 이벤트
    # ------------------------------------------------------------------

    def append_log(self, text: str) -> None:
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)

    def poll_ui(self) -> None:
        try:
            while True:
                event = self.ui_queue.get_nowait()
                self.handle_ui_event(event)
        except queue.Empty:
            pass

        if self.root.winfo_exists():
            self.root.after(30, self.poll_ui)

    def handle_ui_event(self, event: Dict[str, Any]) -> None:
        event_type = event.get("event")
        if event_type == "log":
            self.append_log(str(event.get("message", "")))
        elif event_type == "measurement_started":
            self.progress_var.set(0.0)
            self.progress_label.configure(text=str(event.get("title", "측정")))
        elif event_type == "measurement_progress":
            current = float(event.get("current", 0))
            total = max(1.0, float(event.get("total", 1)))
            self.progress_var.set(current / total * 100.0)
            self.progress_label.configure(
                text=f"측정 {int(current)}/{int(total)} · {event.get('source', '')}"
            )
        elif event_type == "measurement_finished":
            self.progress_var.set(100.0)
            self.progress_label.configure(text="측정 완료")
        elif event_type == "reference_state":
            self.reference_label.configure(
                text=(
                    f"빈 판={event.get('empty_ready')} · 중심={event.get('center_ready')} · "
                    f"방향={event.get('direction_ready')} · 5점={event.get('calibration_ready')} · "
                    f"cond={event.get('calibration_condition')} · RMS={event.get('calibration_rms_mm')}\n"
                    f"모니터={event.get('monitor_enabled')} · 모드={event.get('mode')}\n"
                    f"RT={event.get('rt_summary')}\nCSV={event.get('csv_path')}"
                )
            )
        elif event_type == "state":
            self.update_state(event.get("state", {}))
        elif event_type == "preflight":
            self.append_log(
                "PREFLIGHT GUI|"
                + json.dumps(event.get("report", {}), ensure_ascii=False, default=str)
            )
        elif event_type in ("error", "runtime_warning"):
            message = str(event.get("message", "알 수 없는 오류"))
            self.append_log(f"WARNING|{message}")
            if event_type == "error":
                messagebox.showerror("오류", message)
        elif event_type == "backend_stopped":
            self.append_log("백엔드 종료")

    def update_state(self, state: Dict[str, Any]) -> None:
        self.latest_state = state

        boolean_keys = {
            "selected_valid",
            "intermittent_active",
            "reflex_active",
            "dither_active",
        }
        text_keys = {
            "mode",
            "selected_method",
            "selected_reason",
            "force_topic",
        }

        for key, variable in self.status_vars.items():
            value = state.get(key)
            if key in boolean_keys:
                variable.set("ON" if bool(value) else "OFF")
            elif key in text_keys:
                variable.set(str(value))
            elif key in ("my_nm", "mz_nm"):
                variable.set(finite_text(value, ".5f"))
            else:
                variable.set(finite_text(value, ".2f"))

        now = float(state.get("monotonic_time", time.monotonic()))
        relative = now - self.start_time
        self.history_time.append(relative)
        self.history_y.append(float(state.get("y_mm", math.nan)))
        self.history_z.append(float(state.get("z_mm", math.nan)))
        self.history_r.append(float(state.get("radius_mm", math.nan)))
        self.history_speed.append(float(state.get("speed_mm_s", math.nan)))
        self.history_fx.append(float(state.get("fx_n", math.nan)))
        self.history_my.append(float(state.get("my_nm", math.nan)))
        self.history_mz.append(float(state.get("mz_nm", math.nan)))

        self.redraw_plots()

    def redraw_plots(self) -> None:
        if not self.history_time:
            return

        state = self.latest_state
        y_value = float(state.get("y_mm", math.nan))
        z_value = float(state.get("z_mm", math.nan))
        self.point_selected.set_data([y_value], [z_value])
        self.point_total.set_data(
            [float(state.get("total_y_mm", math.nan))],
            [float(state.get("total_z_mm", math.nan))],
        )
        self.point_object.set_data(
            [float(state.get("object_y_mm", math.nan))],
            [float(state.get("object_z_mm", math.nan))],
        )

        # 명령 기울기를 위치 평면에서 직관적인 화살표로만 표시한다.
        cmd_y = float(state.get("command_tilt_y_deg", 0.0))
        cmd_z = float(state.get("command_tilt_z_deg", 0.0))
        scale = 35.0
        self.command_line.set_data([0.0, cmd_z * scale], [0.0, -cmd_y * scale])

        times = np.asarray(self.history_time, dtype=float)
        x_values = times - times[-1]
        self.line_y.set_data(x_values, list(self.history_y))
        self.line_z.set_data(x_values, list(self.history_z))
        self.line_radius.set_data(x_values, list(self.history_r))
        self.line_speed.set_data(x_values, list(self.history_speed))
        self.line_fx.set_data(x_values, list(self.history_fx))
        self.line_my.set_data(x_values, list(self.history_my))
        self.line_mz.set_data(x_values, list(self.history_mz))

        for axis in (self.ax_position, self.ax_radius, self.ax_wrench):
            axis.set_xlim(-self.history_seconds, 0.0)
            axis.relim()
            axis.autoscale_view(scalex=False, scaley=True)

        self.canvas.draw_idle()

    def on_close(self) -> None:
        confirmed = messagebox.askyesno(
            "종료",
            "제어 중이면 QSTOP 후 프로그램을 종료합니다. 종료합니까?",
        )
        if not confirmed:
            return
        self.send_command("estop")
        self.send_command("shutdown")
        self.root.after(250, self.root.destroy)


# =============================================================================
# main
# =============================================================================

def main() -> None:
    rclpy.init()
    command_queue: queue.Queue = queue.Queue()
    ui_queue: queue.Queue = queue.Queue()

    backend = BalanceBackend(command_queue, ui_queue)
    backend_thread = threading.Thread(
        target=backend.run,
        name="plate_balance_backend",
        daemon=True,
    )
    backend_thread.start()

    root = tk.Tk()
    BalanceGUI(root, command_queue, ui_queue)
    root.mainloop()

    if backend_thread.is_alive():
        command_queue.put(("shutdown", None))
        backend_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
