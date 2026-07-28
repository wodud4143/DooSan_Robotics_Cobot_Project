#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
plate_position_gui.py  (Jacobian / Tool-Wrench 기반 버전)

M0609 + OnRobot RG2 + 반지름 100 mm 원형 판
tool wrench(자코비안 변환된 Cartesian 힘/모멘트) 기반 판 위 물체 중심 이탈 GUI

==============================================================================
원본 대비 핵심 변경점
==============================================================================
원본은 get_external_torque() (관절 좌표계, 6개 관절 토크, 단위 Nm)를 중심 위치
추정의 1차 입력으로 사용했습니다. 이 값은 로봇의 관절 구성(joint configuration)
과 TCP 자세(orientation)에 강하게 의존합니다. 캘리브레이션 시점과 실제 사용
시점의 로봇 자세가 조금이라도 다르면(같은 TCP 위치라도 IK 해가 다른 branch로
잡히는 경우 포함) 관절 토크 분포 자체가 달라져서 캘리브레이션이 깨집니다.
J5, J6만 사용해도 손목 관절의 축 방향 자체가 앞단 관절 자세에 의존하기 때문에
이 문제가 근본적으로 해결되지 않습니다.

이 버전은 get_external_torque() 대신 Doosan API가 제공하는
    get_tool_force(ref=DR_TOOL)
를 1차 입력으로 사용합니다. 이 함수는 컨트롤러 내부에서 현재 자코비안을 이용해
관절 외력 토크를 TOOL 좌표계 기준 Cartesian 힘/모멘트(Fx, Fy, Fz, Mx, My, Mz)
로 변환하여 반환합니다. 즉, 우리가 DH 파라미터로 직접 자코비안을 구현하지 않아도
로봇 컨트롤러가 이미 정확한 기구학 모델로 그 변환을 수행해 줍니다.

TOOL 좌표계 기준 wrench는 다음 성질을 가집니다.
  - TCP "위치"가 캘리브레이션 시점과 달라져도(자세/orientation은 동일) 이론상
    변하지 않습니다. (물체가 판에 대해 고정된 위치에 있다면, 그 위치가 만드는
    모멘트는 중력 방향이 TOOL 좌표계에서 어떻게 보이는지에만 좌우되고, 이는
    orientation에만 의존하기 때문입니다.)
  - 동일 TCP pose(위치+자세)에 대해 IK 해가 다른 branch(예: elbow-up vs
    elbow-down)로 잡히더라도, 컨트롤러가 그 branch에 맞는 자코비안으로 변환하
    므로 wrench 값 자체는 이론상 동일합니다. 반면 raw 관절 토크는 branch에
    따라 크게 달라집니다.
  - 단, TOOL 좌표계 기준이므로 "자세(orientation)"가 달라지면 여전히 중력
    방향이 TOOL 프레임에서 다르게 보이기 때문에 wrench 값도 달라집니다. 즉
    이 방법도 "자세는 캘리브레이션과 동일해야 한다"는 제약까지 없애주지는
    않습니다. 그러나 "위치 변화"와 "IK branch 차이"에 대한 강건성은 raw 관절
    토크 방식보다 뚜렷하게 좋아집니다.

그 외 부수적으로 다음도 함께 고쳤습니다.
  - 힘(N)과 모멘트(Nm)는 물리적 단위가 다르므로, 노이즈 바닥값과 물체 유무
    판단 임계값을 축별로 분리하고, 판단은 항상 노이즈 대비 배수(무차원)로
    계산합니다. 원본은 6개 축을 전부 "Nm"로 취급하는 암묵적 가정이 있었는데
    Cartesian wrench에서는 이 가정이 깨지므로 이 부분도 함께 수정했습니다.
  - raw get_external_torque() / get_joint_torque()는 진단/로그용으로만 남겨
    두고, 중심 판정·회귀 모델·실시간 추정에는 더 이상 사용하지 않습니다.

GUI 실행 순서, 4방향 보정 개념, ridge 회귀로 Y/Z 위치를 추정하는 큰 구조는
원본과 동일합니다.

주의
====
- 이 방법도 "로봇 자세(orientation)"가 캘리브레이션 시점과 동일해야 한다는
  전제는 여전히 필요합니다. (position drift는 완화되지만 orientation drift는
  여전히 중요합니다.)
- Non-FTS A/E 시리즈는 get_tool_force() 정확도가 떨어질 수 있습니다
  (Doosan 프로그래밍 매뉴얼 3.1.9 참조). M0609는 JTS 기반이라 문제 없습니다.
- 로봇 모션 명령을 전혀 보내지 않습니다.
- 손으로 물체를 움직이는 동안에는 손의 힘이 센서에 포함됩니다.
- 같은 물체, 같은 로봇 자세, 같은 RG2 파지 상태를 유지해야 합니다.
"""

from __future__ import annotations

import csv
import json
import math
import os
import queue
import subprocess
import threading
import time
import traceback
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import rclpy
import DR_init
from std_msgs.msg import Float64MultiArray, String

try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError as error:
    raise RuntimeError(
        "Tkinter가 설치되지 않았습니다. "
        "Ubuntu에서 'sudo apt install python3-tk'를 실행하십시오."
    ) from error


# =============================================================================
# 사용자 설정
# =============================================================================

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
NODE_NAME = "plate_position_gui"

GRIPPER_MODEL = "OnRobot RG2"
PLATE_RADIUS_MM = 100.0
CALIBRATION_RADIUS_MM = 60.0

SAMPLE_HZ = 10.0
SAMPLE_PERIOD_SEC = 1.0 / SAMPLE_HZ

BASELINE_DURATION_SEC = 5.0
CENTER_REFERENCE_DURATION_SEC = 4.0
DIRECTION_REFERENCE_DURATION_SEC = 3.0

WRENCH_EMA_ALPHA = 0.20
DERIVATIVE_EMA_ALPHA = 0.25

# Tool wrench의 6개 성분 라벨/단위: [Fx, Fy, Fz, Mx, My, Mz]
TOOL_WRENCH_AXIS_LABELS = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
TOOL_WRENCH_AXIS_UNITS = ["N", "N", "N", "Nm", "Nm", "Nm"]

# 힘 성분과 모멘트 성분은 물리 단위가 다르므로 노이즈 바닥값을 분리한다.
TOOL_WRENCH_NOISE_FLOOR = np.asarray(
    [0.05, 0.05, 0.05, 0.02, 0.02, 0.02],
    dtype=float,
)

MIN_CENTER_THRESHOLD_Z = 4.0
CENTER_THRESHOLD_MARGIN = 1.25
CENTER_ENTER_RATIO = 0.90
CENTER_EXIT_RATIO = 1.10
CENTER_CONFIRM_CYCLES = 3

TREND_WINDOW_SEC = 0.8
TREND_MIN_ABS_Z_PER_SEC = 1.0

# 물체 유무 판단은 항상 "노이즈 바닥값 대비 몇 배" 인지(무차원)로 계산한다.
# (힘/모멘트가 섞인 벡터를 그대로 노름 취하면 단위가 맞지 않기 때문)
MIN_OBJECT_LOAD_DELTA_SCALE = 3.0
OBJECT_PRESENT_RATIO = 0.25

MAX_TCP_POSITION_DRIFT_MM = 2.0
MAX_TCP_ORIENTATION_DRIFT_DEG = 1.0
MAX_TCP_LINEAR_SPEED_MM_S = 1.0
MAX_TCP_ANGULAR_SPEED_DEG_S = 0.5
MAX_JOINT_SPEED_DEG_S = 0.5

RIDGE_LAMBDA = 1.0
MAX_POSITION_MODEL_RMSE_MM = 25.0

# =============================================================================
# 연속 실시간 균형 제어 (ball-on-plate balancing) 설정
# =============================================================================
#
# 아래 ENABLE_REAL_MOTION이 False인 동안에는 apply_tilt_command()가 계산만
# 수행하고 실제 로봇에는 어떤 모션 명령도 보내지 않는다 (dry-run).
# 실기 테스트를 하려면 True로 바꾸되, 반드시 저속(BALANCE_VELOCITY_DEG_S,
# BALANCE_ACCEL_DEG_S2를 작게)으로 먼저 검증하고, 비상 정지 버튼(티치펜던트)에
# 항상 손이 닿는 상태에서 진행할 것.
ENABLE_REAL_MOTION = True

# 최대 기울기 각도. 이 각도를 넘지 않는다 (선형 근사/모델 유효 범위 유지 목적).
MAX_TILT_DEG = 4.0

# 한 제어 주기(SAMPLE_PERIOD_SEC)당 허용되는 최대 각도 변화량 계산에 쓰인다.
# (급격한 스텝 명령 방지)
MAX_TILT_RATE_DEG_S = 6.0

# PD 제어 게인. 반드시 실기에서 재튜닝해야 하는 값이다. 시작은 작게.
BALANCE_KP_DEG_PER_MM = 0.06
BALANCE_KD_DEG_PER_MM_S = 0.05

# 기울기 명령의 부호. reference 자세(판이 수평, Tool X가 중력 반대 방향)를
# 가정해 수치 미분으로 유도한 값(+1 / -1)이다. 실제 로봇의 그립 방향이나
# 축 정의가 이 가정과 다르면, 저속 실기 테스트에서 공이 계속 벌어지며
# 발산하는지 관찰한 뒤 이 두 값의 부호를 뒤집어라.
BALANCE_TILT_Y_GAIN_SIGN = +1.0
BALANCE_TILT_Z_GAIN_SIGN = -1.0

# 균형 제어 중 위치/속도 추정에 쓰는 EMA 계수
BALANCE_POSITION_EMA_ALPHA = 0.35
BALANCE_VELOCITY_EMA_ALPHA = 0.30

# amovel에 넘길 속도/가속도. vel/acc는 [선속도, 각속도] 형태로 넘긴다.
# 병진(X,Y,Z)은 변하지 않으므로 선속도 값은 크게 중요하지 않지만 0은 피한다.
BALANCE_LINEAR_VEL_MM_S = 5.0
BALANCE_LINEAR_ACC_MM_S2 = 10.0
BALANCE_VELOCITY_DEG_S = 8.0
BALANCE_ACCEL_DEG_S2 = 15.0

# 공이 이 반경(mm)을 넘어가면 가장자리 이탈 위험으로 보고 즉시 중단한다.
BALANCE_ABORT_RADIUS_MM = PLATE_RADIUS_MM * 0.85

# 발산(부호/게인 오류) 감지: 최근 N초 동안의 반경 변화 추세(선형회귀 기울기)가
# 아래 값(mm/s)을 지속적으로 넘으면 발산으로 판단하고 즉시 중단한다.
# (매 사이클 단조 증가를 요구하면 노이즈에 취약해서 실패하므로 추세선 기울기를 쓴다)
BALANCE_DIVERGENCE_WINDOW_SEC = 3.0
BALANCE_DIVERGENCE_SLOPE_MM_S = 2.0
BALANCE_DIVERGENCE_MIN_SAMPLES = 15

FEATURE_TOPIC = f"/{ROBOT_ID}/plate_position/features"
STATUS_TOPIC = f"/{ROBOT_ID}/plate_position/status"
COMMAND_TOPIC = f"/{ROBOT_ID}/plate_position/command"

LOG_DIRECTORY = Path.home() / "plate_balance_logs"

GUI_POLL_MS = 50
GUI_HISTORY_SEC = 20.0

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


# =============================================================================
# 자료형
# =============================================================================

@dataclass
class Measurement:
    mean: np.ndarray
    std: np.ndarray
    samples: np.ndarray


@dataclass
class PositionModel:
    coefficients: np.ndarray
    calibration_rmse_mm: float
    calibration_points: Dict[str, Dict[str, Any]]
    edge_reference_z: float
    condition_number: float


# =============================================================================
# 보조 함수
# =============================================================================

def to_float_list(value: Any) -> List[float]:
    if value is None:
        raise RuntimeError("로봇 API가 None을 반환했습니다.")

    if isinstance(value, (list, tuple)) and len(value) == 2:
        first = value[0]
        if hasattr(first, "__iter__") and not isinstance(first, (str, bytes)):
            first_values = list(first)
            if len(first_values) >= 6:
                value = first_values

    if isinstance(value, np.ndarray):
        return [float(item) for item in value.reshape(-1).tolist()]

    if hasattr(value, "__iter__") and not isinstance(value, (str, bytes)):
        return [float(item) for item in list(value)]

    return [float(value)]


def to_fixed_array(value: Any, length: int) -> np.ndarray:
    values = to_float_list(value)

    if len(values) < length:
        raise RuntimeError(
            f"{length}개 값이 필요하지만 {len(values)}개가 반환됐습니다: {values}"
        )

    return np.asarray(values[:length], dtype=float)


def vector_norm(values: Sequence[float]) -> float:
    return float(np.linalg.norm(np.asarray(values, dtype=float)))


def robust_mean(samples: Sequence[Sequence[float]]) -> np.ndarray:
    array = np.asarray(samples, dtype=float)

    if array.ndim != 2 or array.shape[0] == 0:
        raise RuntimeError("측정 샘플이 없습니다.")

    median = np.median(array, axis=0)
    absolute_deviation = np.abs(array - median)
    mad = np.median(absolute_deviation, axis=0)
    scale = 1.4826 * np.maximum(mad, 1.0e-12)

    valid = absolute_deviation <= 4.5 * scale
    filtered = np.where(valid, array, np.nan)
    mean = np.nanmean(filtered, axis=0)

    fallback = np.mean(array, axis=0)
    invalid = ~np.isfinite(mean)
    mean[invalid] = fallback[invalid]

    return mean


def sample_std(samples: Sequence[Sequence[float]]) -> np.ndarray:
    array = np.asarray(samples, dtype=float)

    if array.ndim != 2:
        raise RuntimeError("표준편차 입력 형식이 잘못됐습니다.")

    if array.shape[0] < 2:
        return np.zeros(array.shape[1], dtype=float)

    return np.std(array, axis=0, ddof=1)


def ema_array(
    current: np.ndarray,
    previous: Optional[np.ndarray],
    alpha: float,
) -> np.ndarray:
    if previous is None:
        return current.copy()

    return alpha * current + (1.0 - alpha) * previous


def wrapped_angle_difference_deg(current: float, reference: float) -> float:
    return (current - reference + 180.0) % 360.0 - 180.0


# -----------------------------------------------------------------------
# 순수 numpy 회전 유틸리티
#
# DSR_ROBOT2 모듈에 roty()/rotz()/rotm2eul() 등의 수학 함수가 포함돼
# 있지 않은 빌드가 있다(로봇 상태를 조회하는 get_current_rotm() 등과
# 달리, 이 함수들은 컨트롤러 통신이 필요 없는 순수 행렬 연산이라
# ROS2 드라이버 쪽에는 아예 안 들어있을 수 있다). 그래서 로봇/펌웨어
# 버전에 상관없이 항상 동작하도록 직접 구현해서 dsr 모듈에 의존하지
# 않는다. 두산 로봇의 Euler 각(A,B,C) 규칙은 Rz-Ry-Rz 순서다
# (User manual 5.3.1 참조).
# -----------------------------------------------------------------------

def rotation_about_y_deg(angle_deg: float) -> np.ndarray:
    angle_rad = math.radians(angle_deg)
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return np.array(
        [
            [c, 0.0, s],
            [0.0, 1.0, 0.0],
            [-s, 0.0, c],
        ],
        dtype=float,
    )


def rotation_about_z_deg(angle_deg: float) -> np.ndarray:
    angle_rad = math.radians(angle_deg)
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def zyz_euler_deg_from_rotation(rotm: np.ndarray) -> List[float]:
    """회전행렬 -> 두산 방식 ZYZ Euler각 [A, B, C] (deg). rotm2eul()과
    동일한 규칙(B는 항상 0~180도 범위)을 따른다."""
    rotm = np.asarray(rotm, dtype=float)

    beta = math.acos(
        float(np.clip(rotm[2, 2], -1.0, 1.0))
    )

    if abs(math.sin(beta)) > 1.0e-8:
        alpha = math.atan2(rotm[1, 2], rotm[0, 2])
        gamma = math.atan2(rotm[2, 1], -rotm[2, 0])
    else:
        # 짐벌락 근접 구간: A와 C를 유일하게 분리할 수 없으므로
        # C=0으로 고정하고 A만으로 표현한다.
        alpha = math.atan2(rotm[1, 0], rotm[0, 0])
        gamma = 0.0

    return [
        math.degrees(alpha),
        math.degrees(beta),
        math.degrees(gamma),
    ]


def pose_drift(
    current_pose: np.ndarray,
    reference_pose: np.ndarray,
) -> Tuple[float, float]:
    position_drift = vector_norm(current_pose[:3] - reference_pose[:3])

    orientation_difference = np.asarray(
        [
            wrapped_angle_difference_deg(
                current_pose[index],
                reference_pose[index],
            )
            for index in range(3, 6)
        ],
        dtype=float,
    )

    orientation_drift = vector_norm(orientation_difference)

    return position_drift, orientation_drift


def trend_slope(history: deque) -> float:
    if len(history) < 3:
        return 0.0

    times = np.asarray([item[0] for item in history], dtype=float)
    values = np.asarray([item[1] for item in history], dtype=float)

    times = times - times[0]
    centered_times = times - np.mean(times)
    denominator = float(np.sum(np.square(centered_times)))

    if denominator < 1.0e-12:
        return 0.0

    numerator = float(
        np.sum(centered_times * (values - np.mean(values)))
    )

    return numerator / denominator


def finite_text(value: float, fmt: str = ".2f", fallback: str = "--") -> str:
    if not math.isfinite(value):
        return fallback
    return format(value, fmt)


# =============================================================================
# ROS/센서 백엔드
# =============================================================================

class PlatePositionBackend:
    def __init__(
        self,
        node,
        dsr_module,
        command_queue: queue.Queue,
        ui_queue: queue.Queue,
    ) -> None:
        self.node = node
        self.dsr = dsr_module
        self.command_queue = command_queue
        self.ui_queue = ui_queue

        self.feature_publisher = node.create_publisher(
            Float64MultiArray,
            FEATURE_TOPIC,
            10,
        )
        self.status_publisher = node.create_publisher(
            String,
            STATUS_TOPIC,
            10,
        )
        self.command_subscriber = node.create_subscription(
            String,
            COMMAND_TOPIC,
            self.ros_command_callback,
            10,
        )

        self.running = True
        self.monitor_enabled = False
        self.current_label = "unlabeled"

        # --- 1차 신호: TOOL 좌표계 기준 wrench (자코비안 변환됨, get_tool_force) ---
        self.empty_wrench: Optional[Measurement] = None
        self.center_wrench: Optional[Measurement] = None
        self.reference_pose: Optional[np.ndarray] = None

        self.noise_sigma: Optional[np.ndarray] = None
        self.center_threshold_z = MIN_CENTER_THRESHOLD_Z
        self.object_load_delta_scale = math.nan

        # --- 진단/로그 전용: raw 관절 토크 (더 이상 판정/회귀에는 쓰지 않음) ---
        self.empty_external: Optional[Measurement] = None
        self.empty_joint: Optional[Measurement] = None
        self.center_external: Optional[Measurement] = None
        self.center_joint: Optional[Measurement] = None

        self.direction_points: Dict[str, Dict[str, Any]] = {}
        self.position_model: Optional[PositionModel] = None

        self.filtered_wrench: Optional[np.ndarray] = None
        self.filtered_wrench_derivative: Optional[np.ndarray] = None
        self.previous_filtered_wrench: Optional[np.ndarray] = None
        self.previous_time: Optional[float] = None

        self.score_history: deque = deque()
        self.center_latched = True
        self.center_enter_count = 0
        self.center_exit_count = 0

        self.csv_file = None
        self.csv_writer = None
        self.csv_path: Optional[Path] = None
        self.model_path: Optional[Path] = None

        # --- 연속 균형 제어 (ball-on-plate) ---
        self.reference_rotm: Optional[np.ndarray] = None  # capture_empty에서 저장

        self.balance_enabled = False
        self.balance_dry_run = not ENABLE_REAL_MOTION

        self.filtered_balance_position: Optional[np.ndarray] = None
        self.filtered_balance_velocity: Optional[np.ndarray] = None
        self.previous_filtered_balance_position: Optional[np.ndarray] = None
        self.previous_balance_time: Optional[float] = None

        self.current_tilt_deg = np.zeros(2, dtype=float)  # [tilt_y, tilt_z]
        self.balance_radius_history: deque = deque()  # (time, radius_mm)

    # -------------------------------------------------------------------------
    # UI 전달
    # -------------------------------------------------------------------------

    def send_ui(self, event: str, **payload: Any) -> None:
        self.ui_queue.put(
            {
                "event": event,
                **payload,
            }
        )

    def send_log(self, message: str) -> None:
        self.send_ui(
            "log",
            message=message,
        )

    def send_reference_state(self) -> None:
        self.send_ui(
            "reference_state",
            empty_ready=self.empty_wrench is not None,
            center_ready=self.center_wrench is not None,
            direction_points=list(self.direction_points.keys()),
            model_ready=self.position_model is not None,
            monitor_enabled=self.monitor_enabled,
            center_threshold_z=self.center_threshold_z,
            balance_enabled=self.balance_enabled,
            balance_dry_run=self.balance_dry_run,
        )

    # -------------------------------------------------------------------------
    # ROS 명령
    # -------------------------------------------------------------------------

    def ros_command_callback(self, message: String) -> None:
        command = message.data.strip()
        lower = command.lower()

        if lower in ("stop", "quit", "exit"):
            self.command_queue.put(("shutdown", None))

        elif lower == "pause":
            self.command_queue.put(("pause_monitor", None))

        elif lower == "resume":
            self.command_queue.put(("start_monitor", None))

        elif lower.startswith("label="):
            self.command_queue.put(
                ("set_label", command.split("=", 1)[1].strip())
            )

        elif lower.startswith("label:"):
            self.command_queue.put(
                ("set_label", command.split(":", 1)[1].strip())
            )

    # -------------------------------------------------------------------------
    # 로봇 API
    # -------------------------------------------------------------------------

    def get_external_torque(self) -> np.ndarray:
        """진단/로그 전용. 판정/회귀에는 사용하지 않는다."""
        return to_fixed_array(
            self.dsr.get_external_torque(),
            6,
        )

    def get_joint_torque(self) -> np.ndarray:
        """진단/로그 전용. 판정/회귀에는 사용하지 않는다."""
        return to_fixed_array(
            self.dsr.get_joint_torque(),
            6,
        )

    def get_tool_wrench_tool(self) -> np.ndarray:
        """
        TOOL 좌표계 기준 Cartesian 힘/모멘트 [Fx, Fy, Fz, Mx, My, Mz].
        컨트롤러가 현재 자코비안으로 관절 외력 토크를 변환해서 반환한다
        (Doosan 프로그래밍 매뉴얼 3.1.9 get_tool_force(ref) 참조).
        이 값이 위치 판정/회귀의 1차 입력이다.
        """
        try:
            value = self.dsr.get_tool_force(ref=self.dsr.DR_TOOL)
        except TypeError:
            value = self.dsr.get_tool_force(self.dsr.DR_TOOL)

        return to_fixed_array(value, 6)

    def get_current_rotm_base(self) -> np.ndarray:
        """BASE 좌표계 기준 현재 툴 회전행렬(3x3). 균형 제어의 기울기
        보정(corrected_wrench_for_tilt)에 사용한다."""
        try:
            value = self.dsr.get_current_rotm(ref=self.dsr.DR_BASE)
        except TypeError:
            value = self.dsr.get_current_rotm(self.dsr.DR_BASE)

        return np.asarray(value, dtype=float).reshape(3, 3)

    def get_current_posj(self) -> np.ndarray:
        return to_fixed_array(
            self.dsr.get_current_posj(),
            6,
        )

    def get_current_velj(self) -> np.ndarray:
        return to_fixed_array(
            self.dsr.get_current_velj(),
            6,
        )

    def get_current_posx_base(self) -> np.ndarray:
        try:
            value = self.dsr.get_current_posx(ref=self.dsr.DR_BASE)
        except TypeError:
            value = self.dsr.get_current_posx(self.dsr.DR_BASE)

        return to_fixed_array(value, 6)

    def get_current_velx_base(self) -> np.ndarray:
        try:
            value = self.dsr.get_current_velx(ref=self.dsr.DR_BASE)
        except TypeError:
            value = self.dsr.get_current_velx(self.dsr.DR_BASE)

        return to_fixed_array(value, 6)

    def read_robot_state(self) -> Dict[str, np.ndarray]:
        return {
            "tool_wrench": self.get_tool_wrench_tool(),
            "external_torque": self.get_external_torque(),   # 진단용
            "joint_torque": self.get_joint_torque(),          # 진단용
            "joint_position": self.get_current_posj(),
            "joint_velocity": self.get_current_velj(),
            "tcp_pose": self.get_current_posx_base(),
            "tcp_velocity": self.get_current_velx_base(),
        }

    # -------------------------------------------------------------------------
    # 측정
    # -------------------------------------------------------------------------

    def collect_measurement(
        self,
        duration_sec: float,
        title: str,
    ) -> Dict[str, Measurement]:
        sample_count = max(
            5,
            int(round(duration_sec * SAMPLE_HZ)),
        )

        wrench_samples = []
        external_samples = []
        joint_samples = []

        self.send_ui(
            "measurement_started",
            title=title,
            total=sample_count,
        )
        self.send_log(title)

        for index in range(sample_count):
            if not self.running:
                raise RuntimeError("프로그램 종료 요청")

            loop_start = time.monotonic()

            rclpy.spin_once(
                self.node,
                timeout_sec=0.0,
            )

            wrench_samples.append(self.get_tool_wrench_tool())
            external_samples.append(self.get_external_torque())
            joint_samples.append(self.get_joint_torque())

            self.send_ui(
                "measurement_progress",
                current=index + 1,
                total=sample_count,
            )

            remaining = (
                SAMPLE_PERIOD_SEC
                - (time.monotonic() - loop_start)
            )

            if remaining > 0.0:
                time.sleep(remaining)

        wrench_array = np.asarray(wrench_samples, dtype=float)
        external_array = np.asarray(external_samples, dtype=float)
        joint_array = np.asarray(joint_samples, dtype=float)

        result = {
            "wrench": Measurement(
                mean=robust_mean(wrench_array),
                std=sample_std(wrench_array),
                samples=wrench_array,
            ),
            "external": Measurement(
                mean=robust_mean(external_array),
                std=sample_std(external_array),
                samples=external_array,
            ),
            "joint": Measurement(
                mean=robust_mean(joint_array),
                std=sample_std(joint_array),
                samples=joint_array,
            ),
        }

        self.send_ui("measurement_finished")

        return result

    def capture_empty(self) -> None:
        self.monitor_enabled = False

        measurements = self.collect_measurement(
            BASELINE_DURATION_SEC,
            "빈 판 tool wrench(자코비안 변환) / 관절 토크 측정",
        )

        self.empty_wrench = measurements["wrench"]
        self.empty_external = measurements["external"]
        self.empty_joint = measurements["joint"]

        self.reference_pose = self.get_current_posx_base()
        self.reference_rotm = self.get_current_rotm_base()

        self.center_wrench = None
        self.center_external = None
        self.center_joint = None
        self.noise_sigma = None
        self.direction_points.clear()
        self.position_model = None
        self.reset_filters()

        # 새 기준을 잡았으므로 진행 중이던 균형 제어는 반드시 정지한다.
        self.stop_balance_control(reason="빈 판 재측정으로 기준이 갱신됨")

        self.send_log(
            "빈 판 tool wrench 평균 [Fx,Fy,Fz,Mx,My,Mz]: "
            + np.array2string(
                self.empty_wrench.mean,
                precision=7,
            )
        )
        self.send_log(
            "빈 판 tool wrench 표준편차: "
            + np.array2string(
                self.empty_wrench.std,
                precision=7,
            )
        )
        self.send_log(
            "기준 TCP pose: "
            + np.array2string(
                self.reference_pose,
                precision=5,
            )
        )

        self.send_ui(
            "empty_captured",
            mean=self.empty_wrench.mean.tolist(),
            std=self.empty_wrench.std.tolist(),
            pose=self.reference_pose.tolist(),
        )
        self.send_reference_state()

    def capture_center(self) -> None:
        if self.empty_wrench is None:
            raise RuntimeError("먼저 빈 판 기준을 측정하십시오.")

        self.monitor_enabled = False

        measurements = self.collect_measurement(
            CENTER_REFERENCE_DURATION_SEC,
            "물체 중심 위치 tool wrench(자코비안 변환) / 관절 토크 측정",
        )

        self.center_wrench = measurements["wrench"]
        self.center_external = measurements["external"]
        self.center_joint = measurements["joint"]

        empty_delta = (
            self.center_wrench.mean
            - self.empty_wrench.mean
        )

        # 힘(N)/모멘트(Nm) 단위가 섞여 있으므로 노이즈 바닥값으로 나눈
        # 무차원 스케일로 유무를 판단한다.
        self.object_load_delta_scale = vector_norm(
            empty_delta / TOOL_WRENCH_NOISE_FLOOR
        )

        if self.object_load_delta_scale < MIN_OBJECT_LOAD_DELTA_SCALE:
            raise RuntimeError(
                "빈 판 대비 물체 하중 변화가 너무 작습니다. "
                f"scale={self.object_load_delta_scale:.2f} "
                f"(기준 {MIN_OBJECT_LOAD_DELTA_SCALE:.2f})"
            )

        self.noise_sigma = np.maximum.reduce(
            [
                self.empty_wrench.std,
                self.center_wrench.std,
                TOOL_WRENCH_NOISE_FLOOR,
            ]
        )

        center_residual_z_norms = np.linalg.norm(
            (
                self.center_wrench.samples
                - self.center_wrench.mean
            )
            / self.noise_sigma,
            axis=1,
        )

        center_noise_percentile = float(
            np.percentile(
                center_residual_z_norms,
                95.0,
            )
        )

        self.center_threshold_z = max(
            MIN_CENTER_THRESHOLD_Z,
            center_noise_percentile * CENTER_THRESHOLD_MARGIN,
        )

        self.direction_points.clear()
        self.position_model = None
        self.reset_filters()
        self.center_latched = True
        self.center_enter_count = 0
        self.center_exit_count = 0

        self.send_log(
            "중심 tool wrench 평균: "
            + np.array2string(
                self.center_wrench.mean,
                precision=7,
            )
        )
        self.send_log(
            f"빈 판 대비 물체 하중 scale: "
            f"{self.object_load_delta_scale:.2f} (노이즈 바닥값 배수)"
        )
        self.send_log(
            "축별 noise sigma [Fx,Fy,Fz,Mx,My,Mz]: "
            + np.array2string(
                self.noise_sigma,
                precision=6,
            )
        )
        self.send_log(
            f"중심 허용 z-norm: {self.center_threshold_z:.3f}"
        )

        self.send_ui(
            "center_captured",
            mean=self.center_wrench.mean.tolist(),
            std=self.center_wrench.std.tolist(),
            noise_sigma=self.noise_sigma.tolist(),
            load_scale=self.object_load_delta_scale,
            center_threshold_z=self.center_threshold_z,
        )
        self.send_reference_state()

    def capture_direction(
        self,
        name: str,
        y_mm: float,
        z_mm: float,
        description: str,
    ) -> None:
        if self.center_wrench is None or self.noise_sigma is None:
            raise RuntimeError("먼저 중심 기준을 측정하십시오.")

        self.monitor_enabled = False

        measurements = self.collect_measurement(
            DIRECTION_REFERENCE_DURATION_SEC,
            f"{name} 위치 tool wrench(자코비안 변환) 측정",
        )

        wrench = measurements["wrench"]

        center_error = (
            wrench.mean
            - self.center_wrench.mean
        )
        center_error_z = (
            center_error
            / self.noise_sigma
        )
        center_error_z_norm = vector_norm(center_error_z)

        self.direction_points[name] = {
            "name": name,
            "y_mm": y_mm,
            "z_mm": z_mm,
            "description": description,
            "wrench": wrench,
            "center_error": center_error,
            "center_error_z": center_error_z,
            "center_error_z_norm": center_error_z_norm,
        }

        self.position_model = None

        self.send_log(
            f"{name}: center error norm="
            f"{vector_norm(center_error):.5f}, "
            f"z-norm={center_error_z_norm:.3f}"
        )
        self.send_log(
            f"{name}: dWrench="
            + np.array2string(
                center_error,
                precision=7,
            )
        )

        self.send_ui(
            "direction_captured",
            name=name,
            center_error=center_error.tolist(),
            center_error_z=center_error_z.tolist(),
            center_error_z_norm=center_error_z_norm,
        )
        self.send_reference_state()

    # -------------------------------------------------------------------------
    # 위치 모델
    # -------------------------------------------------------------------------

    def fit_position_model(self) -> None:
        required = {
            "Y_PLUS",
            "Y_MINUS",
            "Z_PLUS",
            "Z_MINUS",
        }

        missing = required - set(self.direction_points.keys())

        if missing:
            raise RuntimeError(
                "다음 방향 보정이 누락됐습니다: "
                + ", ".join(sorted(missing))
            )

        feature_rows = []
        target_rows = []

        calibration_points: Dict[
            str,
            Dict[str, Any],
        ] = {}

        for sample in self.center_wrench.samples:
            normalized = (
                sample
                - self.center_wrench.mean
            ) / self.noise_sigma

            feature_rows.append(
                np.concatenate(
                    [
                        normalized,
                        np.ones(1, dtype=float),
                    ]
                )
            )
            target_rows.append([0.0, 0.0])

        calibration_points["CENTER"] = {
            "y_mm": 0.0,
            "z_mm": 0.0,
            "wrench_mean": self.center_wrench.mean.tolist(),
            "center_error_z_norm": 0.0,
        }

        edge_z_norms = []

        for name in (
            "Y_PLUS",
            "Y_MINUS",
            "Z_PLUS",
            "Z_MINUS",
        ):
            point = self.direction_points[name]

            for sample in point["wrench"].samples:
                normalized = (
                    sample
                    - self.center_wrench.mean
                ) / self.noise_sigma

                feature_rows.append(
                    np.concatenate(
                        [
                            normalized,
                            np.ones(1, dtype=float),
                        ]
                    )
                )
                target_rows.append(
                    [
                        point["y_mm"],
                        point["z_mm"],
                    ]
                )

            calibration_points[name] = {
                "y_mm": point["y_mm"],
                "z_mm": point["z_mm"],
                "description": point["description"],
                "wrench_mean": point["wrench"].mean.tolist(),
                "wrench_std": point["wrench"].std.tolist(),
                "center_error": point["center_error"].tolist(),
                "center_error_z": point["center_error_z"].tolist(),
                "center_error_z_norm": point["center_error_z_norm"],
            }

            edge_z_norms.append(
                point["center_error_z_norm"]
            )

        matrix_x = np.asarray(
            feature_rows,
            dtype=float,
        )
        matrix_y = np.asarray(
            target_rows,
            dtype=float,
        )

        regularization = np.eye(
            matrix_x.shape[1],
            dtype=float,
        )
        regularization[-1, -1] = 0.01

        normal_matrix = (
            matrix_x.T @ matrix_x
            + RIDGE_LAMBDA * regularization
        )

        coefficients = np.linalg.solve(
            normal_matrix,
            matrix_x.T @ matrix_y,
        )

        predictions = matrix_x @ coefficients

        rmse = float(
            np.sqrt(
                np.mean(
                    np.sum(
                        np.square(
                            predictions - matrix_y
                        ),
                        axis=1,
                    )
                )
            )
        )

        singular_values = np.linalg.svd(
            matrix_x,
            compute_uv=False,
        )

        if singular_values[-1] <= 1.0e-12:
            condition_number = math.inf
        else:
            condition_number = float(
                singular_values[0]
                / singular_values[-1]
            )

        edge_reference_z = float(
            np.median(
                np.asarray(
                    edge_z_norms,
                    dtype=float,
                )
            )
        )

        self.position_model = PositionModel(
            coefficients=coefficients,
            calibration_rmse_mm=rmse,
            calibration_points=calibration_points,
            edge_reference_z=edge_reference_z,
            condition_number=condition_number,
        )

        self.send_log(
            f"위치 모델 생성 완료: RMSE={rmse:.2f} mm, "
            f"condition={condition_number:.2f}, "
            f"edge z={edge_reference_z:.2f}"
        )

        if rmse > MAX_POSITION_MODEL_RMSE_MM:
            self.send_log(
                "[경고] 위치 회귀 RMSE가 큽니다. "
                "방향 보정 위치와 손 접촉 상태를 확인하십시오."
            )

        self.send_ui(
            "model_built",
            rmse_mm=rmse,
            condition_number=condition_number,
            edge_reference_z=edge_reference_z,
            coefficients=coefficients.tolist(),
        )

        self.save_model()
        self.send_reference_state()

    # -------------------------------------------------------------------------
    # 필터/상태
    # -------------------------------------------------------------------------

    def reset_filters(self) -> None:
        self.filtered_wrench = None
        self.filtered_wrench_derivative = None
        self.previous_filtered_wrench = None
        self.previous_time = None
        self.score_history.clear()

    def update_center_latch(self, center_error_z_norm: float) -> bool:
        enter_threshold = (
            self.center_threshold_z
            * CENTER_ENTER_RATIO
        )
        exit_threshold = (
            self.center_threshold_z
            * CENTER_EXIT_RATIO
        )

        if self.center_latched:
            if center_error_z_norm > exit_threshold:
                self.center_exit_count += 1
            else:
                self.center_exit_count = 0

            if self.center_exit_count >= CENTER_CONFIRM_CYCLES:
                self.center_latched = False
                self.center_exit_count = 0
                self.center_enter_count = 0

        else:
            if center_error_z_norm < enter_threshold:
                self.center_enter_count += 1
            else:
                self.center_enter_count = 0

            if self.center_enter_count >= CENTER_CONFIRM_CYCLES:
                self.center_latched = True
                self.center_enter_count = 0
                self.center_exit_count = 0

        return self.center_latched

    def estimate_position(
        self,
        center_error_z: np.ndarray,
    ) -> Tuple[float, float, float, float, str]:
        if self.position_model is None:
            return (
                math.nan,
                math.nan,
                math.nan,
                math.nan,
                "DIRECTION_NOT_CALIBRATED",
            )

        feature = np.concatenate(
            [
                center_error_z,
                np.ones(1, dtype=float),
            ]
        )

        estimated = (
            feature
            @ self.position_model.coefficients
        )

        estimated_y = float(estimated[0])
        estimated_z = float(estimated[1])
        estimated_radius = math.hypot(
            estimated_y,
            estimated_z,
        )
        estimated_angle = math.degrees(
            math.atan2(
                estimated_z,
                estimated_y,
            )
        )

        y_hint = ""
        z_hint = ""

        if abs(estimated_y) >= 5.0:
            y_hint = (
                "-Y"
                if estimated_y > 0.0
                else "+Y"
            )

        if abs(estimated_z) >= 5.0:
            z_hint = (
                "-Z"
                if estimated_z > 0.0
                else "+Z"
            )

        parts = [
            part
            for part in (y_hint, z_hint)
            if part
        ]

        move_hint = (
            "HOLD_CENTER"
            if not parts
            else "MOVE_" + "_".join(parts)
        )

        return (
            estimated_y,
            estimated_z,
            estimated_radius,
            estimated_angle,
            move_hint,
        )

    # -------------------------------------------------------------------------
    # 연속 균형 제어 (ball-on-plate balancing)
    # -------------------------------------------------------------------------

    def corrected_wrench_for_tilt(
        self,
        raw_wrench: np.ndarray,
    ) -> np.ndarray:
        """
        현재 자세가 reference_pose(캘리브레이션 시점, 대개 수평)에서
        얼마나 회전해 있는지 알고 있으므로, 측정된 wrench를 "마치
        reference 자세에서 측정한 것처럼" 역회전시켜 되돌린다.

        R_correction = R_ref^T @ R_current

        (R_ref = R_current 이면, 즉 기울이지 않았으면 correction은 항등행렬이라
        원본 wrench와 동일하다.)

        force/moment는 각각 3차원 벡터로서 순수 회전에 대해 동일하게 변환된다
        (원점 이동이 없는 순수 회전이므로 모멘트도 힘과 같은 방식으로 변환).

        주의: 이 보정은 "우리가 스스로 명령한, 정확히 아는 회전"에 대해서만
        유효하다. 공이 실제로 굴러가며 생기는 관성력/마찰력은 이 보정으로
        제거되지 않고 잔차 노이즈로 남는다.
        """
        if self.reference_rotm is None:
            return raw_wrench

        current_rotm = self.get_current_rotm_base()
        correction = self.reference_rotm.T @ current_rotm

        force = correction @ raw_wrench[0:3]
        moment = correction @ raw_wrench[3:6]

        return np.concatenate([force, moment])

    def apply_tilt_command(
        self,
        tilt_y_deg: float,
        tilt_z_deg: float,
    ) -> None:
        """
        reference 자세를 기준으로 Tool Y축 회전(tilt_y_deg), Tool Z축 회전
        (tilt_z_deg)만큼 기울인 절대 목표 자세를 계산해서 amovel로 보낸다.

        판은 Tool의 Y-Z 평면에 놓여 있고, reference 자세에서 Tool X축이
        중력 반대 방향(수평 상태)이라고 가정한다(캘리브레이션 시 Y_PLUS/
        Z_PLUS 방향 정의와 일치). 이 가정 하에서 수치 미분으로 확인한 결과:
          - Tool Z축 회전(tilt_z) 각도가 커지면 중력의 판 평면 Y성분이 커짐
          - Tool Y축 회전(tilt_y) 각도가 커지면 중력의 판 평면 Z성분이 작아짐
        이 관계를 바탕으로 balance_control_step()의 PD 제어 부호
        (BALANCE_TILT_Y_GAIN_SIGN, BALANCE_TILT_Z_GAIN_SIGN)를 정했다.
        판 장착 방향이나 축 정의가 이 가정과 다르면 그 두 상수만 뒤집으면
        되도록 설계했다. 그래도 실제 로봇에서 저속으로 반드시 재검증하라.

        ENABLE_REAL_MOTION=False(기본값)인 동안에는 계산만 하고 실제
        모션 명령은 보내지 않는다.
        """
        if self.reference_rotm is None or self.reference_pose is None:
            return

        tilt_rotm = (
            rotation_about_y_deg(tilt_y_deg)
            @ rotation_about_z_deg(tilt_z_deg)
        )
        target_rotm = self.reference_rotm @ tilt_rotm
        target_eul = zyz_euler_deg_from_rotation(target_rotm)

        target_pose = list(self.reference_pose[0:3]) + list(target_eul)

        if self.balance_dry_run:
            # 안전 기본값: 실제 로봇에는 아무 것도 보내지 않는다.
            return

        try:
            self.dsr.amovel(
                target_pose,
                vel=[BALANCE_LINEAR_VEL_MM_S, BALANCE_VELOCITY_DEG_S],
                acc=[BALANCE_LINEAR_ACC_MM_S2, BALANCE_ACCEL_DEG_S2],
                ref=self.dsr.DR_BASE,
                mod=self.dsr.DR_MV_MOD_ABS,
                ra=self.dsr.DR_MV_RA_OVERRIDE,
            )
        except TypeError:
            self.dsr.amovel(target_pose, ref=self.dsr.DR_BASE)

    def balance_control_step(
        self,
        raw: Dict[str, np.ndarray],
        now_monotonic: float,
    ) -> Dict[str, Any]:
        """한 제어 주기 실행: 위치 추정(기울기 보정 포함) -> PD 제어 ->
        안전 검사 -> 모션 명령. 실패/중단 사유는 반환값의 "reason"에 담는다."""

        corrected = self.corrected_wrench_for_tilt(raw["tool_wrench"])

        center_error = corrected - self.center_wrench.mean
        center_error_z = center_error / self.noise_sigma

        (
            estimated_y,
            estimated_z,
            _estimated_radius,
            _estimated_angle,
            _move_hint,
        ) = self.estimate_position(center_error_z)

        position = np.array([estimated_y, estimated_z], dtype=float)

        if not np.all(np.isfinite(position)):
            return {
                "ok": False,
                "reason": "위치 추정 불가 (4방향 위치 모델 필요)",
            }

        self.filtered_balance_position = ema_array(
            position,
            self.filtered_balance_position,
            BALANCE_POSITION_EMA_ALPHA,
        )

        if (
            self.previous_balance_time is not None
            and self.previous_filtered_balance_position is not None
        ):
            dt = now_monotonic - self.previous_balance_time
        else:
            dt = math.nan

        if math.isfinite(dt) and 1.0e-3 < dt < 1.0:
            velocity_raw = (
                self.filtered_balance_position
                - self.previous_filtered_balance_position
            ) / dt
        else:
            velocity_raw = np.zeros(2, dtype=float)

        self.filtered_balance_velocity = ema_array(
            velocity_raw,
            self.filtered_balance_velocity,
            BALANCE_VELOCITY_EMA_ALPHA,
        )

        self.previous_filtered_balance_position = (
            self.filtered_balance_position.copy()
        )
        self.previous_balance_time = now_monotonic

        y_est, z_est = self.filtered_balance_position.tolist()
        y_vel, z_vel = self.filtered_balance_velocity.tolist()
        radius = math.hypot(y_est, z_est)

        self.balance_radius_history.append((now_monotonic, radius))

        while (
            self.balance_radius_history
            and now_monotonic
            - self.balance_radius_history[0][0]
            > BALANCE_DIVERGENCE_WINDOW_SEC
        ):
            self.balance_radius_history.popleft()

        # ---- 안전 검사 1: 가장자리 이탈 ----
        if radius > BALANCE_ABORT_RADIUS_MM:
            return {
                "ok": False,
                "reason": (
                    f"공이 가장자리 근처로 이탈 추정 "
                    f"({radius:.1f}mm > {BALANCE_ABORT_RADIUS_MM:.0f}mm)"
                ),
                "estimated_y_mm": y_est,
                "estimated_z_mm": z_est,
                "radius_mm": radius,
            }

        # ---- 안전 검사 2: 발산(부호/게인 오류 의심) ----
        # 최근 BALANCE_DIVERGENCE_WINDOW_SEC초 동안의 반경 변화 추세(선형회귀
        # 기울기)가 지속적으로 양(+)이고 기준치를 넘으면 발산으로 판단한다.
        diverging = (
            len(self.balance_radius_history) >= BALANCE_DIVERGENCE_MIN_SAMPLES
            and trend_slope(self.balance_radius_history)
            > BALANCE_DIVERGENCE_SLOPE_MM_S
        )

        if diverging:
            return {
                "ok": False,
                "reason": (
                    "오차가 계속 커지고 있어 발산으로 판단됨. "
                    "부호(BALANCE 제어 방정식) 또는 게인을 재점검하십시오."
                ),
                "estimated_y_mm": y_est,
                "estimated_z_mm": z_est,
                "radius_mm": radius,
            }

        # ---- PD 제어 ----
        # 부호 유도 (수치 미분으로 검증됨, reference_rotm=현재자세일 때 기준):
        #   d(g_tool_Y)/d(tilt_z) > 0   ->  tilt_z가 커지면 공은 +Y로 가속됨
        #   d(g_tool_Z)/d(tilt_y) < 0   ->  tilt_y가 커지면 공은 -Z로 가속됨
        # 따라서 z_est>0(공이 +Z쪽)일 때 되돌리려면 tilt_y>0이 필요하고,
        # y_est>0(공이 +Y쪽)일 때 되돌리려면 tilt_z<0이 필요하다.
        # 다만 이 유도는 reference 자세가 "판이 수평, Tool X가 중력 반대 방향"
        # 이라는 가정에 근거한다. 실제 로봇의 그립 방향/축 정의가 이와 다르면
        # 아래 BALANCE_TILT_*_GAIN_SIGN 값을 실기에서 저속으로 뒤집어 확인하라.
        tilt_y_cmd = BALANCE_TILT_Y_GAIN_SIGN * (
            BALANCE_KP_DEG_PER_MM * z_est
            + BALANCE_KD_DEG_PER_MM_S * z_vel
        )
        tilt_z_cmd = BALANCE_TILT_Z_GAIN_SIGN * (
            BALANCE_KP_DEG_PER_MM * y_est
            + BALANCE_KD_DEG_PER_MM_S * y_vel
        )

        tilt_y_cmd = float(np.clip(tilt_y_cmd, -MAX_TILT_DEG, MAX_TILT_DEG))
        tilt_z_cmd = float(np.clip(tilt_z_cmd, -MAX_TILT_DEG, MAX_TILT_DEG))

        max_step = MAX_TILT_RATE_DEG_S * SAMPLE_PERIOD_SEC

        tilt_y_cmd = float(
            np.clip(
                tilt_y_cmd,
                self.current_tilt_deg[0] - max_step,
                self.current_tilt_deg[0] + max_step,
            )
        )
        tilt_z_cmd = float(
            np.clip(
                tilt_z_cmd,
                self.current_tilt_deg[1] - max_step,
                self.current_tilt_deg[1] + max_step,
            )
        )

        self.current_tilt_deg = np.array(
            [tilt_y_cmd, tilt_z_cmd],
            dtype=float,
        )

        self.apply_tilt_command(tilt_y_cmd, tilt_z_cmd)

        return {
            "ok": True,
            "estimated_y_mm": y_est,
            "estimated_z_mm": z_est,
            "velocity_y_mm_s": y_vel,
            "velocity_z_mm_s": z_vel,
            "radius_mm": radius,
            "tilt_y_deg": tilt_y_cmd,
            "tilt_z_deg": tilt_z_cmd,
            "dry_run": self.balance_dry_run,
        }

    def start_balance_control(self) -> None:
        if self.position_model is None:
            raise RuntimeError(
                "먼저 4방향 위치 모델을 생성하십시오 "
                "(균형 제어는 방향 보정이 필수입니다)."
            )

        if self.reference_rotm is None or self.reference_pose is None:
            raise RuntimeError("먼저 빈 판 기준을 측정하십시오.")

        current_pose = self.get_current_posx_base()
        position_drift, orientation_drift = pose_drift(
            current_pose,
            self.reference_pose,
        )

        if (
            position_drift > MAX_TCP_POSITION_DRIFT_MM
            or orientation_drift > MAX_TCP_ORIENTATION_DRIFT_DEG
        ):
            raise RuntimeError(
                "현재 로봇 자세가 캘리브레이션 기준 자세에서 벗어나 있습니다. "
                f"위치 drift={position_drift:.2f}mm, "
                f"자세 drift={orientation_drift:.2f}deg. "
                "균형 제어를 시작하려면 먼저 기준 자세로 복귀하십시오."
            )

        self.filtered_balance_position = None
        self.filtered_balance_velocity = None
        self.previous_filtered_balance_position = None
        self.previous_balance_time = None
        self.current_tilt_deg = np.zeros(2, dtype=float)
        self.balance_radius_history.clear()

        self.balance_enabled = True

        mode_text = (
            "DRY-RUN (모션 명령 전송 안 함)"
            if self.balance_dry_run
            else "REAL MOTION (실제 로봇 이동함)"
        )
        self.send_log(f"연속 균형 제어 시작 [{mode_text}]")
        self.send_reference_state()

    def stop_balance_control(self, reason: str = "") -> None:
        was_enabled = self.balance_enabled
        self.balance_enabled = False

        if was_enabled:
            if reason:
                self.send_log(f"균형 제어 중단: {reason}")
            else:
                self.send_log("균형 제어 정지")

            # 중단 시 항상 수평(기준 자세)으로 복귀를 시도한다.
            self.current_tilt_deg = np.zeros(2, dtype=float)
            self.apply_tilt_command(0.0, 0.0)

            self.send_reference_state()

    def build_state(
        self,
        raw: Dict[str, np.ndarray],
        now_monotonic: float,
    ) -> Dict[str, Any]:
        wrench_raw = raw["tool_wrench"]

        self.filtered_wrench = ema_array(
            wrench_raw,
            self.filtered_wrench,
            WRENCH_EMA_ALPHA,
        )

        if (
            self.previous_time is not None
            and self.previous_filtered_wrench is not None
        ):
            dt = (
                now_monotonic
                - self.previous_time
            )
        else:
            dt = math.nan

        if math.isfinite(dt) and 1.0e-4 < dt < 1.0:
            wrench_derivative_raw = (
                self.filtered_wrench
                - self.previous_filtered_wrench
            ) / dt
        else:
            wrench_derivative_raw = np.zeros(
                6,
                dtype=float,
            )

        self.filtered_wrench_derivative = ema_array(
            wrench_derivative_raw,
            self.filtered_wrench_derivative,
            DERIVATIVE_EMA_ALPHA,
        )

        self.previous_filtered_wrench = self.filtered_wrench.copy()
        self.previous_time = now_monotonic

        empty_delta = (
            self.filtered_wrench
            - self.empty_wrench.mean
        )
        center_error = (
            self.filtered_wrench
            - self.center_wrench.mean
        )
        center_error_z = (
            center_error
            / self.noise_sigma
        )

        empty_delta_scale = vector_norm(
            empty_delta / TOOL_WRENCH_NOISE_FLOOR
        )
        center_error_norm = vector_norm(center_error)
        center_error_z_norm = vector_norm(center_error_z)

        deviation_index = (
            center_error_z_norm
            / max(
                self.center_threshold_z,
                1.0e-9,
            )
        )

        if self.position_model is not None:
            edge_index = (
                center_error_z_norm
                / max(
                    self.position_model.edge_reference_z,
                    1.0e-9,
                )
            )
        else:
            edge_index = math.nan

        self.score_history.append(
            (
                now_monotonic,
                center_error_z_norm,
            )
        )

        while (
            self.score_history
            and now_monotonic
            - self.score_history[0][0]
            > TREND_WINDOW_SEC
        ):
            self.score_history.popleft()

        trend_z_per_sec = trend_slope(
            self.score_history
        )

        (
            estimated_y,
            estimated_z,
            estimated_radius,
            estimated_angle,
            move_hint,
        ) = self.estimate_position(
            center_error_z
        )

        is_center = self.update_center_latch(
            center_error_z_norm
        )

        if is_center:
            center_state = "CENTER"
            movement_state = "HOLD"
            move_hint = "HOLD_CENTER"

        elif trend_z_per_sec < -TREND_MIN_ABS_Z_PER_SEC:
            center_state = "OFF_CENTER"
            movement_state = "TOWARD_CENTER"

        elif trend_z_per_sec > TREND_MIN_ABS_Z_PER_SEC:
            center_state = "OFF_CENTER"
            movement_state = "AWAY_FROM_CENTER"

        else:
            center_state = "OFF_CENTER"
            movement_state = "STABLE_OFF_CENTER"

        object_present_threshold = max(
            MIN_OBJECT_LOAD_DELTA_SCALE,
            self.object_load_delta_scale
            * OBJECT_PRESENT_RATIO,
        )

        object_present = (
            empty_delta_scale
            >= object_present_threshold
        )

        (
            tcp_position_drift,
            tcp_orientation_drift,
        ) = pose_drift(
            raw["tcp_pose"],
            self.reference_pose,
        )

        tcp_linear_speed = vector_norm(
            raw["tcp_velocity"][:3]
        )
        tcp_angular_speed = vector_norm(
            raw["tcp_velocity"][3:]
        )
        max_joint_speed = float(
            np.max(
                np.abs(
                    raw["joint_velocity"]
                )
            )
        )

        robot_stationary = (
            tcp_linear_speed
            <= MAX_TCP_LINEAR_SPEED_MM_S
            and tcp_angular_speed
            <= MAX_TCP_ANGULAR_SPEED_DEG_S
            and max_joint_speed
            <= MAX_JOINT_SPEED_DEG_S
        )

        pose_stable = (
            tcp_position_drift
            <= MAX_TCP_POSITION_DRIFT_MM
            and tcp_orientation_drift
            <= MAX_TCP_ORIENTATION_DRIFT_DEG
        )

        dominant_axis = int(
            np.argmax(
                np.abs(
                    center_error_z
                )
            )
        ) + 1
        dominant_axis_z = float(
            center_error_z[
                dominant_axis - 1
            ]
        )

        return {
            "wrench_raw": wrench_raw,
            "wrench_filtered": self.filtered_wrench.copy(),
            "wrench_empty_delta": empty_delta,
            "wrench_center_error": center_error,
            "wrench_center_error_z": center_error_z,
            "wrench_derivative": self.filtered_wrench_derivative.copy(),

            # 진단용 raw 값 (판정/회귀에는 사용하지 않음)
            "external_torque_raw": raw["external_torque"],
            "joint_torque_raw": raw["joint_torque"],

            "joint_position": raw["joint_position"],
            "joint_velocity": raw["joint_velocity"],
            "tcp_pose": raw["tcp_pose"],
            "tcp_velocity": raw["tcp_velocity"],

            "empty_delta_scale": empty_delta_scale,
            "center_error_nm": center_error_norm,
            "center_error_z": center_error_z_norm,
            "deviation_index": deviation_index,
            "edge_index": edge_index,
            "trend_z_per_sec": trend_z_per_sec,

            "estimated_y_mm": estimated_y,
            "estimated_z_mm": estimated_z,
            "estimated_radius_mm": estimated_radius,
            "estimated_angle_deg": estimated_angle,

            "center_state": center_state,
            "movement_state": movement_state,
            "move_hint": move_hint,

            "object_present": object_present,
            "robot_stationary": robot_stationary,
            "pose_stable": pose_stable,

            "dominant_axis": dominant_axis,
            "dominant_axis_z": dominant_axis_z,

            "tcp_position_drift_mm": tcp_position_drift,
            "tcp_orientation_drift_deg": tcp_orientation_drift,
            "tcp_linear_speed_mm_s": tcp_linear_speed,
            "tcp_angular_speed_deg_s": tcp_angular_speed,
            "max_joint_speed_deg_s": max_joint_speed,
        }

    # -------------------------------------------------------------------------
    # ROS 발행
    # -------------------------------------------------------------------------

    def publish_features(self, state: Dict[str, Any]) -> None:
        values = np.concatenate(
            [
                state["wrench_raw"],
                state["wrench_empty_delta"],
                state["wrench_center_error"],
                state["wrench_center_error_z"],
                state["wrench_derivative"],

                state["external_torque_raw"],
                state["joint_torque_raw"],

                state["joint_position"],
                state["joint_velocity"],
                state["tcp_pose"],
                state["tcp_velocity"],

                np.asarray(
                    [
                        state["empty_delta_scale"],
                        state["center_error_nm"],
                        state["center_error_z"],
                        state["deviation_index"],
                        state["edge_index"],
                        state["trend_z_per_sec"],

                        state["estimated_y_mm"],
                        state["estimated_z_mm"],
                        state["estimated_radius_mm"],
                        state["estimated_angle_deg"],

                        float(state["object_present"]),
                        float(state["robot_stationary"]),
                        float(state["pose_stable"]),
                        float(self.position_model is not None),
                    ],
                    dtype=float,
                ),
            ]
        )

        message = Float64MultiArray()
        message.data = values.tolist()
        self.feature_publisher.publish(message)

    def publish_status(self, state: Dict[str, Any]) -> None:
        payload = {
            "label": self.current_label,
            "center_state": state["center_state"],
            "movement_state": state["movement_state"],
            "move_hint": state["move_hint"],

            "center_error_nm": state["center_error_nm"],
            "center_error_z": state["center_error_z"],
            "deviation_index": state["deviation_index"],
            "edge_index": state["edge_index"],
            "trend_z_per_sec": state["trend_z_per_sec"],

            "estimated_y_mm": state["estimated_y_mm"],
            "estimated_z_mm": state["estimated_z_mm"],
            "estimated_radius_mm": state["estimated_radius_mm"],
            "estimated_angle_deg": state["estimated_angle_deg"],

            "wrench_center_error": (
                state["wrench_center_error"].tolist()
            ),
            "wrench_center_error_z": (
                state["wrench_center_error_z"].tolist()
            ),
            "wrench_axis_labels": TOOL_WRENCH_AXIS_LABELS,
            "wrench_axis_units": TOOL_WRENCH_AXIS_UNITS,

            "dominant_axis": state["dominant_axis"],
            "dominant_axis_label": TOOL_WRENCH_AXIS_LABELS[
                state["dominant_axis"] - 1
            ],
            "dominant_axis_z": state["dominant_axis_z"],

            "object_present": state["object_present"],
            "robot_stationary": state["robot_stationary"],
            "pose_stable": state["pose_stable"],
            "position_model_ready": self.position_model is not None,
        }

        message = String()
        message.data = json.dumps(
            payload,
            ensure_ascii=False,
        )
        self.status_publisher.publish(message)

    # -------------------------------------------------------------------------
    # 로그
    # -------------------------------------------------------------------------

    def open_logs(self) -> None:
        if self.csv_file is not None:
            return

        LOG_DIRECTORY.mkdir(
            parents=True,
            exist_ok=True,
        )

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )

        self.csv_path = (
            LOG_DIRECTORY
            / f"plate_position_gui_{timestamp}.csv"
        )
        self.model_path = (
            LOG_DIRECTORY
            / f"plate_position_gui_{timestamp}_model.json"
        )

        self.csv_file = self.csv_path.open(
            "w",
            newline="",
            encoding="utf-8",
            buffering=1,
        )
        self.csv_writer = csv.writer(
            self.csv_file
        )

        header = [
            "wall_time",
            "label",

            "center_state",
            "movement_state",
            "move_hint",

            "object_present",
            "robot_stationary",
            "pose_stable",
            "position_model_ready",

            "empty_delta_scale",
            "center_error_nm",
            "center_error_z",
            "deviation_index",
            "edge_index",
            "trend_z_per_sec",

            "estimated_y_mm",
            "estimated_z_mm",
            "estimated_radius_mm",
            "estimated_angle_deg",

            "dominant_axis_label",
            "dominant_axis_z",

            "tcp_position_drift_mm",
            "tcp_orientation_drift_deg",
            "tcp_linear_speed_mm_s",
            "tcp_angular_speed_deg_s",
            "max_joint_speed_deg_s",
        ]

        # tool wrench 관련 컬럼은 축 이름(Fx,Fy,Fz,Mx,My,Mz)으로 표기한다.
        for prefix in (
            "wrench_raw",
            "wrench_filtered",
            "wrench_empty_delta",
            "wrench_center_error",
            "wrench_center_error_z",
            "wrench_derivative",
        ):
            for axis_label in TOOL_WRENCH_AXIS_LABELS:
                header.append(f"{prefix}_{axis_label}")

        # 진단용 raw 관절 토크는 기존처럼 인덱스로 표기한다.
        for prefix in (
            "external_torque_raw",
            "joint_torque_raw",
            "joint_position",
            "joint_velocity",
            "tcp_pose",
            "tcp_velocity",
        ):
            for index in range(1, 7):
                header.append(
                    f"{prefix}_{index}"
                )

        self.csv_writer.writerow(header)

        self.send_ui(
            "log_paths",
            csv_path=str(self.csv_path),
            model_path=str(self.model_path),
        )

    def write_csv(self, state: Dict[str, Any]) -> None:
        if self.csv_writer is None:
            return

        row: List[Any] = [
            datetime.now().isoformat(
                timespec="milliseconds"
            ),
            self.current_label,

            state["center_state"],
            state["movement_state"],
            state["move_hint"],

            int(state["object_present"]),
            int(state["robot_stationary"]),
            int(state["pose_stable"]),
            int(self.position_model is not None),

            state["empty_delta_scale"],
            state["center_error_nm"],
            state["center_error_z"],
            state["deviation_index"],
            state["edge_index"],
            state["trend_z_per_sec"],

            state["estimated_y_mm"],
            state["estimated_z_mm"],
            state["estimated_radius_mm"],
            state["estimated_angle_deg"],

            TOOL_WRENCH_AXIS_LABELS[state["dominant_axis"] - 1],
            state["dominant_axis_z"],

            state["tcp_position_drift_mm"],
            state["tcp_orientation_drift_deg"],
            state["tcp_linear_speed_mm_s"],
            state["tcp_angular_speed_deg_s"],
            state["max_joint_speed_deg_s"],
        ]

        vectors = [
            state["wrench_raw"],
            state["wrench_filtered"],
            state["wrench_empty_delta"],
            state["wrench_center_error"],
            state["wrench_center_error_z"],
            state["wrench_derivative"],

            state["external_torque_raw"],
            state["joint_torque_raw"],

            state["joint_position"],
            state["joint_velocity"],
            state["tcp_pose"],
            state["tcp_velocity"],
        ]

        for vector in vectors:
            row.extend(
                np.asarray(
                    vector,
                    dtype=float,
                ).tolist()
            )

        self.csv_writer.writerow(row)

    def save_model(self) -> None:
        if self.empty_wrench is None:
            return

        LOG_DIRECTORY.mkdir(
            parents=True,
            exist_ok=True,
        )

        if self.model_path is None:
            timestamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S"
            )
            self.model_path = (
                LOG_DIRECTORY
                / f"plate_position_gui_{timestamp}_model.json"
            )

        data: Dict[str, Any] = {
            "created_at": datetime.now().isoformat(),
            "robot_id": ROBOT_ID,
            "robot_model": ROBOT_MODEL,
            "gripper_model": GRIPPER_MODEL,
            "plate_radius_mm": PLATE_RADIUS_MM,
            "calibration_radius_mm": CALIBRATION_RADIUS_MM,

            "primary_signal": "get_tool_force(ref=DR_TOOL)",
            "wrench_axis_labels": TOOL_WRENCH_AXIS_LABELS,
            "wrench_axis_units": TOOL_WRENCH_AXIS_UNITS,

            "empty_wrench_mean": self.empty_wrench.mean.tolist(),
            "empty_wrench_std": self.empty_wrench.std.tolist(),
            "reference_pose": self.reference_pose.tolist(),

            "center_wrench_mean": (
                self.center_wrench.mean.tolist()
                if self.center_wrench is not None
                else None
            ),
            "center_wrench_std": (
                self.center_wrench.std.tolist()
                if self.center_wrench is not None
                else None
            ),
            "noise_sigma": (
                self.noise_sigma.tolist()
                if self.noise_sigma is not None
                else None
            ),
            "object_load_delta_scale": self.object_load_delta_scale,
            "center_threshold_z": self.center_threshold_z,

            "feature_topic": FEATURE_TOPIC,
            "status_topic": STATUS_TOPIC,
            "command_topic": COMMAND_TOPIC,

            "direction_points": {},
            "position_model": None,
        }

        for name, point in self.direction_points.items():
            data["direction_points"][name] = {
                "y_mm": point["y_mm"],
                "z_mm": point["z_mm"],
                "description": point["description"],
                "wrench_mean": point["wrench"].mean.tolist(),
                "wrench_std": point["wrench"].std.tolist(),
                "center_error": point["center_error"].tolist(),
                "center_error_z": point["center_error_z"].tolist(),
                "center_error_z_norm": point["center_error_z_norm"],
            }

        if self.position_model is not None:
            data["position_model"] = {
                "coefficients": self.position_model.coefficients.tolist(),
                "calibration_rmse_mm": (
                    self.position_model.calibration_rmse_mm
                ),
                "condition_number": self.position_model.condition_number,
                "edge_reference_z": self.position_model.edge_reference_z,
                "calibration_points": (
                    self.position_model.calibration_points
                ),
            }

        self.model_path.write_text(
            json.dumps(
                data,
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )

    # -------------------------------------------------------------------------
    # 명령 처리
    # -------------------------------------------------------------------------

    def handle_command(self, command: Tuple[str, Any]) -> None:
        name, payload = command

        if name == "capture_empty":
            self.capture_empty()

        elif name == "capture_center":
            self.capture_center()

        elif name == "capture_direction":
            self.capture_direction(**payload)

        elif name == "build_model":
            self.fit_position_model()

        elif name == "start_monitor":
            if self.center_wrench is None:
                raise RuntimeError("먼저 중심 기준을 측정하십시오.")

            self.open_logs()
            self.reset_filters()
            self.monitor_enabled = True
            self.send_log("실시간 모니터 시작")
            self.send_reference_state()

        elif name == "pause_monitor":
            self.monitor_enabled = False
            self.send_log("실시간 모니터 일시정지")
            self.send_reference_state()

        elif name == "set_label":
            self.current_label = (
                str(payload).strip()
                or "unlabeled"
            )
            self.send_log(
                f"실험 라벨 변경: {self.current_label}"
            )

        elif name == "start_balance":
            self.start_balance_control()

        elif name == "stop_balance":
            self.stop_balance_control(reason="사용자 요청으로 정지")

        elif name == "shutdown":
            self.running = False

        else:
            raise RuntimeError(
                f"알 수 없는 명령: {name}"
            )

    # -------------------------------------------------------------------------
    # 메인 백엔드 루프
    # -------------------------------------------------------------------------

    def run(self) -> None:
        self.send_log(
            "ROS 백엔드 시작 (tool wrench / 자코비안 변환 기반). "
            "로봇 모션 명령은 전송하지 않습니다."
        )
        self.send_reference_state()

        try:
            while self.running and rclpy.ok():
                loop_start = time.monotonic()

                rclpy.spin_once(
                    self.node,
                    timeout_sec=0.0,
                )

                try:
                    command = self.command_queue.get_nowait()
                except queue.Empty:
                    command = None

                if command is not None:
                    try:
                        self.handle_command(command)
                    except Exception as error:
                        self.send_ui(
                            "error",
                            message=str(error),
                            traceback=traceback.format_exc(),
                        )
                        self.send_reference_state()

                monitor_ready = (
                    self.monitor_enabled
                    and self.center_wrench is not None
                    and self.noise_sigma is not None
                )
                balance_ready = (
                    self.balance_enabled
                    and self.position_model is not None
                )

                if monitor_ready or balance_ready:
                    try:
                        raw = self.read_robot_state()

                        if monitor_ready:
                            state = self.build_state(
                                raw,
                                loop_start,
                            )

                            self.publish_features(state)
                            self.publish_status(state)
                            self.write_csv(state)

                            self.send_ui(
                                "state",
                                state=self.serialize_state(state),
                            )

                        if balance_ready:
                            balance_state = self.balance_control_step(
                                raw,
                                loop_start,
                            )

                            self.send_ui(
                                "balance_state",
                                state=balance_state,
                            )

                            if not balance_state.get("ok", True):
                                self.stop_balance_control(
                                    reason=balance_state.get(
                                        "reason", "알 수 없는 오류"
                                    )
                                )

                    except Exception as error:
                        self.monitor_enabled = False
                        self.stop_balance_control(
                            reason=f"오류로 인한 자동 중단: {error}"
                        )
                        self.send_ui(
                            "error",
                            message=(
                                "실시간 모니터/균형 제어 오류: "
                                + str(error)
                            ),
                            traceback=traceback.format_exc(),
                        )
                        self.send_reference_state()

                remaining = (
                    SAMPLE_PERIOD_SEC
                    - (time.monotonic() - loop_start)
                )

                if remaining > 0.0:
                    time.sleep(remaining)

        finally:
            self.monitor_enabled = False
            self.stop_balance_control(reason="백엔드 종료")

            if self.csv_file is not None:
                self.csv_file.flush()
                self.csv_file.close()

            try:
                self.save_model()
            except Exception:
                pass

            self.send_ui("backend_stopped")

    @staticmethod
    def serialize_state(
        state: Dict[str, Any],
    ) -> Dict[str, Any]:
        output: Dict[str, Any] = {}

        for key, value in state.items():
            if isinstance(value, np.ndarray):
                output[key] = value.tolist()
            elif isinstance(value, np.floating):
                output[key] = float(value)
            elif isinstance(value, np.integer):
                output[key] = int(value)
            else:
                output[key] = value

        return output


# =============================================================================
# GUI
# =============================================================================

class PlatePositionGUI:
    def __init__(
        self,
        root: tk.Tk,
        command_queue: queue.Queue,
        ui_queue: queue.Queue,
    ) -> None:
        self.root = root
        self.command_queue = command_queue
        self.ui_queue = ui_queue

        self.root.title(
            "M0609 Plate Center Monitor (Tool Wrench / 자코비안 기반)"
        )
        self.root.geometry("1480x900")
        self.root.minsize(1250, 760)

        self.busy = False
        self.empty_ready = False
        self.center_ready = False
        self.model_ready = False
        self.monitor_enabled = False
        self.direction_points: set[str] = set()

        self.balance_enabled = False
        self.balance_dry_run = not ENABLE_REAL_MOTION

        self.latest_state: Optional[
            Dict[str, Any]
        ] = None

        self.history: deque = deque()
        self.csv_path = ""
        self.model_path = ""

        self.metric_variables: Dict[
            str,
            tk.StringVar,
        ] = {}

        self.axis_value_labels: List[
            ttk.Label
        ] = []

        self.direction_buttons: Dict[
            str,
            ttk.Button,
        ] = {}

        self.build_styles()
        self.build_layout()
        self.update_button_states()

        self.root.protocol(
            "WM_DELETE_WINDOW",
            self.on_close,
        )

        self.root.after(
            GUI_POLL_MS,
            self.poll_ui_queue,
        )

    # -------------------------------------------------------------------------
    # 스타일
    # -------------------------------------------------------------------------

    def build_styles(self) -> None:
        style = ttk.Style()

        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure(
            "Title.TLabel",
            font=("Sans", 18, "bold"),
        )
        style.configure(
            "Section.TLabel",
            font=("Sans", 12, "bold"),
        )
        style.configure(
            "MetricName.TLabel",
            font=("Sans", 10),
        )
        style.configure(
            "MetricValue.TLabel",
            font=("Monospace", 13, "bold"),
        )
        style.configure(
            "Status.TLabel",
            font=("Sans", 17, "bold"),
            anchor="center",
        )
        style.configure(
            "Big.TButton",
            font=("Sans", 11, "bold"),
            padding=(8, 8),
        )
        style.configure(
            "Direction.TButton",
            font=("Sans", 10, "bold"),
            padding=(6, 6),
        )

    # -------------------------------------------------------------------------
    # 레이아웃
    # -------------------------------------------------------------------------

    def build_layout(self) -> None:
        self.root.columnconfigure(
            0,
            weight=1,
        )
        self.root.rowconfigure(
            1,
            weight=1,
        )

        header = ttk.Frame(
            self.root,
            padding=10,
        )
        header.grid(
            row=0,
            column=0,
            sticky="ew",
        )
        header.columnconfigure(
            1,
            weight=1,
        )

        ttk.Label(
            header,
            text="M0609 판 위 물체 중심 이탈 GUI (Tool Wrench 기반)",
            style="Title.TLabel",
        ).grid(
            row=0,
            column=0,
            sticky="w",
        )

        self.connection_var = tk.StringVar(
            value="ROS 백엔드 초기화 중"
        )
        ttk.Label(
            header,
            textvariable=self.connection_var,
        ).grid(
            row=0,
            column=1,
            sticky="e",
        )

        main = ttk.Panedwindow(
            self.root,
            orient=tk.HORIZONTAL,
        )
        main.grid(
            row=1,
            column=0,
            sticky="nsew",
            padx=10,
            pady=(0, 10),
        )

        left = ttk.Frame(
            main,
            padding=8,
        )
        right = ttk.Frame(
            main,
            padding=8,
        )

        main.add(
            left,
            weight=3,
        )
        main.add(
            right,
            weight=2,
        )

        left.columnconfigure(
            0,
            weight=1,
        )
        left.rowconfigure(
            1,
            weight=3,
        )
        left.rowconfigure(
            3,
            weight=2,
        )

        right.columnconfigure(
            0,
            weight=1,
        )
        right.rowconfigure(
            5,
            weight=1,
        )

        # 왼쪽: 상태
        self.status_var = tk.StringVar(
            value="기준 측정 필요"
        )
        self.status_label = ttk.Label(
            left,
            textvariable=self.status_var,
            style="Status.TLabel",
        )
        self.status_label.grid(
            row=0,
            column=0,
            sticky="ew",
            pady=(0, 6),
        )

        # 판 표시
        plate_frame = ttk.LabelFrame(
            left,
            text="판 위 위치",
            padding=6,
        )
        plate_frame.grid(
            row=1,
            column=0,
            sticky="nsew",
        )
        plate_frame.rowconfigure(
            0,
            weight=1,
        )
        plate_frame.columnconfigure(
            0,
            weight=1,
        )

        self.plate_canvas = tk.Canvas(
            plate_frame,
            background="#111827",
            highlightthickness=0,
        )
        self.plate_canvas.grid(
            row=0,
            column=0,
            sticky="nsew",
        )
        self.plate_canvas.bind(
            "<Configure>",
            lambda _event: self.draw_plate(),
        )

        # 주요 지표
        metric_frame = ttk.LabelFrame(
            left,
            text="중심 이탈 지표",
            padding=8,
        )
        metric_frame.grid(
            row=2,
            column=0,
            sticky="ew",
            pady=(8, 0),
        )

        metric_names = [
            ("ERR", "center_error_nm", ""),
            ("Z", "center_error_z", ""),
            ("DEV", "deviation_index", ""),
            ("TREND", "trend_z_per_sec", "/s"),
            ("EDGE", "edge_index", ""),
            ("DOM", "dominant", ""),
        ]

        for column, (
            title,
            key,
            unit,
        ) in enumerate(metric_names):
            metric_frame.columnconfigure(
                column,
                weight=1,
            )

            ttk.Label(
                metric_frame,
                text=title,
                style="MetricName.TLabel",
            ).grid(
                row=0,
                column=column,
            )

            variable = tk.StringVar(
                value="--"
            )
            self.metric_variables[key] = variable

            ttk.Label(
                metric_frame,
                textvariable=variable,
                style="MetricValue.TLabel",
            ).grid(
                row=1,
                column=column,
                padx=6,
            )

            if unit:
                ttk.Label(
                    metric_frame,
                    text=unit,
                ).grid(
                    row=2,
                    column=column,
                )

        # 히스토리
        history_frame = ttk.LabelFrame(
            left,
            text="최근 Z 신호",
            padding=6,
        )
        history_frame.grid(
            row=3,
            column=0,
            sticky="nsew",
            pady=(8, 0),
        )
        history_frame.rowconfigure(
            0,
            weight=1,
        )
        history_frame.columnconfigure(
            0,
            weight=1,
        )

        self.history_canvas = tk.Canvas(
            history_frame,
            background="#ffffff",
            highlightthickness=0,
        )
        self.history_canvas.grid(
            row=0,
            column=0,
            sticky="nsew",
        )
        self.history_canvas.bind(
            "<Configure>",
            lambda _event: self.draw_history(),
        )

        # 오른쪽: 기준 측정
        control_frame = ttk.LabelFrame(
            right,
            text="측정 및 제어",
            padding=8,
        )
        control_frame.grid(
            row=0,
            column=0,
            sticky="ew",
        )
        control_frame.columnconfigure(
            0,
            weight=1,
        )
        control_frame.columnconfigure(
            1,
            weight=1,
        )

        self.empty_button = ttk.Button(
            control_frame,
            text="1. 빈 판 측정",
            style="Big.TButton",
            command=self.request_empty_capture,
        )
        self.empty_button.grid(
            row=0,
            column=0,
            sticky="ew",
            padx=(0, 4),
            pady=4,
        )

        self.center_button = ttk.Button(
            control_frame,
            text="2. 중심 기준 측정",
            style="Big.TButton",
            command=self.request_center_capture,
        )
        self.center_button.grid(
            row=0,
            column=1,
            sticky="ew",
            padx=(4, 0),
            pady=4,
        )

        ttk.Separator(
            control_frame,
            orient=tk.HORIZONTAL,
        ).grid(
            row=1,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=6,
        )

        ttk.Label(
            control_frame,
            text=(
                f"선택적 4방향 위치 보정 "
                f"(중심에서 {CALIBRATION_RADIUS_MM:.0f} mm)"
            ),
            style="Section.TLabel",
        ).grid(
            row=2,
            column=0,
            columnspan=2,
            pady=(0, 5),
        )

        direction_definitions = [
            (
                "Y_PLUS",
                "+Y 60 mm",
                +CALIBRATION_RADIUS_MM,
                0.0,
                "중심에서 Tool +Y 방향",
            ),
            (
                "Y_MINUS",
                "-Y 60 mm",
                -CALIBRATION_RADIUS_MM,
                0.0,
                "중심에서 Tool -Y 방향",
            ),
            (
                "Z_PLUS",
                "+Z 60 mm",
                0.0,
                +CALIBRATION_RADIUS_MM,
                "중심에서 Tool +Z 방향",
            ),
            (
                "Z_MINUS",
                "-Z 60 mm",
                0.0,
                -CALIBRATION_RADIUS_MM,
                "중심에서 Tool -Z 방향",
            ),
        ]

        for index, (
            name,
            text,
            y_mm,
            z_mm,
            description,
        ) in enumerate(direction_definitions):
            button = ttk.Button(
                control_frame,
                text=text,
                style="Direction.TButton",
                command=lambda n=name, y=y_mm, z=z_mm, d=description: (
                    self.request_direction_capture(
                        n,
                        y,
                        z,
                        d,
                    )
                ),
            )
            button.grid(
                row=3 + index // 2,
                column=index % 2,
                sticky="ew",
                padx=(
                    0 if index % 2 == 0 else 4,
                    4 if index % 2 == 0 else 0,
                ),
                pady=3,
            )
            self.direction_buttons[
                name
            ] = button

        self.model_button = ttk.Button(
            control_frame,
            text="위치 모델 생성",
            style="Big.TButton",
            command=self.request_build_model,
        )
        self.model_button.grid(
            row=5,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=(6, 3),
        )

        ttk.Separator(
            control_frame,
            orient=tk.HORIZONTAL,
        ).grid(
            row=6,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=6,
        )

        self.start_button = ttk.Button(
            control_frame,
            text="모니터 시작",
            style="Big.TButton",
            command=self.request_start_monitor,
        )
        self.start_button.grid(
            row=7,
            column=0,
            sticky="ew",
            padx=(0, 4),
            pady=4,
        )

        self.pause_button = ttk.Button(
            control_frame,
            text="일시정지",
            style="Big.TButton",
            command=self.request_pause_monitor,
        )
        self.pause_button.grid(
            row=7,
            column=1,
            sticky="ew",
            padx=(4, 0),
            pady=4,
        )

        ttk.Separator(
            control_frame,
            orient=tk.HORIZONTAL,
        ).grid(
            row=8,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=6,
        )

        balance_mode_text = (
            "실기 이동 없음 (DRY-RUN)"
            if not ENABLE_REAL_MOTION
            else "실제 로봇이 움직입니다 (REAL MOTION)"
        )
        ttk.Label(
            control_frame,
            text=f"연속 균형 제어 (실험적) — {balance_mode_text}",
            style="Section.TLabel",
        ).grid(
            row=9,
            column=0,
            columnspan=2,
            pady=(0, 5),
        )

        self.balance_start_button = ttk.Button(
            control_frame,
            text="균형 제어 시작",
            style="Big.TButton",
            command=self.request_start_balance,
        )
        self.balance_start_button.grid(
            row=10,
            column=0,
            sticky="ew",
            padx=(0, 4),
            pady=4,
        )

        self.balance_stop_button = ttk.Button(
            control_frame,
            text="균형 제어 정지",
            style="Big.TButton",
            command=self.request_stop_balance,
        )
        self.balance_stop_button.grid(
            row=10,
            column=1,
            sticky="ew",
            padx=(4, 0),
            pady=4,
        )

        # 진행률
        progress_frame = ttk.LabelFrame(
            right,
            text="측정 진행",
            padding=8,
        )
        progress_frame.grid(
            row=1,
            column=0,
            sticky="ew",
            pady=(8, 0),
        )
        progress_frame.columnconfigure(
            0,
            weight=1,
        )

        self.progress_label_var = tk.StringVar(
            value="대기"
        )
        ttk.Label(
            progress_frame,
            textvariable=self.progress_label_var,
        ).grid(
            row=0,
            column=0,
            sticky="w",
        )

        self.progress = ttk.Progressbar(
            progress_frame,
            orient=tk.HORIZONTAL,
            mode="determinate",
            maximum=100.0,
        )
        self.progress.grid(
            row=1,
            column=0,
            sticky="ew",
            pady=(4, 0),
        )

        # Fx,Fy,Fz,Mx,My,Mz
        axis_frame = ttk.LabelFrame(
            right,
            text="중심 대비 Tool Wrench(자코비안 변환) — 축별 z-score",
            padding=8,
        )
        axis_frame.grid(
            row=2,
            column=0,
            sticky="ew",
            pady=(8, 0),
        )
        axis_frame.columnconfigure(
            1,
            weight=1,
        )

        self.axis_canvases: List[
            tk.Canvas
        ] = []

        for index in range(6):
            ttk.Label(
                axis_frame,
                text=TOOL_WRENCH_AXIS_LABELS[index],
                width=3,
            ).grid(
                row=index,
                column=0,
                sticky="w",
            )

            canvas = tk.Canvas(
                axis_frame,
                height=22,
                background="#f3f4f6",
                highlightthickness=1,
                highlightbackground="#d1d5db",
            )
            canvas.grid(
                row=index,
                column=1,
                sticky="ew",
                padx=4,
                pady=2,
            )
            canvas.bind(
                "<Configure>",
                lambda _event: self.draw_axis_bars(),
            )
            self.axis_canvases.append(
                canvas
            )

            label = ttk.Label(
                axis_frame,
                text=f"+0.00 z / +0.000 {TOOL_WRENCH_AXIS_UNITS[index]}",
                width=22,
                anchor="e",
            )
            label.grid(
                row=index,
                column=2,
                sticky="e",
            )
            self.axis_value_labels.append(
                label
            )

        # 세부 상태
        detail_frame = ttk.LabelFrame(
            right,
            text="상태",
            padding=8,
        )
        detail_frame.grid(
            row=3,
            column=0,
            sticky="ew",
            pady=(8, 0),
        )
        detail_frame.columnconfigure(
            1,
            weight=1,
        )

        detail_items = [
            ("위치", "position"),
            ("복귀 힌트", "hint"),
            ("물체", "object"),
            ("로봇 정지", "stationary"),
            ("자세 유지", "pose"),
            ("실험 라벨", "label"),
            ("CSV", "csv"),
        ]

        for row, (
            title,
            key,
        ) in enumerate(detail_items):
            ttk.Label(
                detail_frame,
                text=title,
            ).grid(
                row=row,
                column=0,
                sticky="nw",
                padx=(0, 8),
                pady=2,
            )

            variable = tk.StringVar(
                value="--"
            )
            self.metric_variables[key] = variable

            ttk.Label(
                detail_frame,
                textvariable=variable,
                wraplength=500,
            ).grid(
                row=row,
                column=1,
                sticky="w",
                pady=2,
            )

        label_entry_frame = ttk.Frame(
            detail_frame,
        )
        label_entry_frame.grid(
            row=len(detail_items),
            column=0,
            columnspan=2,
            sticky="ew",
            pady=(6, 0),
        )
        label_entry_frame.columnconfigure(
            0,
            weight=1,
        )

        self.label_entry_var = tk.StringVar(
            value="unlabeled"
        )
        ttk.Entry(
            label_entry_frame,
            textvariable=self.label_entry_var,
        ).grid(
            row=0,
            column=0,
            sticky="ew",
            padx=(0, 4),
        )
        ttk.Button(
            label_entry_frame,
            text="라벨 적용",
            command=self.apply_label,
        ).grid(
            row=0,
            column=1,
        )

        # 균형 제어 상태
        balance_frame = ttk.LabelFrame(
            right,
            text="균형 제어 상태",
            padding=8,
        )
        balance_frame.grid(
            row=4,
            column=0,
            sticky="ew",
            pady=(8, 0),
        )
        balance_frame.columnconfigure(
            1,
            weight=1,
        )

        balance_items = [
            ("동작 모드", "balance_mode"),
            ("추정 위치", "balance_position"),
            ("추정 속도", "balance_velocity"),
            ("명령 기울기", "balance_tilt"),
            ("상태", "balance_status"),
        ]

        for row, (
            title,
            key,
        ) in enumerate(balance_items):
            ttk.Label(
                balance_frame,
                text=title,
            ).grid(
                row=row,
                column=0,
                sticky="nw",
                padx=(0, 8),
                pady=2,
            )

            variable = tk.StringVar(
                value="--"
            )
            self.metric_variables[key] = variable

            ttk.Label(
                balance_frame,
                textvariable=variable,
                wraplength=500,
            ).grid(
                row=row,
                column=1,
                sticky="w",
                pady=2,
            )

        # 로그
        log_frame = ttk.LabelFrame(
            right,
            text="로그",
            padding=6,
        )
        log_frame.grid(
            row=5,
            column=0,
            sticky="nsew",
            pady=(8, 0),
        )
        log_frame.rowconfigure(
            0,
            weight=1,
        )
        log_frame.columnconfigure(
            0,
            weight=1,
        )

        self.log_text = tk.Text(
            log_frame,
            height=10,
            wrap="word",
            state="disabled",
            font=("Monospace", 9),
        )
        self.log_text.grid(
            row=0,
            column=0,
            sticky="nsew",
        )

        scrollbar = ttk.Scrollbar(
            log_frame,
            orient=tk.VERTICAL,
            command=self.log_text.yview,
        )
        scrollbar.grid(
            row=0,
            column=1,
            sticky="ns",
        )
        self.log_text.configure(
            yscrollcommand=scrollbar.set,
        )

        log_buttons = ttk.Frame(
            log_frame,
        )
        log_buttons.grid(
            row=1,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=(5, 0),
        )
        log_buttons.columnconfigure(
            0,
            weight=1,
        )
        log_buttons.columnconfigure(
            1,
            weight=1,
        )

        ttk.Button(
            log_buttons,
            text="로그 폴더 열기",
            command=self.open_log_directory,
        ).grid(
            row=0,
            column=0,
            sticky="ew",
            padx=(0, 3),
        )
        ttk.Button(
            log_buttons,
            text="로그 지우기",
            command=self.clear_log,
        ).grid(
            row=0,
            column=1,
            sticky="ew",
            padx=(3, 0),
        )

    # -------------------------------------------------------------------------
    # 요청
    # -------------------------------------------------------------------------

    def request_empty_capture(self) -> None:
        if not messagebox.askokcancel(
            "빈 판 기준",
            "판 위 물체를 모두 제거하십시오.\n"
            "로봇과 RG2, 판을 건드리지 마십시오.\n\n"
            "측정을 시작합니까?",
        ):
            return

        self.enqueue(
            "capture_empty",
            None,
        )

    def request_center_capture(self) -> None:
        if not messagebox.askokcancel(
            "중심 기준",
            "동일한 물체를 목표 중심점에 놓고 손을 완전히 떼십시오.\n\n"
            "측정을 시작합니까?",
        ):
            return

        self.enqueue(
            "capture_center",
            None,
        )

    def request_direction_capture(
        self,
        name: str,
        y_mm: float,
        z_mm: float,
        description: str,
    ) -> None:
        if not messagebox.askokcancel(
            f"{name} 보정",
            f"동일한 물체를 {description}, "
            f"중심에서 {CALIBRATION_RADIUS_MM:.0f} mm 위치에 놓으십시오.\n"
            "손을 완전히 뗀 뒤 측정하십시오.\n\n"
            "측정을 시작합니까?",
        ):
            return

        self.enqueue(
            "capture_direction",
            {
                "name": name,
                "y_mm": y_mm,
                "z_mm": z_mm,
                "description": description,
            },
        )

    def request_build_model(self) -> None:
        self.enqueue(
            "build_model",
            None,
        )

    def request_start_monitor(self) -> None:
        self.enqueue(
            "start_monitor",
            None,
        )

    def request_pause_monitor(self) -> None:
        self.enqueue(
            "pause_monitor",
            None,
        )

    def request_start_balance(self) -> None:
        if self.balance_dry_run:
            warning = (
                "DRY-RUN 모드입니다. 실제 로봇에는 모션 명령을 보내지 "
                "않고 계산/로그만 수행합니다."
            )
        else:
            warning = (
                "⚠ REAL MOTION 모드입니다. 로봇이 실제로 판을 계속 "
                "기울이며 움직입니다.\n"
                "비상 정지 버튼에 손이 닿는 상태인지 확인하십시오.\n"
                "게인이 튜닝되지 않았다면 예상치 못한 움직임이 있을 수 "
                "있습니다."
            )

        if not messagebox.askokcancel(
            "연속 균형 제어 시작",
            warning + "\n\n균형 제어를 시작합니까?",
        ):
            return

        self.enqueue(
            "start_balance",
            None,
        )

    def request_stop_balance(self) -> None:
        self.enqueue(
            "stop_balance",
            None,
        )

    def apply_label(self) -> None:
        self.enqueue(
            "set_label",
            self.label_entry_var.get(),
        )

    def enqueue(
        self,
        name: str,
        payload: Any,
    ) -> None:
        if self.busy:
            return

        self.command_queue.put(
            (
                name,
                payload,
            )
        )

        if name.startswith("capture_") or name == "build_model":
            self.busy = True
            self.update_button_states()

    # -------------------------------------------------------------------------
    # UI 큐
    # -------------------------------------------------------------------------

    def poll_ui_queue(self) -> None:
        try:
            while True:
                event = self.ui_queue.get_nowait()
                self.handle_ui_event(event)
        except queue.Empty:
            pass

        self.root.after(
            GUI_POLL_MS,
            self.poll_ui_queue,
        )

    def handle_ui_event(
        self,
        event: Dict[str, Any],
    ) -> None:
        name = event["event"]

        if name == "log":
            self.append_log(
                event["message"]
            )

        elif name == "reference_state":
            self.empty_ready = bool(
                event["empty_ready"]
            )
            self.center_ready = bool(
                event["center_ready"]
            )
            self.direction_points = set(
                event["direction_points"]
            )
            self.model_ready = bool(
                event["model_ready"]
            )
            self.monitor_enabled = bool(
                event["monitor_enabled"]
            )
            self.balance_enabled = bool(
                event.get("balance_enabled", False)
            )
            self.balance_dry_run = bool(
                event.get("balance_dry_run", not ENABLE_REAL_MOTION)
            )
            self.busy = False
            self.update_button_states()

            self.metric_variables["balance_mode"].set(
                (
                    "DRY-RUN (모션 전송 안 함)"
                    if self.balance_dry_run
                    else "REAL MOTION"
                )
                + (
                    " · 실행 중"
                    if self.balance_enabled
                    else " · 정지"
                )
            )

            connection_parts = []
            if self.monitor_enabled:
                connection_parts.append("모니터 실행 중")
            if self.balance_enabled:
                connection_parts.append("균형 제어 실행 중")

            self.connection_var.set(
                "ROS 연결됨 · "
                + (
                    " / ".join(connection_parts)
                    if connection_parts
                    else "대기"
                )
            )

        elif name == "measurement_started":
            self.busy = True
            self.progress_label_var.set(
                event["title"]
            )
            self.progress["value"] = 0.0
            self.update_button_states()

        elif name == "measurement_progress":
            total = max(
                int(event["total"]),
                1,
            )
            current = int(
                event["current"]
            )
            self.progress["value"] = (
                current / total * 100.0
            )

        elif name == "measurement_finished":
            self.progress["value"] = 100.0
            self.progress_label_var.set(
                "측정 완료"
            )

        elif name == "empty_captured":
            self.append_log(
                "빈 판 기준 저장 완료"
            )

        elif name == "center_captured":
            self.append_log(
                "중심 기준 저장 완료"
            )
            self.metric_variables[
                "position"
            ].set(
                "방향 보정 전: 중심 이탈 크기만 표시"
            )

        elif name == "direction_captured":
            self.append_log(
                f"{event['name']} 보정 저장 완료 · "
                f"z-norm={event['center_error_z_norm']:.2f}"
            )

        elif name == "model_built":
            self.append_log(
                "위치 모델 생성 완료 · "
                f"RMSE={event['rmse_mm']:.2f} mm · "
                f"condition={event['condition_number']:.2f}"
            )
            self.metric_variables[
                "position"
            ].set(
                "4방향 위치 모델 준비 완료"
            )

        elif name == "state":
            self.update_state(
                event["state"]
            )

        elif name == "balance_state":
            self.update_balance_state(
                event["state"]
            )

        elif name == "log_paths":
            self.csv_path = event[
                "csv_path"
            ]
            self.model_path = event[
                "model_path"
            ]
            self.metric_variables[
                "csv"
            ].set(
                self.csv_path
            )

        elif name == "error":
            self.busy = False
            self.update_button_states()
            self.append_log(
                "[오류] " + event["message"]
            )
            messagebox.showerror(
                "오류",
                event["message"],
            )

        elif name == "backend_stopped":
            self.connection_var.set(
                "ROS 백엔드 종료"
            )

        self.draw_plate()
        self.draw_axis_bars()

    # -------------------------------------------------------------------------
    # 상태 업데이트
    # -------------------------------------------------------------------------

    def update_state(
        self,
        state: Dict[str, Any],
    ) -> None:
        self.latest_state = state

        center_state = state[
            "center_state"
        ]
        movement_state = state[
            "movement_state"
        ]

        if center_state == "CENTER":
            status_text = "CENTER · HOLD"
        elif movement_state == "TOWARD_CENTER":
            status_text = "OFF CENTER · 중심으로 이동 중"
        elif movement_state == "AWAY_FROM_CENTER":
            status_text = "OFF CENTER · 가장자리로 이동 중"
        else:
            status_text = "OFF CENTER · 이탈 위치 유지"

        if not state["object_present"]:
            status_text = "물체 감지 안 됨"

        if not state["pose_stable"]:
            status_text += " · 로봇 자세 변경"

        self.status_var.set(
            status_text
        )

        self.metric_variables[
            "center_error_nm"
        ].set(
            finite_text(
                state["center_error_nm"],
                ".3f",
            )
        )
        self.metric_variables[
            "center_error_z"
        ].set(
            finite_text(
                state["center_error_z"],
                ".2f",
            )
        )
        self.metric_variables[
            "deviation_index"
        ].set(
            finite_text(
                state["deviation_index"],
                ".2f",
            )
        )
        self.metric_variables[
            "trend_z_per_sec"
        ].set(
            finite_text(
                state["trend_z_per_sec"],
                "+.2f",
            )
        )
        self.metric_variables[
            "edge_index"
        ].set(
            finite_text(
                state["edge_index"],
                ".2f",
            )
        )
        self.metric_variables[
            "dominant"
        ].set(
            f"{TOOL_WRENCH_AXIS_LABELS[state['dominant_axis'] - 1]} "
            f"{state['dominant_axis_z']:+.1f}z"
        )

        if self.model_ready:
            self.metric_variables[
                "position"
            ].set(
                f"Y={finite_text(state['estimated_y_mm'], '+.1f')} mm · "
                f"Z={finite_text(state['estimated_z_mm'], '+.1f')} mm · "
                f"R={finite_text(state['estimated_radius_mm'], '.1f')} mm"
            )
        else:
            self.metric_variables[
                "position"
            ].set(
                "Y/Z 방향 미보정"
            )

        self.metric_variables[
            "hint"
        ].set(
            state["move_hint"]
        )
        self.metric_variables[
            "object"
        ].set(
            "감지됨"
            if state["object_present"]
            else "감지 안 됨"
        )
        self.metric_variables[
            "stationary"
        ].set(
            "정지"
            if state["robot_stationary"]
            else "움직임 감지"
        )
        self.metric_variables[
            "pose"
        ].set(
            "기준 자세 유지"
            if state["pose_stable"]
            else (
                f"기준 이탈: "
                f"{state['tcp_position_drift_mm']:.2f} mm"
            )
        )
        self.metric_variables[
            "label"
        ].set(
            self.label_entry_var.get()
        )

        now = time.monotonic()
        self.history.append(
            (
                now,
                float(
                    state["center_error_z"]
                ),
            )
        )

        while (
            self.history
            and now - self.history[0][0]
            > GUI_HISTORY_SEC
        ):
            self.history.popleft()

        self.draw_plate()
        self.draw_axis_bars()
        self.draw_history()

    def update_balance_state(
        self,
        state: Dict[str, Any],
    ) -> None:
        """백엔드가 보낸 balance_control_step() 결과를 GUI에 반영한다."""

        if not state.get("ok", True):
            self.metric_variables["balance_status"].set(
                "중단됨: " + str(state.get("reason", ""))
            )
            return

        y_est = state.get("estimated_y_mm")
        z_est = state.get("estimated_z_mm")
        y_vel = state.get("velocity_y_mm_s")
        z_vel = state.get("velocity_z_mm_s")
        tilt_y = state.get("tilt_y_deg")
        tilt_z = state.get("tilt_z_deg")

        if y_est is not None and z_est is not None:
            self.metric_variables["balance_position"].set(
                f"Y={y_est:+.1f} mm · Z={z_est:+.1f} mm · "
                f"R={math.hypot(y_est, z_est):.1f} mm"
            )

        if y_vel is not None and z_vel is not None:
            self.metric_variables["balance_velocity"].set(
                f"Y={y_vel:+.1f} mm/s · Z={z_vel:+.1f} mm/s"
            )

        if tilt_y is not None and tilt_z is not None:
            self.metric_variables["balance_tilt"].set(
                f"tilt_y={tilt_y:+.2f}° · tilt_z={tilt_z:+.2f}°"
            )

        self.metric_variables["balance_status"].set(
            "정상 동작 중"
            + (" (DRY-RUN)" if state.get("dry_run") else "")
        )

    # -------------------------------------------------------------------------
    # 판
    # -------------------------------------------------------------------------

    def draw_plate(self) -> None:
        canvas = self.plate_canvas
        canvas.delete("all")

        width = max(
            canvas.winfo_width(),
            200,
        )
        height = max(
            canvas.winfo_height(),
            200,
        )

        center_x = width / 2.0
        center_y = height / 2.0
        radius_px = min(
            width,
            height,
        ) * 0.40

        for ratio, color, dash in (
            (1.0, "#e5e7eb", ()),
            (0.7, "#374151", (4, 3)),
            (0.3, "#374151", (4, 3)),
        ):
            radius = radius_px * ratio
            canvas.create_oval(
                center_x - radius,
                center_y - radius,
                center_x + radius,
                center_y + radius,
                outline=color,
                width=2 if ratio == 1.0 else 1,
                dash=dash,
            )

        canvas.create_line(
            center_x - radius_px,
            center_y,
            center_x + radius_px,
            center_y,
            fill="#4b5563",
        )
        canvas.create_line(
            center_x,
            center_y - radius_px,
            center_x,
            center_y + radius_px,
            fill="#4b5563",
        )

        canvas.create_text(
            center_x + radius_px + 12,
            center_y,
            text="+Y",
            fill="#d1d5db",
            anchor="w",
        )
        canvas.create_text(
            center_x - radius_px - 12,
            center_y,
            text="-Y",
            fill="#d1d5db",
            anchor="e",
        )
        canvas.create_text(
            center_x,
            center_y - radius_px - 12,
            text="+Z",
            fill="#d1d5db",
            anchor="s",
        )
        canvas.create_text(
            center_x,
            center_y + radius_px + 12,
            text="-Z",
            fill="#d1d5db",
            anchor="n",
        )

        canvas.create_oval(
            center_x - 5,
            center_y - 5,
            center_x + 5,
            center_y + 5,
            fill="#10b981",
            outline="",
        )

        if self.latest_state is None:
            canvas.create_text(
                center_x,
                center_y + radius_px * 0.65,
                text="빈 판 및 중심 기준을 측정하십시오.",
                fill="#9ca3af",
                font=("Sans", 12),
            )
            return

        state = self.latest_state

        if self.model_ready and math.isfinite(
            float(
                state["estimated_y_mm"]
            )
        ):
            estimated_y = float(
                state["estimated_y_mm"]
            )
            estimated_z = float(
                state["estimated_z_mm"]
            )

            scale = radius_px / PLATE_RADIUS_MM
            point_x = center_x + estimated_y * scale
            point_y = center_y - estimated_z * scale

            distance_from_center = math.hypot(
                point_x - center_x,
                point_y - center_y,
            )

            max_draw_radius = radius_px * 1.10

            if distance_from_center > max_draw_radius:
                factor = (
                    max_draw_radius
                    / distance_from_center
                )
                point_x = (
                    center_x
                    + (point_x - center_x)
                    * factor
                )
                point_y = (
                    center_y
                    + (point_y - center_y)
                    * factor
                )

            if state["center_state"] == "CENTER":
                point_color = "#10b981"
            elif state["movement_state"] == "TOWARD_CENTER":
                point_color = "#f59e0b"
            else:
                point_color = "#ef4444"

            canvas.create_line(
                point_x,
                point_y,
                center_x,
                center_y,
                fill="#fbbf24",
                width=2,
                arrow=tk.LAST,
            )
            canvas.create_oval(
                point_x - 10,
                point_y - 10,
                point_x + 10,
                point_y + 10,
                fill=point_color,
                outline="#ffffff",
                width=2,
            )
            canvas.create_text(
                point_x,
                point_y - 18,
                text=(
                    f"Y {estimated_y:+.1f} / "
                    f"Z {estimated_z:+.1f} mm"
                ),
                fill="#ffffff",
                font=("Monospace", 10, "bold"),
            )

        else:
            deviation_index = float(
                state["deviation_index"]
            )
            gauge_ratio = min(
                deviation_index / 2.0,
                1.0,
            )
            gauge_radius = (
                12.0
                + gauge_ratio
                * radius_px
                * 0.45
            )

            if state["center_state"] == "CENTER":
                gauge_color = "#10b981"
            elif state["movement_state"] == "TOWARD_CENTER":
                gauge_color = "#f59e0b"
            else:
                gauge_color = "#ef4444"

            canvas.create_oval(
                center_x - gauge_radius,
                center_y - gauge_radius,
                center_x + gauge_radius,
                center_y + gauge_radius,
                outline=gauge_color,
                width=5,
            )
            canvas.create_text(
                center_x,
                center_y,
                text=(
                    f"DEV {deviation_index:.2f}\n"
                    "방향 보정 필요"
                ),
                fill="#ffffff",
                justify="center",
                font=("Sans", 13, "bold"),
            )

        canvas.create_text(
            center_x,
            height - 16,
            text=(
                f"ERR {state['center_error_nm']:.3f} · "
                f"Z {state['center_error_z']:.2f} · "
                f"DEV {state['deviation_index']:.2f}"
            ),
            fill="#d1d5db",
            font=("Monospace", 11),
        )

    # -------------------------------------------------------------------------
    # 축별 막대 (Fx, Fy, Fz, Mx, My, Mz)
    # -------------------------------------------------------------------------

    def draw_axis_bars(self) -> None:
        if self.latest_state is None:
            z_values = [0.0] * 6
            raw_values = [0.0] * 6
        else:
            z_values = self.latest_state[
                "wrench_center_error_z"
            ]
            raw_values = self.latest_state[
                "wrench_center_error"
            ]

        for index, canvas in enumerate(
            self.axis_canvases
        ):
            canvas.delete("all")

            width = max(
                canvas.winfo_width(),
                40,
            )
            height = max(
                canvas.winfo_height(),
                20,
            )
            middle = width / 2.0

            canvas.create_line(
                middle,
                0,
                middle,
                height,
                fill="#6b7280",
            )

            z_value = float(
                z_values[index]
            )
            maximum = 8.0
            length = (
                min(
                    abs(z_value),
                    maximum,
                )
                / maximum
                * middle
            )

            if abs(z_value) < 2.0:
                color = "#10b981"
            elif abs(z_value) < 4.0:
                color = "#f59e0b"
            else:
                color = "#ef4444"

            if z_value >= 0.0:
                x0 = middle
                x1 = middle + length
            else:
                x0 = middle - length
                x1 = middle

            canvas.create_rectangle(
                x0,
                3,
                x1,
                height - 3,
                fill=color,
                outline="",
            )

            self.axis_value_labels[
                index
            ].configure(
                text=(
                    f"{z_value:+.2f} z / "
                    f"{float(raw_values[index]):+.3f} "
                    f"{TOOL_WRENCH_AXIS_UNITS[index]}"
                )
            )

    # -------------------------------------------------------------------------
    # 히스토리
    # -------------------------------------------------------------------------

    def draw_history(self) -> None:
        canvas = self.history_canvas
        canvas.delete("all")

        width = max(
            canvas.winfo_width(),
            100,
        )
        height = max(
            canvas.winfo_height(),
            80,
        )

        left = 45
        right = width - 10
        top = 10
        bottom = height - 24

        canvas.create_rectangle(
            left,
            top,
            right,
            bottom,
            outline="#d1d5db",
        )

        threshold = 4.0
        maximum_y = 8.0

        if self.latest_state is not None:
            maximum_y = max(
                8.0,
                float(
                    self.latest_state[
                        "center_error_z"
                    ]
                )
                * 1.2,
            )

        def y_to_pixel(value: float) -> float:
            ratio = min(
                max(
                    value / maximum_y,
                    0.0,
                ),
                1.0,
            )
            return bottom - ratio * (
                bottom - top
            )

        threshold_y = y_to_pixel(
            threshold
        )

        canvas.create_line(
            left,
            threshold_y,
            right,
            threshold_y,
            fill="#ef4444",
            dash=(5, 3),
        )
        canvas.create_text(
            left - 4,
            threshold_y,
            text=f"{threshold:.1f}",
            anchor="e",
            fill="#ef4444",
        )

        canvas.create_text(
            left - 4,
            top,
            text=f"{maximum_y:.1f}",
            anchor="e",
            fill="#6b7280",
        )
        canvas.create_text(
            left - 4,
            bottom,
            text="0",
            anchor="e",
            fill="#6b7280",
        )

        if len(self.history) < 2:
            return

        first_time = self.history[0][0]
        last_time = self.history[-1][0]
        time_span = max(
            last_time - first_time,
            1.0,
        )

        points = []

        for timestamp, value in self.history:
            x = (
                left
                + (
                    timestamp - first_time
                )
                / time_span
                * (right - left)
            )
            y = y_to_pixel(value)
            points.extend([x, y])

        canvas.create_line(
            *points,
            fill="#2563eb",
            width=2,
            smooth=True,
        )

        canvas.create_text(
            (left + right) / 2.0,
            height - 10,
            text=f"최근 {GUI_HISTORY_SEC:.0f}초",
            fill="#6b7280",
        )

    # -------------------------------------------------------------------------
    # 버튼 상태
    # -------------------------------------------------------------------------

    def update_button_states(self) -> None:
        disabled = (
            tk.DISABLED
            if self.busy
            else tk.NORMAL
        )

        self.empty_button.configure(
            state=disabled
        )

        self.center_button.configure(
            state=(
                tk.NORMAL
                if self.empty_ready and not self.busy
                else tk.DISABLED
            )
        )

        for name, button in self.direction_buttons.items():
            button.configure(
                state=(
                    tk.NORMAL
                    if self.center_ready and not self.busy
                    else tk.DISABLED
                )
            )

            if name in self.direction_points:
                button.configure(
                    text=button.cget("text").split(" ✓")[0] + " ✓"
                )

        required = {
            "Y_PLUS",
            "Y_MINUS",
            "Z_PLUS",
            "Z_MINUS",
        }

        self.model_button.configure(
            state=(
                tk.NORMAL
                if (
                    required.issubset(
                        self.direction_points
                    )
                    and not self.busy
                )
                else tk.DISABLED
            )
        )

        self.start_button.configure(
            state=(
                tk.NORMAL
                if self.center_ready and not self.busy
                else tk.DISABLED
            )
        )
        self.pause_button.configure(
            state=(
                tk.NORMAL
                if self.monitor_enabled and not self.busy
                else tk.DISABLED
            )
        )

        self.balance_start_button.configure(
            state=(
                tk.NORMAL
                if (
                    self.model_ready
                    and not self.balance_enabled
                    and not self.busy
                )
                else tk.DISABLED
            )
        )
        self.balance_stop_button.configure(
            state=(
                tk.NORMAL
                if self.balance_enabled
                else tk.DISABLED
            )
        )

    # -------------------------------------------------------------------------
    # 로그
    # -------------------------------------------------------------------------

    def append_log(
        self,
        message: str,
    ) -> None:
        self.log_text.configure(
            state="normal"
        )
        self.log_text.insert(
            tk.END,
            f"[{datetime.now():%H:%M:%S}] {message}\n",
        )
        self.log_text.see(
            tk.END
        )
        self.log_text.configure(
            state="disabled"
        )

    def clear_log(self) -> None:
        self.log_text.configure(
            state="normal"
        )
        self.log_text.delete(
            "1.0",
            tk.END,
        )
        self.log_text.configure(
            state="disabled"
        )

    def open_log_directory(self) -> None:
        LOG_DIRECTORY.mkdir(
            parents=True,
            exist_ok=True,
        )

        try:
            subprocess.Popen(
                [
                    "xdg-open",
                    str(LOG_DIRECTORY),
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except Exception as error:
            messagebox.showerror(
                "폴더 열기 실패",
                str(error),
            )

    # -------------------------------------------------------------------------
    # 종료
    # -------------------------------------------------------------------------

    def on_close(self) -> None:
        if not messagebox.askokcancel(
            "종료",
            "GUI와 ROS 모니터를 종료합니까?",
        ):
            return

        self.command_queue.put(
            ("shutdown", None)
        )
        self.root.after(
            200,
            self.root.destroy,
        )


# =============================================================================
# main
# =============================================================================

def main(args=None) -> None:
    rclpy.init(args=args)

    node = rclpy.create_node(
        NODE_NAME,
        namespace=ROBOT_ID,
    )

    DR_init.__dsr__node = node

    import DSR_ROBOT2 as dsr

    command_queue: queue.Queue = queue.Queue()
    ui_queue: queue.Queue = queue.Queue()

    backend = PlatePositionBackend(
        node=node,
        dsr_module=dsr,
        command_queue=command_queue,
        ui_queue=ui_queue,
    )

    backend_thread = threading.Thread(
        target=backend.run,
        daemon=True,
    )
    backend_thread.start()

    root = tk.Tk()
    gui = PlatePositionGUI(
        root=root,
        command_queue=command_queue,
        ui_queue=ui_queue,
    )

    try:
        root.mainloop()

    finally:
        command_queue.put(
            ("shutdown", None)
        )
        backend_thread.join(
            timeout=2.0,
        )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()