#!/usr/bin/env python3
"""Doosan M0609 + RG2, JTS-wrench ball-on-plate research controller.

The executable logic intentionally lives in this one file.  The program accepts
robot state only from ROS 2 topics and sends motion only through the official
Doosan services.  It never treats its GUI stop button as a safety-rated E-stop.

The estimator uses the single-point wrench relation M = r x F constrained to a
known plate plane.  The physical coordinate contract follows the proven
fixed-pose monitor: screen horizontal/vertical are Tool +Y/+Z, the plate normal
is Tool +X, and gravity/load points along Tool +X.  Internally those axes remain
named plate x/y/z, respectively.  The M0609 signal is a controller-estimated TCP
wrench based on its joint torque sensors (JTS), not a wrist F/T sensor.  Real
automatic motion therefore remains interlocked until empty-plate zeroing and an
on-robot signal feasibility check have passed.

Doosan V2.12 manual anchors used in this implementation:
  * posx A/B/C is Euler Z-Y-Z: Programming Manual p.31.
  * movej/movel units and ABS/REL/blending: pp.61-70.
  * enable/alter/disable motion, Fixed-XYZ correction: pp.152-158.
  * stop() is a motion stop and DR_QSTOP_STO does not assert STO: pp.144-145.
  * get_tool_force is external wrench; M-series is JTS-based: pp.180-182 and
    User Manual pp.296-299.
  * Tool Weight/TCP/Mount must be correct: User Manual pp.125-129, 336-342.

Research basis is summarized in the package README.  In particular, the
translation/tilt allocator follows the small-angle rolling model
    x_ddot = k * (g * theta - X_ddot), k = 1/(1 + I/(mR^2)).
"""

from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import os
import queue
import random
import signal
import statistics
import sys
import tempfile
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Any, Callable, Deque, Dict, Iterable, List, Optional, Sequence, Tuple

try:
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    TK_AVAILABLE = True
    TK_IMPORT_ERROR = ""
except Exception as exc:  # pragma: no cover - depends on desktop installation
    tk = ttk = filedialog = messagebox = None
    TK_AVAILABLE = False
    TK_IMPORT_ERROR = str(exc)


APP_VERSION = "1.1.0"
PRESET_SCHEMA = 2
G = 9.80665
EPS = 1.0e-12

# Fixed physical axis contract for the installed plate:
#   plate local x = Tool +Y (screen right)
#   plate local y = Tool +Z (screen up)
#   plate local z = Tool +X (surface normal and nominal gravity/load)
# R_tcp_plate therefore has columns [Tool +Y, Tool +Z, Tool +X].
DEFAULT_PLATE_RPY_DEG = (90.0, 0.0, 90.0)
GRAVITY_NORMAL_SIGN = 1.0


# ROS imports are optional only so the mandated dry-run can be exercised on a
# development computer.  Under ``ros2 run`` these imports must succeed.
try:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float32MultiArray, Float64MultiArray
    from dsr_msgs2.msg import RobotDisconnection, RobotError, RobotState
    from dsr_msgs2.srv import (
        AlterMotion,
        DisableAlterMotion,
        EnableAlterMotion,
        MoveJoint,
        MoveLine,
        MoveStop,
    )

    ROS_AVAILABLE = True
    ROS_IMPORT_ERROR = ""
except Exception as exc:  # pragma: no cover - exercised on non-ROS hosts
    rclpy = None
    MultiThreadedExecutor = None
    Node = object
    qos_profile_sensor_data = None
    JointState = Float32MultiArray = Float64MultiArray = RobotState = None
    RobotDisconnection = RobotError = None
    AlterMotion = DisableAlterMotion = EnableAlterMotion = None
    MoveJoint = MoveLine = MoveStop = None
    ROS_AVAILABLE = False
    ROS_IMPORT_ERROR = str(exc)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def vadd(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [float(x) + float(y) for x, y in zip(a, b)]


def vsub(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [float(x) - float(y) for x, y in zip(a, b)]


def vscale(a: Sequence[float], scale: float) -> List[float]:
    return [float(x) * scale for x in a]


def dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(float(x) * float(y) for x, y in zip(a, b))


def norm(a: Sequence[float]) -> float:
    return math.sqrt(max(0.0, dot(a, a)))


def limit_norm(values: Sequence[float], maximum: float) -> List[float]:
    """Project a vector onto a Euclidean ball without changing direction."""
    result = [float(value) for value in values]
    magnitude = norm(result)
    maximum = max(0.0, float(maximum))
    if magnitude > maximum and magnitude > EPS:
        return vscale(result, maximum / magnitude)
    return result


def jerk_limited_braking_guard(speed: float, acceleration: float, jerk: float, dt: float) -> float:
    """Conservative travel needed to reverse +A to -A, then stop.

    The extra one-cycle term covers entering the guard between control ticks.
    Units are arbitrary but must be consistent (mm or m).
    """
    speed = max(0.0, float(speed))
    acceleration = max(EPS, float(acceleration))
    jerk = max(EPS, float(jerk))
    dt = max(0.0, float(dt))
    ramp_time = 2.0 * acceleration / jerk
    ramp_travel = speed * ramp_time + (2.0 / 3.0) * acceleration ** 3 / jerk ** 2
    return ramp_travel + speed * speed / (2.0 * acceleration) + speed * dt


def jerk_decay_velocity_reserve(acceleration: float, jerk_step: float, dt: float) -> float:
    """Upper-bound future speed gain while acceleration slews to zero."""
    acceleration = max(0.0, float(acceleration))
    jerk_step = max(EPS, float(jerk_step))
    # Future acceleration magnitudes are a-s, a-2s, ... while positive.
    count = max(0, int(math.ceil(acceleration / jerk_step - 1.0e-12)) - 1)
    magnitude_sum = count * acceleration - jerk_step * count * (count + 1) / 2.0
    return max(0.0, magnitude_sum) * max(0.0, float(dt))


def cross(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def transpose(matrix: Sequence[Sequence[float]]) -> List[List[float]]:
    return [list(row) for row in zip(*matrix)]


def mat_vec(matrix: Sequence[Sequence[float]], vector: Sequence[float]) -> List[float]:
    return [dot(row, vector) for row in matrix]


def mat_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> List[List[float]]:
    bt = transpose(b)
    return [[dot(row, col) for col in bt] for row in a]


def identity3() -> List[List[float]]:
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def rot_x(angle: float) -> List[List[float]]:
    c, s = math.cos(angle), math.sin(angle)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def rot_y(angle: float) -> List[List[float]]:
    c, s = math.cos(angle), math.sin(angle)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def rot_z(angle: float) -> List[List[float]]:
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def zyz_matrix(a_deg: float, b_deg: float, c_deg: float) -> List[List[float]]:
    """Doosan posx orientation: Rz(A) * Ry(B) * Rz(C)."""
    a, b, c = map(math.radians, (a_deg, b_deg, c_deg))
    return mat_mul(mat_mul(rot_z(a), rot_y(b)), rot_z(c))


def fixed_rpy_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> List[List[float]]:
    """Fixed XYZ values represented as Rz(rz)*Ry(ry)*Rx(rx)."""
    rx, ry, rz = map(math.radians, (rx_deg, ry_deg, rz_deg))
    return mat_mul(mat_mul(rot_z(rz), rot_y(ry)), rot_x(rx))


def effective_slope_to_plate_tilt(theta_x: float, theta_y: float) -> List[float]:
    """Map desired in-plane gravity slopes to plate-local Rx/Ry.

    Gravity points along plate +z (Tool +X).  For small rotations this gives
    a_x/g=-Ry and a_y/g=+Rx, hence Rx=theta_y and Ry=-theta_x.
    """
    return [GRAVITY_NORMAL_SIGN * float(theta_y), -GRAVITY_NORMAL_SIGN * float(theta_x)]


def plate_tilt_to_effective_slope(rx: float, ry: float) -> List[float]:
    """Inverse of :func:`effective_slope_to_plate_tilt`."""
    return [-GRAVITY_NORMAL_SIGN * float(ry), GRAVITY_NORMAL_SIGN * float(rx)]


def unwrap_near(value_deg: float, reference_deg: float) -> float:
    return value_deg + 360.0 * round((reference_deg - value_deg) / 360.0)


def matrix_to_zyz_near(matrix: Sequence[Sequence[float]], reference: Sequence[float]) -> List[float]:
    """Convert a rotation matrix to an equivalent ZYZ triple nearest reference.

    ZYZ is singular at B=0/180 degrees.  Candidate enumeration and reference
    unwrapping avoids commanding a needless 180/360-degree wrist jump.
    """
    r22 = clamp(float(matrix[2][2]), -1.0, 1.0)
    beta = math.acos(r22)
    sb = math.sin(beta)
    candidates: List[Tuple[float, float, float]] = []
    if abs(sb) > 1.0e-8:
        alpha = math.atan2(matrix[1][2], matrix[0][2])
        gamma = math.atan2(matrix[2][1], -matrix[2][0])
        candidates.append(tuple(map(math.degrees, (alpha, beta, gamma))))
        candidates.append(tuple(map(math.degrees, (alpha + math.pi, -beta, gamma + math.pi))))
    elif r22 > 0.0:
        total = math.degrees(math.atan2(matrix[1][0], matrix[0][0]))
        gamma = reference[2]
        candidates.append((total - gamma, 0.0, gamma))
        candidates.append((reference[0], 0.0, total - reference[0]))
    else:
        difference = math.degrees(math.atan2(-matrix[1][0], -matrix[0][0]))
        gamma = reference[2]
        candidates.append((difference + gamma, 180.0, gamma))
        candidates.append((reference[0], 180.0, reference[0] - difference))

    best: Optional[List[float]] = None
    best_cost = float("inf")
    for raw in candidates:
        candidate = [unwrap_near(raw[i], reference[i]) for i in range(3)]
        cost = sum((candidate[i] - reference[i]) ** 2 for i in range(3))
        if cost < best_cost:
            best, best_cost = candidate, cost
    return best if best is not None else list(reference)


def matrix_to_fixed_rpy_near(matrix: Sequence[Sequence[float]], reference: Sequence[float]) -> List[float]:
    """Inverse of Rz(yaw)*Ry(pitch)*Rx(roll), choosing the nearest branch."""
    pitch = math.asin(clamp(-float(matrix[2][0]), -1.0, 1.0))
    cp = math.cos(pitch)
    candidates: List[Tuple[float, float, float]] = []
    if abs(cp) > 1.0e-8:
        roll = math.atan2(matrix[2][1], matrix[2][2])
        yaw = math.atan2(matrix[1][0], matrix[0][0])
        candidates.append(tuple(map(math.degrees, (roll, pitch, yaw))))
        alternate_pitch = math.pi - pitch if pitch >= 0.0 else -math.pi - pitch
        candidates.append(tuple(map(math.degrees, (roll + math.pi, alternate_pitch, yaw + math.pi))))
    else:
        # At gimbal lock preserve the reference roll and solve the coupled yaw.
        roll = math.radians(reference[0])
        if pitch > 0.0:
            coupled = math.atan2(matrix[0][1], matrix[1][1])
            yaw = roll - coupled
        else:
            coupled = math.atan2(-matrix[0][1], matrix[1][1])
            yaw = coupled - roll
        candidates.append(tuple(map(math.degrees, (roll, pitch, yaw))))
    best, best_cost = list(reference), float("inf")
    for raw in candidates:
        candidate = [unwrap_near(raw[index], reference[index]) for index in range(3)]
        cost = sum((candidate[index] - reference[index]) ** 2 for index in range(3))
        if cost < best_cost:
            best, best_cost = candidate, cost
    return best


def jacobian_singular_ratio(flat_values: Sequence[float]) -> Optional[float]:
    """Return sigma_min/sigma_max for the 6x6 BASE Jacobian.

    Doosan translational Jacobian rows use millimetre-scale values, so they are
    converted to metres before combining them with rotational rows.  A Jacobi
    eigensolver avoids a NumPy dependency in the ROS deployment.
    """
    if len(flat_values) != 36 or not finite(flat_values):
        return None
    jacobian = [[float(flat_values[6 * row + column]) for column in range(6)] for row in range(6)]
    for row in range(3):
        jacobian[row] = [value / 1000.0 for value in jacobian[row]]
    symmetric = [
        [sum(jacobian[row][k] * jacobian[column][k] for k in range(6)) for column in range(6)]
        for row in range(6)
    ]
    for _iteration in range(100):
        p, q, largest = 0, 1, 0.0
        for row in range(6):
            for column in range(row + 1, 6):
                value = abs(symmetric[row][column])
                if value > largest:
                    p, q, largest = row, column, value
        if largest < 1.0e-14:
            break
        app, aqq, apq = symmetric[p][p], symmetric[q][q], symmetric[p][q]
        tau = (aqq - app) / (2.0 * apq)
        tangent = (1.0 if tau >= 0.0 else -1.0) / (abs(tau) + math.sqrt(1.0 + tau * tau))
        cosine = 1.0 / math.sqrt(1.0 + tangent * tangent)
        sine = tangent * cosine
        for index in range(6):
            if index in (p, q):
                continue
            aip, aiq = symmetric[index][p], symmetric[index][q]
            symmetric[index][p] = symmetric[p][index] = cosine * aip - sine * aiq
            symmetric[index][q] = symmetric[q][index] = sine * aip + cosine * aiq
        symmetric[p][p] = app - tangent * apq
        symmetric[q][q] = aqq + tangent * apq
        symmetric[p][q] = symmetric[q][p] = 0.0
    eigenvalues = [max(0.0, symmetric[index][index]) for index in range(6)]
    largest = max(eigenvalues)
    if largest <= EPS:
        return 0.0
    return math.sqrt(min(eigenvalues) / largest)


def sample_mean(rows: Sequence[Sequence[float]], width: int) -> List[float]:
    if not rows:
        return [0.0] * width
    return [sum(float(row[i]) for row in rows) / len(rows) for i in range(width)]


def sample_std(rows: Sequence[Sequence[float]], means: Sequence[float]) -> List[float]:
    if len(rows) < 2:
        return [0.0] * len(means)
    return [
        math.sqrt(sum((float(row[i]) - means[i]) ** 2 for row in rows) / (len(rows) - 1))
        for i in range(len(means))
    ]


@dataclass
class AppConfig:
    robot_namespace: str = "dsr01"
    dry_run: bool = True
    sample_hz: float = 50.0
    control_hz: float = 10.0
    median_window: int = 5
    lpf_cutoff_hz: float = 3.0
    kalman_process_noise: float = 60.0
    kalman_measurement_noise_mm: float = 4.0
    outlier_sigma: float = 5.0
    outlier_floor_mm: float = 8.0
    deadzone_mm: float = 1.5

    plate_radius_mm: float = 150.0
    ball_radius_mm: float = 20.0
    ball_edge_margin_mm: float = 5.0
    # Golf-ball upper reference; replace with the measured ball mass in kg.
    ball_mass_kg: float = 0.04593
    ball_inertia_ratio: float = 0.40  # solid sphere I/(mR^2)=2/5
    # Internal plate x/y/z mean physical Tool +Y/+Z/+X, respectively.
    surface_z_mm: float = 0.0
    tcp_to_plate_x_mm: float = 0.0
    tcp_to_plate_y_mm: float = 0.0
    tcp_to_plate_z_mm: float = 0.0
    plate_roll_deg: float = DEFAULT_PLATE_RPY_DEG[0]
    plate_pitch_deg: float = DEFAULT_PLATE_RPY_DEG[1]
    plate_yaw_deg: float = DEFAULT_PLATE_RPY_DEG[2]

    min_normal_force_n: float = 0.15
    min_normal_ratio: float = 0.30
    max_normal_ratio: float = 2.50
    residual_moment_limit_nm: float = 0.04
    max_position_sigma_mm: float = 12.0
    confidence_min: float = 0.70
    invalid_grace_samples: int = 3
    raw_safety_grace_s: float = 0.12

    kp: float = 2.2
    ki: float = 0.0
    kd: float = 1.5
    integral_limit_m_s: float = 0.08
    translation_priority: float = 0.85
    tilt_assist: float = 1.0
    return_kp: float = 1.0
    return_kd: float = 1.4
    max_translation_mm: float = 35.0
    max_translation_speed_mm_s: float = 25.0
    max_translation_acc_mm_s2: float = 70.0
    max_translation_jerk_mm_s3: float = 350.0
    max_tilt_deg: float = 2.0
    max_tilt_rate_deg_s: float = 4.0
    max_tilt_acc_deg_s2: float = 15.0
    auto_trim_enabled: bool = False
    auto_trim_rate_deg_per_mm_s: float = 0.0005
    auto_trim_limit_deg: float = 0.8
    auto_trim_evaluation_s: float = 3.0
    auto_trim_rollback_ratio: float = 0.15

    motion_linear_vel_mm_s: float = 25.0
    motion_angular_vel_deg_s: float = 4.0
    motion_linear_acc_mm_s2: float = 80.0
    motion_angular_acc_deg_s2: float = 15.0
    motion_joint_vel_deg_s: float = 8.0
    motion_joint_acc_deg_s2: float = 15.0
    max_tcp_linear_speed_mm_s: float = 40.0
    max_tcp_angular_speed_deg_s: float = 8.0
    max_tcp_linear_acc_mm_s2: float = 120.0
    max_tcp_angular_acc_deg_s2: float = 30.0
    max_observed_joint_speed_deg_s: float = 25.0
    max_observed_joint_acc_deg_s2: float = 120.0

    comm_timeout_s: float = 0.40
    service_timeout_s: float = 1.50
    motion_start_timeout_s: float = 5.0
    rt_sync_slop_s: float = 0.08
    singularity_min: float = 0.02
    jacobian_min_ratio: float = 0.010
    wrist_singularity_margin_deg: float = 3.0
    joint_limit_margin_deg: float = 3.0
    workspace_margin_mm: float = 10.0
    zero_samples: int = 100
    zero_max_tcp_speed_mm_s: float = 1.0
    zero_max_angular_speed_deg_s: float = 0.5
    zero_max_joint_speed_deg_s: float = 0.5
    validation_distance_mm: float = 60.0
    validation_tolerance_mm: float = 15.0
    validation_sigma_ratio: float = 5.0
    settling_band_mm: float = 8.0
    settling_dwell_s: float = 2.0

    workspace_min: List[float] = field(default_factory=lambda: [-800.0, -800.0, 50.0])
    workspace_max: List[float] = field(default_factory=lambda: [800.0, 800.0, 900.0])
    joint_min: List[float] = field(default_factory=lambda: [-360.0, -95.0, -135.0, -360.0, -135.0, -360.0])
    joint_max: List[float] = field(default_factory=lambda: [360.0, 95.0, 135.0, 360.0, 135.0, 360.0])
    home_joint: List[float] = field(default_factory=lambda: [0.0, 0.0, 90.0, 0.0, 90.0, 0.0])

    def normalize(self) -> None:
        for item in fields(self):
            value = getattr(self, item.name)
            if isinstance(value, (int, float)) and not isinstance(value, bool) and not math.isfinite(float(value)):
                raise ValueError(f"{item.name}은 NaN/Inf일 수 없습니다")
        configured_plate_rpy = (
            float(self.plate_roll_deg),
            float(self.plate_pitch_deg),
            float(self.plate_yaw_deg),
        )
        if any(
            abs(actual - required) > 1.0e-6
            for actual, required in zip(configured_plate_rpy, DEFAULT_PLATE_RPY_DEG)
        ):
            raise ValueError(
                "이 장착의 plate RPY는 90/0/90으로 고정입니다 "
                "(plate xyz=Tool +Y/+Z/+X)"
            )
        self.plate_roll_deg, self.plate_pitch_deg, self.plate_yaw_deg = DEFAULT_PLATE_RPY_DEG
        self.robot_namespace = self.robot_namespace.strip().strip("/") or "dsr01"
        self.sample_hz = clamp(float(self.sample_hz), 10.0, 100.0)
        # AlterMotion's documented minimum path cycle is 100 ms.
        requested_control_hz = clamp(float(self.control_hz), 2.0, 10.0)
        # AlterMotion generates a path every n*100 ms.  Quantizing the GUI
        # rate to exactly 10/n keeps its command period and limit_dPOS_per
        # speed interpretation identical.
        alter_n = max(1, min(5, int(math.ceil(10.0 / requested_control_hz - 1.0e-12))))
        self.control_hz = 10.0 / alter_n
        self.median_window = max(1, min(31, int(round(self.median_window))))
        if self.median_window % 2 == 0:
            self.median_window += 1
        self.lpf_cutoff_hz = clamp(float(self.lpf_cutoff_hz), 0.05, 0.45 * self.sample_hz)
        strictly_positive = (
            "kalman_process_noise", "kalman_measurement_noise_mm", "outlier_sigma", "outlier_floor_mm",
            "plate_radius_mm", "ball_radius_mm", "ball_mass_kg", "ball_inertia_ratio",
            "min_normal_force_n", "residual_moment_limit_nm", "max_position_sigma_mm",
            "raw_safety_grace_s",
            "integral_limit_m_s", "return_kp", "return_kd", "max_translation_mm",
            "max_translation_speed_mm_s", "max_translation_acc_mm_s2", "max_translation_jerk_mm_s3",
            "max_tilt_rate_deg_s", "max_tilt_acc_deg_s2", "motion_linear_vel_mm_s", "motion_angular_vel_deg_s",
            "motion_linear_acc_mm_s2", "motion_angular_acc_deg_s2", "motion_joint_vel_deg_s",
            "motion_joint_acc_deg_s2", "max_tcp_linear_speed_mm_s", "max_tcp_angular_speed_deg_s",
            "max_tcp_linear_acc_mm_s2", "max_tcp_angular_acc_deg_s2",
            "max_observed_joint_speed_deg_s", "max_observed_joint_acc_deg_s2",
            "comm_timeout_s", "service_timeout_s", "motion_start_timeout_s",
            "rt_sync_slop_s",
            "jacobian_min_ratio",
            "joint_limit_margin_deg", "workspace_margin_mm", "zero_max_tcp_speed_mm_s",
            "zero_max_angular_speed_deg_s", "zero_max_joint_speed_deg_s",
            "validation_distance_mm", "validation_tolerance_mm", "validation_sigma_ratio",
            "settling_band_mm", "settling_dwell_s",
        )
        nonnegative = (
            "deadzone_mm", "ball_edge_margin_mm", "kp", "ki", "kd", "singularity_min", "wrist_singularity_margin_deg",
            "auto_trim_rate_deg_per_mm_s", "auto_trim_limit_deg", "max_tilt_deg",
        )
        for name in strictly_positive:
            if float(getattr(self, name)) <= 0.0:
                raise ValueError(f"{name}은 0보다 커야 합니다")
        for name in nonnegative:
            if float(getattr(self, name)) < 0.0:
                raise ValueError(f"{name}은 0 이상이어야 합니다")
        self.kp, self.ki, self.kd = float(self.kp), float(self.ki), float(self.kd)
        self.kalman_process_noise = float(self.kalman_process_noise)
        self.kalman_measurement_noise_mm = float(self.kalman_measurement_noise_mm)
        self.outlier_sigma, self.outlier_floor_mm = float(self.outlier_sigma), float(self.outlier_floor_mm)
        self.deadzone_mm = float(self.deadzone_mm)
        self.ball_mass_kg = clamp(float(self.ball_mass_kg), 0.005, 5.0)
        self.plate_radius_mm = clamp(float(self.plate_radius_mm), 10.0, 2000.0)
        self.ball_radius_mm = clamp(float(self.ball_radius_mm), 1.0, 0.95 * self.plate_radius_mm)
        self.ball_edge_margin_mm = float(self.ball_edge_margin_mm)
        if self.plate_radius_mm - self.ball_radius_mm - self.ball_edge_margin_mm < 1.0:
            raise ValueError("엣지 margin 후 공 중심 안전 반경이 1 mm 이상이어야 합니다")
        if self.validation_distance_mm > self.plate_radius_mm - self.ball_radius_mm - self.ball_edge_margin_mm:
            raise ValueError("validation_distance_mm가 안전 공 중심 반경을 넘습니다")
        self.ball_inertia_ratio = clamp(float(self.ball_inertia_ratio), 0.05, 1.5)
        self.translation_priority = clamp(float(self.translation_priority), 0.0, 1.0)
        self.tilt_assist = clamp(float(self.tilt_assist), 0.0, 1.0)
        self.max_tilt_deg = clamp(float(self.max_tilt_deg), 0.0, 5.0)
        self.max_tilt_rate_deg_s = clamp(float(self.max_tilt_rate_deg_s), 0.05, 20.0)
        self.max_tilt_acc_deg_s2 = clamp(float(self.max_tilt_acc_deg_s2), 0.1, 200.0)
        self.max_translation_mm = clamp(float(self.max_translation_mm), 0.1, 200.0)
        self.max_translation_speed_mm_s = clamp(float(self.max_translation_speed_mm_s), 0.1, 250.0)
        self.max_translation_acc_mm_s2 = clamp(float(self.max_translation_acc_mm_s2), 0.1, 1000.0)
        self.max_translation_jerk_mm_s3 = clamp(float(self.max_translation_jerk_mm_s3), 0.1, 10000.0)
        self.auto_trim_limit_deg = clamp(float(self.auto_trim_limit_deg), 0.0, self.max_tilt_deg)
        self.auto_trim_evaluation_s = clamp(float(self.auto_trim_evaluation_s), 1.0, 30.0)
        self.auto_trim_rollback_ratio = clamp(float(self.auto_trim_rollback_ratio), 0.01, 1.0)
        self.motion_linear_vel_mm_s = clamp(float(self.motion_linear_vel_mm_s), 0.1, 250.0)
        self.motion_angular_vel_deg_s = clamp(float(self.motion_angular_vel_deg_s), 0.1, 30.0)
        self.motion_linear_acc_mm_s2 = clamp(float(self.motion_linear_acc_mm_s2), 0.1, 1000.0)
        self.motion_angular_acc_deg_s2 = clamp(float(self.motion_angular_acc_deg_s2), 0.1, 100.0)
        self.motion_joint_vel_deg_s = clamp(float(self.motion_joint_vel_deg_s), 0.1, 30.0)
        self.motion_joint_acc_deg_s2 = clamp(float(self.motion_joint_acc_deg_s2), 0.1, 100.0)
        self.max_tcp_linear_speed_mm_s = clamp(float(self.max_tcp_linear_speed_mm_s), 1.0, 250.0)
        self.max_tcp_angular_speed_deg_s = clamp(float(self.max_tcp_angular_speed_deg_s), 0.5, 30.0)
        self.max_tcp_linear_acc_mm_s2 = clamp(float(self.max_tcp_linear_acc_mm_s2), 1.0, 1000.0)
        self.max_tcp_angular_acc_deg_s2 = clamp(float(self.max_tcp_angular_acc_deg_s2), 1.0, 200.0)
        self.max_observed_joint_speed_deg_s = clamp(
            float(self.max_observed_joint_speed_deg_s), 1.0, 180.0
        )
        self.max_observed_joint_acc_deg_s2 = clamp(
            float(self.max_observed_joint_acc_deg_s2), 1.0, 1000.0
        )
        if self.max_tcp_linear_speed_mm_s <= self.max_translation_speed_mm_s:
            raise ValueError("max TCP linear speed는 Alter translation speed보다 커야 합니다")
        if self.max_tcp_angular_speed_deg_s <= self.max_tilt_rate_deg_s:
            raise ValueError("max TCP angular speed는 Alter tilt rate보다 커야 합니다")
        if self.max_tcp_linear_acc_mm_s2 <= self.max_translation_acc_mm_s2:
            raise ValueError("max TCP linear acceleration은 Alter translation acceleration보다 커야 합니다")
        if self.max_tcp_angular_acc_deg_s2 <= self.max_tilt_acc_deg_s2:
            raise ValueError("max TCP angular acceleration은 Alter tilt acceleration보다 커야 합니다")
        if self.max_observed_joint_speed_deg_s < self.motion_joint_vel_deg_s:
            raise ValueError("observed joint speed limit는 MoveJ velocity 이상이어야 합니다")
        if self.max_observed_joint_acc_deg_s2 < self.motion_joint_acc_deg_s2:
            raise ValueError("observed joint acceleration limit는 MoveJ acceleration 이상이어야 합니다")
        braking_guard_mm = jerk_limited_braking_guard(
            self.max_translation_speed_mm_s,
            self.max_translation_acc_mm_s2,
            self.max_translation_jerk_mm_s3,
            1.0 / self.control_hz,
        )
        if braking_guard_mm >= self.max_translation_mm:
            raise ValueError(
                "max_translation_mm은 속도/가속도/jerk의 정지 거리"
                f"({braking_guard_mm:.2f} mm)보다 커야 합니다"
            )
        if self.max_tilt_deg > 0.0 and self.max_tilt_rate_deg_s / self.control_hz > self.max_tilt_deg:
            raise ValueError("max_tilt_deg는 최대 틸트 1주기 이동량 이상이어야 합니다")
        self.comm_timeout_s = clamp(float(self.comm_timeout_s), 0.10, 2.0)
        self.service_timeout_s = clamp(float(self.service_timeout_s), 0.25, 10.0)
        self.motion_start_timeout_s = clamp(float(self.motion_start_timeout_s), 1.0, 30.0)
        self.rt_sync_slop_s = clamp(float(self.rt_sync_slop_s), 0.001, min(0.10, 0.5 * self.comm_timeout_s))
        self.confidence_min = clamp(float(self.confidence_min), 0.0, 1.0)
        self.raw_safety_grace_s = clamp(float(self.raw_safety_grace_s), 0.02, 0.20)
        self.jacobian_min_ratio = clamp(float(self.jacobian_min_ratio), 1.0e-6, 0.5)
        self.min_normal_force_n = clamp(float(self.min_normal_force_n), 0.001, 100.0)
        if self.min_normal_ratio < 0.0 or self.max_normal_ratio <= self.min_normal_ratio:
            raise ValueError("0 <= min_normal_ratio < max_normal_ratio이어야 합니다")
        self.zero_samples = max(20, min(1000, int(self.zero_samples)))
        self.invalid_grace_samples = max(1, min(20, int(self.invalid_grace_samples)))
        for name in ("workspace_min", "workspace_max"):
            values = list(getattr(self, name))
            if len(values) != 3:
                raise ValueError(f"{name}은 정확히 3개 값이어야 합니다")
            setattr(self, name, [float(v) for v in values])
        for name in ("joint_min", "joint_max", "home_joint"):
            values = list(getattr(self, name))
            if len(values) != 6:
                raise ValueError(f"{name}은 정확히 6개 값이어야 합니다")
            setattr(self, name, [float(v) for v in values])
        if not finite(self.workspace_min + self.workspace_max + self.joint_min + self.joint_max + self.home_joint):
            raise ValueError("workspace/joint/home 값은 유한수여야 합니다")
        for i, axis in enumerate("XYZ"):
            if self.workspace_min[i] + 2.0 * self.workspace_margin_mm >= self.workspace_max[i]:
                raise ValueError(f"workspace {axis} min/max/margin 순서가 잘못되었습니다")
        for i in range(6):
            if self.joint_min[i] + 2.0 * self.joint_limit_margin_deg >= self.joint_max[i]:
                raise ValueError(f"J{i + 1} min/max/margin 순서가 잘못되었습니다")
            if not self.joint_min[i] <= self.home_joint[i] <= self.joint_max[i]:
                raise ValueError(f"Home J{i + 1}이 joint limit 범위 밖입니다")

    @classmethod
    def from_mapping(cls, mapping: Dict[str, Any]) -> "AppConfig":
        allowed = {item.name for item in fields(cls)}
        cfg = cls(**{key: value for key, value in mapping.items() if key in allowed})
        cfg.normalize()
        return cfg


@dataclass
class RobotSample:
    timestamp: float
    joint_deg: List[float]
    joint_vel_deg_s: List[float]
    tcp_pose: List[float]
    tcp_vel: List[float]
    wrench: List[float]
    rotation_base_tcp: List[List[float]]
    robot_state: Optional[int]
    singularity: Optional[float]
    source: str
    jacobian_ratio: Optional[float] = None
    disconnected: bool = False
    robot_state_timestamp: float = 0.0
    tcp_velocity_timestamp: float = 0.0
    joint_velocity_timestamp: float = 0.0
    trusted_rt: bool = False


@dataclass
class PositionEstimate:
    timestamp: float = 0.0
    raw_x_mm: float = float("nan")
    raw_y_mm: float = float("nan")
    filtered_x_mm: float = float("nan")
    filtered_y_mm: float = float("nan")
    velocity_x_mm_s: float = 0.0
    velocity_y_mm_s: float = 0.0
    wrench_plate: List[float] = field(default_factory=lambda: [0.0] * 6)
    normal_ratio: float = 0.0
    residual_nm: float = float("inf")
    sigma_mm: float = float("inf")
    confidence: float = 0.0
    confidence_label: str = "이상"
    valid: bool = False
    ball_present: bool = False
    reason: str = "Zeroing 필요"
    outlier_rejected: bool = False


@dataclass
class ControlOutput:
    timestamp: float = 0.0
    translation_x_mm: float = 0.0
    translation_y_mm: float = 0.0
    translation_vx_mm_s: float = 0.0
    translation_vy_mm_s: float = 0.0
    translation_ax_mm_s2: float = 0.0
    translation_ay_mm_s2: float = 0.0
    tilt_rx_deg: float = 0.0
    tilt_ry_deg: float = 0.0
    desired_ax_m_s2: float = 0.0
    desired_ay_m_s2: float = 0.0
    trim_rx_deg: float = 0.0
    trim_ry_deg: float = 0.0
    mode: str = "OFF"


@dataclass
class PerformanceMetrics:
    rmse_mm: float = float("nan")
    current_error_mm: float = float("nan")
    overshoot_mm: float = 0.0
    settling_time_s: float = float("nan")
    settled: bool = False
    best_rmse_mm: float = float("inf")
    best_trim: List[float] = field(default_factory=lambda: [0.0, 0.0])


@dataclass
class RuntimeState:
    connected_requested: bool = False
    connected: bool = False
    topics_ready: bool = False
    rt_publishers_unique: bool = False
    rt_graph_verified_at: float = 0.0
    services_ready: bool = False
    gripper_discovered: bool = False
    gripper_verified: bool = False
    tracking_enabled: bool = True
    auto_balance: bool = False
    software_stop_latched: bool = False
    stop_pending: bool = False
    stop_acknowledged: bool = False
    stop_acknowledged_at: float = 0.0
    stop_settle_frames: int = 0
    last_stop_settled_at: float = 0.0
    stop_requested_at: float = 0.0
    stop_request_id: int = 0
    stop_mode: int = 0
    fault_latched: bool = False
    fault_message: str = ""
    executor_failure_latched: bool = False
    physical_estop_required: bool = False
    physical_estop_verified: bool = False
    controller_safety_verified: bool = False
    geometry_verified: bool = False
    home_confirmed: bool = False
    joint_alter_experimental_ack: bool = False
    zeroed: bool = False
    zeroing: bool = False
    zeroing_progress: float = 0.0
    validation_passed: bool = False
    validation_status: str = "미수행"
    state_source: str = "없음"
    service_prefix: str = "미발견"
    raw_topic_hz: float = 0.0
    effective_sample_hz: float = 0.0
    robot_state_text: str = "UNKNOWN"
    last_update: float = 0.0
    last_event: str = "시작됨"
    logging: bool = False
    logging_path: str = ""
    baseline_motion_active: bool = False
    baseline_motion_kind: str = ""
    handoff_pending: bool = False
    manual_motion_active: bool = False
    alter_enabled: bool = False
    alter_disable_pending: bool = False
    alter_disable_request_id: int = 0
    unresolved_motion_requests: int = 0


@dataclass
class PendingServiceCall:
    future: Any
    started: float
    tag: str
    key: str
    generation: int
    failure_requests_stop: bool
    restart_guarded: bool = False


class AxisKalman:
    """Two-state constant-velocity Kalman filter without third-party modules."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.position = 0.0
        self.velocity = 0.0
        self.p00, self.p01, self.p10, self.p11 = 1.0e4, 0.0, 0.0, 1.0e4
        self.initialized = False

    def update(self, measurement: float, dt: float, process_noise: float, measurement_sigma: float) -> Tuple[float, float]:
        dt = clamp(dt, 1.0e-4, 0.5)
        q = max(1.0e-9, process_noise)
        if not self.initialized:
            self.position = measurement
            self.velocity = 0.0
            self.p00 = max(1.0, measurement_sigma * measurement_sigma)
            self.p11 = 100.0
            self.initialized = True
            return self.position, self.velocity

        self.position += dt * self.velocity
        p00 = self.p00 + dt * (self.p10 + self.p01) + dt * dt * self.p11 + q * dt ** 3 / 3.0
        p01 = self.p01 + dt * self.p11 + q * dt * dt / 2.0
        p10 = self.p10 + dt * self.p11 + q * dt * dt / 2.0
        p11 = self.p11 + q * dt

        r = max(1.0e-9, measurement_sigma * measurement_sigma)
        innovation_variance = p00 + r
        k0, k1 = p00 / innovation_variance, p10 / innovation_variance
        innovation = measurement - self.position
        self.position += k0 * innovation
        self.velocity += k1 * innovation
        self.p00 = (1.0 - k0) * p00
        self.p01 = (1.0 - k0) * p01
        self.p10 = p10 - k1 * p00
        self.p11 = p11 - k1 * p01
        return self.position, self.velocity


class WrenchPositionEstimator:
    def __init__(self) -> None:
        self.baseline = [0.0] * 6
        self.baseline_sigma = [float("inf")] * 6
        self.zeroed = False
        self.zero_requested = False
        self.zero_samples_buffer: List[List[float]] = []
        self.zero_error = ""
        self.raw_x: Deque[float] = deque(maxlen=5)
        self.raw_y: Deque[float] = deque(maxlen=5)
        self.innovation_x: Deque[float] = deque(maxlen=31)
        self.innovation_y: Deque[float] = deque(maxlen=31)
        self.kx, self.ky = AxisKalman(), AxisKalman()
        self.lpf_x: Optional[float] = None
        self.lpf_y: Optional[float] = None
        self.last_time: Optional[float] = None
        self.filter_signature: Tuple[Any, ...] = ()
        self.consecutive_outliers = 0
        self.absent_samples = 0

    def reset_filters(self) -> None:
        self.raw_x.clear()
        self.raw_y.clear()
        self.innovation_x.clear()
        self.innovation_y.clear()
        self.kx.reset()
        self.ky.reset()
        self.lpf_x = self.lpf_y = None
        self.last_time = None
        self.consecutive_outliers = 0

    def invalidate_zero(self) -> None:
        self.zeroed = False
        self.zero_requested = False
        self.zero_samples_buffer.clear()
        self.baseline = [0.0] * 6
        self.baseline_sigma = [float("inf")] * 6
        self.reset_filters()

    def begin_zero(self) -> None:
        self.zero_requested = True
        self.zero_samples_buffer.clear()
        self.zero_error = ""
        self.reset_filters()

    @staticmethod
    def plate_rotation(cfg: AppConfig) -> List[List[float]]:
        return fixed_rpy_matrix(cfg.plate_roll_deg, cfg.plate_pitch_deg, cfg.plate_yaw_deg)

    def transform_wrench(self, sample: RobotSample, cfg: AppConfig) -> List[float]:
        """Transform wrench to plate axes and shift moment from TCP to plate origin."""
        force_raw, moment_raw = sample.wrench[:3], sample.wrench[3:6]
        r_bt = sample.rotation_base_tcp
        r_tb = transpose(r_bt)
        force_tcp = mat_vec(r_tb, force_raw)
        if sample.source.startswith("legacy"):
            # Official Humble RobotState.actual_ett is mixed: force in BASE,
            # moment in TOOL.  Current selected RT external_tcp_force is all BASE.
            moment_tcp = list(moment_raw)
        else:
            moment_tcp = mat_vec(r_tb, moment_raw)

        r_tp = self.plate_rotation(cfg)  # plate axes expressed in TCP
        r_pt = transpose(r_tp)
        force_plate = mat_vec(r_pt, force_tcp)
        moment_tcp_plate = mat_vec(r_pt, moment_tcp)
        p_tcp_to_plate_tcp_m = [
            cfg.tcp_to_plate_x_mm / 1000.0,
            cfg.tcp_to_plate_y_mm / 1000.0,
            cfg.tcp_to_plate_z_mm / 1000.0,
        ]
        p_tcp_to_plate_plate_m = mat_vec(r_pt, p_tcp_to_plate_tcp_m)
        moment_plate_origin = vsub(moment_tcp_plate, cross(p_tcp_to_plate_plate_m, force_plate))
        return force_plate + moment_plate_origin

    def process(self, sample: RobotSample, cfg: AppConfig, control_active: bool) -> PositionEstimate:
        estimate = PositionEstimate(timestamp=sample.timestamp)
        if len(sample.wrench) != 6 or not finite(sample.wrench):
            estimate.reason = "wrench NaN/결손"
            return estimate
        if len(sample.tcp_pose) != 6 or not finite(sample.tcp_pose):
            estimate.reason = "TCP pose NaN/결손"
            return estimate

        wrench_unzeroed = self.transform_wrench(sample, cfg)
        tcp_speed = norm(sample.tcp_vel[:3]) if finite(sample.tcp_vel[:3]) else float("inf")
        angular_speed = norm(sample.tcp_vel[3:6]) if finite(sample.tcp_vel[3:6]) else float("inf")
        joint_speed = max((abs(value) for value in sample.joint_vel_deg_s[:6]), default=float("inf"))
        if self.zero_requested:
            if control_active:
                self.zero_requested = False
                self.zero_error = "제어 중 Zeroing 금지"
            elif sample.robot_state != 1:
                self.zero_samples_buffer.clear()
                self.zero_error = "로봇 STANDBY에서만 Zeroing 가능"
            elif (
                tcp_speed > cfg.zero_max_tcp_speed_mm_s
                or angular_speed > cfg.zero_max_angular_speed_deg_s
                or joint_speed > cfg.zero_max_joint_speed_deg_s
            ):
                self.zero_samples_buffer.clear()
                self.zero_error = "선형/각/관절 움직임: 정지 후 공을 제거하세요"
            else:
                self.zero_error = ""
                self.zero_samples_buffer.append(wrench_unzeroed)
                if len(self.zero_samples_buffer) >= cfg.zero_samples:
                    self.baseline = sample_mean(self.zero_samples_buffer, 6)
                    self.baseline_sigma = sample_std(self.zero_samples_buffer, self.baseline)
                    self.zeroed = True
                    self.zero_requested = False
                    self.zero_samples_buffer.clear()
                    self.reset_filters()

        estimate.wrench_plate = vsub(wrench_unzeroed, self.baseline) if self.zeroed else wrench_unzeroed
        if not self.zeroed:
            estimate.reason = self.zero_error or "공 제거 후 Zeroing 필요"
            return estimate

        fx, fy, fz, mx, my, mz = estimate.wrench_plate
        # Under the installed frame contract these local components are
        #   (fx, fy, fz) = (Tool Fy, Tool Fz, Tool Fx)
        #   (mx, my, mz) = (Tool My, Tool Mz, Tool Mx).
        # Therefore the generic plate-plane equations below are exactly
        #   Tool Y = (h*Fy - Mz)/Fx
        #   Tool Z = (My + h*Fz)/Fx.
        expected_normal = cfg.ball_mass_kg * G
        abs_fz = abs(fz)
        estimate.normal_ratio = abs_fz / max(expected_normal, EPS)
        if abs_fz < cfg.min_normal_force_n:
            self.absent_samples += 1
            if not control_active and self.absent_samples >= max(3, int(0.2 * cfg.sample_hz)):
                self.reset_filters()
            estimate.reason = "법선 힘 부족/공 없음"
            return estimate
        self.absent_samples = 0

        h = cfg.surface_z_mm / 1000.0
        x_m = (h * fx - my) / fz
        y_m = (mx + h * fy) / fz
        x_mm, y_mm = 1000.0 * x_m, 1000.0 * y_m
        estimate.raw_x_mm, estimate.raw_y_mm = x_mm, y_mm
        estimate.residual_nm = abs(mz - (x_m * fy - y_m * fx))
        usable_radius = cfg.plate_radius_mm - cfg.ball_radius_mm
        safe_radius = usable_radius - cfg.ball_edge_margin_mm
        radius = math.hypot(x_mm, y_mm)
        estimate.ball_present = (
            estimate.normal_ratio >= cfg.min_normal_ratio
            and estimate.normal_ratio <= cfg.max_normal_ratio
            and radius <= safe_radius
        )

        sigma_m = max(self.baseline_sigma[3], self.baseline_sigma[4], 1.0e-6)
        sigma_f = max(self.baseline_sigma[2], 1.0e-6)
        estimate.sigma_mm = 1000.0 * math.sqrt(sigma_m ** 2 + (max(abs(x_m), abs(y_m)) * sigma_f) ** 2) / abs_fz

        force_score = 1.0 if cfg.min_normal_ratio <= estimate.normal_ratio <= cfg.max_normal_ratio else 0.0
        residual_score = clamp(1.0 - estimate.residual_nm / max(cfg.residual_moment_limit_nm, EPS), 0.0, 1.0)
        noise_score = clamp(1.0 - estimate.sigma_mm / max(cfg.max_position_sigma_mm, EPS), 0.0, 1.0)
        radius_score = clamp((safe_radius - radius) / max(cfg.validation_tolerance_mm, 1.0), 0.0, 1.0)
        estimate.confidence = 0.35 * force_score + 0.25 * residual_score + 0.25 * noise_score + 0.15 * radius_score

        signature = (cfg.median_window, round(cfg.sample_hz, 3))
        if signature != self.filter_signature:
            self.raw_x = deque(list(self.raw_x)[-cfg.median_window :], maxlen=cfg.median_window)
            self.raw_y = deque(list(self.raw_y)[-cfg.median_window :], maxlen=cfg.median_window)
            self.filter_signature = signature

        rejected = False
        if len(self.raw_x) >= 3:
            center_x, center_y = statistics.median(self.raw_x), statistics.median(self.raw_y)
            mad_x = statistics.median(abs(v - center_x) for v in self.raw_x)
            mad_y = statistics.median(abs(v - center_y) for v in self.raw_y)
            threshold_x = max(cfg.outlier_floor_mm, cfg.outlier_sigma * 1.4826 * max(mad_x, 0.25))
            threshold_y = max(cfg.outlier_floor_mm, cfg.outlier_sigma * 1.4826 * max(mad_y, 0.25))
            rejected = abs(x_mm - center_x) > threshold_x or abs(y_mm - center_y) > threshold_y

        estimate.outlier_rejected = rejected
        if rejected:
            self.consecutive_outliers += 1
            if control_active or self.consecutive_outliers < max(3, cfg.median_window):
                estimate.confidence *= 0.45
                estimate.reason = "이상치 제거"
                return estimate
            # While control is OFF, a sustained step is a likely deliberate
            # ball relocation/reacquisition rather than an endless spike.
            self.reset_filters()
            estimate.outlier_rejected = False
        else:
            self.consecutive_outliers = 0

        self.raw_x.append(x_mm)
        self.raw_y.append(y_mm)
        median_x, median_y = statistics.median(self.raw_x), statistics.median(self.raw_y)
        dt = 1.0 / cfg.sample_hz if self.last_time is None else clamp(sample.timestamp - self.last_time, 1.0e-4, 0.5)
        self.last_time = sample.timestamp
        alpha = 1.0 - math.exp(-2.0 * math.pi * cfg.lpf_cutoff_hz * dt)
        self.lpf_x = median_x if self.lpf_x is None else self.lpf_x + alpha * (median_x - self.lpf_x)
        self.lpf_y = median_y if self.lpf_y is None else self.lpf_y + alpha * (median_y - self.lpf_y)
        kx, vx = self.kx.update(self.lpf_x, dt, cfg.kalman_process_noise, cfg.kalman_measurement_noise_mm)
        ky, vy = self.ky.update(self.lpf_y, dt, cfg.kalman_process_noise, cfg.kalman_measurement_noise_mm)
        estimate.filtered_x_mm = 0.0 if abs(kx) < cfg.deadzone_mm else kx
        estimate.filtered_y_mm = 0.0 if abs(ky) < cfg.deadzone_mm else ky
        estimate.velocity_x_mm_s, estimate.velocity_y_mm_s = vx, vy

        estimate.valid = (
            estimate.ball_present
            and estimate.residual_nm <= cfg.residual_moment_limit_nm
            and estimate.sigma_mm <= cfg.max_position_sigma_mm
            and finite([estimate.filtered_x_mm, estimate.filtered_y_mm, vx, vy])
        )
        if not estimate.valid:
            estimate.confidence_label = "이상"
        elif estimate.confidence >= 0.75:
            estimate.confidence_label = "정상"
        elif estimate.confidence >= 0.45:
            estimate.confidence_label = "주의"
        else:
            estimate.confidence_label = "이상"
        estimate.reason = "정상" if estimate.valid else "신뢰도/물리 경계 위반"
        return estimate


class TranslationTiltController:
    """Translation-first allocator with bounded tilt residual authority.

    A horizontal translating plate can change relative ball position, but it
    cannot simultaneously restore both ball and plate DC positions.  The
    return-to-origin acceleration is therefore included in the translation
    command and only its residual is allocated to a small plate tilt.
    """

    def __init__(self) -> None:
        self.reset()

    def reset(self, keep_trim: bool = False) -> None:
        trim_x = getattr(self, "trim_effective_x_deg", 0.0) if keep_trim else 0.0
        trim_y = getattr(self, "trim_effective_y_deg", 0.0) if keep_trim else 0.0
        self.offset_x_m = self.offset_y_m = 0.0
        self.offset_vx_m_s = self.offset_vy_m_s = 0.0
        self.offset_ax_m_s2 = self.offset_ay_m_s2 = 0.0
        self.integral_x_m_s = self.integral_y_m_s = 0.0
        self.tilt_rx_deg = self.tilt_ry_deg = 0.0
        self.tilt_vrx_deg_s = self.tilt_vry_deg_s = 0.0
        self.trim_effective_x_deg, self.trim_effective_y_deg = trim_x, trim_y
        self.trim_window: Deque[float] = deque(maxlen=1000)
        self.trim_window_start: Optional[float] = None
        self.trim_best_rmse = float("inf")
        self.trim_best_xy = [trim_x, trim_y]

    def compute(self, estimate: PositionEstimate, cfg: AppConfig, dt: float) -> ControlOutput:
        # AlterMotion's path period is exactly n*100 ms.  Use that fixed
        # discrete period for the trajectory invariant; a variable timer-jitter
        # dt would invalidate the jerk-to-zero speed reserve from one step to
        # the next.  BalancerCore rejects a materially missed real-time cycle.
        del dt
        dt = 1.0 / cfg.control_hz
        # GUI limit reductions take effect before the next output.  Absolute
        # safety bounds take priority over preserving the old jerk trajectory.
        max_offset_m = cfg.max_translation_mm / 1000.0
        max_speed_m_s = cfg.max_translation_speed_mm_s / 1000.0
        max_acc_m_s2 = cfg.max_translation_acc_mm_s2 / 1000.0
        self.offset_x_m, self.offset_y_m = limit_norm(
            [self.offset_x_m, self.offset_y_m], max_offset_m
        )
        self.offset_vx_m_s, self.offset_vy_m_s = limit_norm(
            [self.offset_vx_m_s, self.offset_vy_m_s], max_speed_m_s
        )
        self.offset_ax_m_s2, self.offset_ay_m_s2 = limit_norm(
            [self.offset_ax_m_s2, self.offset_ay_m_s2], max_acc_m_s2
        )
        self.tilt_rx_deg, self.tilt_ry_deg = limit_norm(
            [self.tilt_rx_deg, self.tilt_ry_deg], cfg.max_tilt_deg
        )
        self.tilt_vrx_deg_s, self.tilt_vry_deg_s = limit_norm(
            [self.tilt_vrx_deg_s, self.tilt_vry_deg_s], cfg.max_tilt_rate_deg_s
        )
        self.trim_effective_x_deg = clamp(
            self.trim_effective_x_deg, -cfg.auto_trim_limit_deg, cfg.auto_trim_limit_deg
        )
        self.trim_effective_y_deg = clamp(
            self.trim_effective_y_deg, -cfg.auto_trim_limit_deg, cfg.auto_trim_limit_deg
        )
        ex, ey = estimate.filtered_x_mm / 1000.0, estimate.filtered_y_mm / 1000.0
        vx, vy = estimate.velocity_x_mm_s / 1000.0, estimate.velocity_y_mm_s / 1000.0
        self.integral_x_m_s = clamp(
            self.integral_x_m_s + ex * dt, -cfg.integral_limit_m_s, cfg.integral_limit_m_s
        )
        self.integral_y_m_s = clamp(
            self.integral_y_m_s + ey * dt, -cfg.integral_limit_m_s, cfg.integral_limit_m_s
        )
        desired_x = -cfg.kp * ex - cfg.kd * vx - cfg.ki * self.integral_x_m_s
        desired_y = -cfg.kp * ey - cfg.kd * vy - cfg.ki * self.integral_y_m_s
        k_roll = 1.0 / (1.0 + cfg.ball_inertia_ratio)

        target_ax = (
            -cfg.translation_priority * desired_x / k_roll
            - cfg.return_kp * self.offset_x_m
            - cfg.return_kd * self.offset_vx_m_s
        )
        target_ay = (
            -cfg.translation_priority * desired_y / k_roll
            - cfg.return_kp * self.offset_y_m
            - cfg.return_kd * self.offset_vy_m_s
        )
        max_acc = cfg.max_translation_acc_mm_s2 / 1000.0
        max_jerk_step = cfg.max_translation_jerk_mm_s3 / 1000.0 * dt
        target_ax, target_ay = limit_norm([target_ax, target_ay], max_acc)

        # Enter a conservative radial braking band early enough to reverse a
        # worst-case +A acceleration with the configured jerk and still stop
        # before the hard AlterMotion displacement envelope.  This removes the
        # old boundary velocity snap, which could violate the acceleration
        # budget in a single control cycle.
        max_speed = cfg.max_translation_speed_mm_s / 1000.0
        max_offset = cfg.max_translation_mm / 1000.0
        braking_guard = jerk_limited_braking_guard(
            max_speed,
            max_acc,
            cfg.max_translation_jerk_mm_s3 / 1000.0,
            dt,
        )
        position_vector = [self.offset_x_m, self.offset_y_m]
        position_radius = norm(position_vector)
        if position_radius >= max(0.0, max_offset - braking_guard) and position_radius > EPS:
            target_ax, target_ay = vscale(position_vector, -max_acc / position_radius)

        current_velocity = [self.offset_vx_m_s, self.offset_vy_m_s]
        old_acceleration = [self.offset_ax_m_s2, self.offset_ay_m_s2]
        delta_acceleration = limit_norm(
            [target_ax - old_acceleration[0], target_ay - old_acceleration[1]],
            max_jerk_step,
        )
        planned_acceleration = limit_norm(
            [
                old_acceleration[0] + delta_acceleration[0],
                old_acceleration[1] + delta_acceleration[1],
            ],
            max_acc,
        )

        # Jerk-feasible vector speed governor.  A state is viable when the
        # current speed plus the worst future speed gain while acceleration
        # slews to zero fits inside max_speed.  If the desired acceleration is
        # not viable, blend it toward the always-feasible jerk-limited decay
        # action.  Unlike projecting velocity after integration, this cannot
        # create an acceleration/jerk discontinuity at diagonal saturation.
        decay_step = limit_norm(old_acceleration, max_jerk_step)
        decay_acceleration = vsub(old_acceleration, decay_step)

        def speed_viable(acceleration: Sequence[float]) -> bool:
            candidate_velocity = [
                current_velocity[0] + float(acceleration[0]) * dt,
                current_velocity[1] + float(acceleration[1]) * dt,
            ]
            reserve = jerk_decay_velocity_reserve(
                norm(acceleration), max_jerk_step, dt
            )
            return norm(candidate_velocity) + reserve <= max_speed + 1.0e-12

        selected_acceleration = planned_acceleration
        if not speed_viable(planned_acceleration):
            low, high = 0.0, 1.0
            direction = vsub(planned_acceleration, decay_acceleration)
            selected_acceleration = list(decay_acceleration)
            for _iteration in range(48):
                middle = 0.5 * (low + high)
                candidate = vadd(decay_acceleration, vscale(direction, middle))
                if speed_viable(candidate):
                    low = middle
                    selected_acceleration = candidate
                else:
                    high = middle

        new_velocity = [
            current_velocity[0] + selected_acceleration[0] * dt,
            current_velocity[1] + selected_acceleration[1] * dt,
        ]
        self.offset_vx_m_s, self.offset_vy_m_s = new_velocity
        self.offset_ax_m_s2, self.offset_ay_m_s2 = selected_acceleration
        next_position = [
            self.offset_x_m + self.offset_vx_m_s * dt,
            self.offset_y_m + self.offset_vy_m_s * dt,
        ]
        # The braking invariant keeps this projection inactive during normal
        # operation; retain it only as a final floating-point hard envelope.
        self.offset_x_m, self.offset_y_m = limit_norm(next_position, max_offset)

        if cfg.auto_trim_enabled and estimate.confidence >= cfg.confidence_min:
            rate = cfg.auto_trim_rate_deg_per_mm_s
            self.trim_effective_x_deg = clamp(
                self.trim_effective_x_deg - rate * estimate.filtered_x_mm * dt,
                -cfg.auto_trim_limit_deg,
                cfg.auto_trim_limit_deg,
            )
            self.trim_effective_y_deg = clamp(
                self.trim_effective_y_deg - rate * estimate.filtered_y_mm * dt,
                -cfg.auto_trim_limit_deg,
                cfg.auto_trim_limit_deg,
            )
            # Bounded projected adaptation, evaluated against recent history.
            # A candidate bias is retained only when its window RMSE improves;
            # a materially worse window rolls back toward the best-known bias.
            now = estimate.timestamp
            if self.trim_window_start is None:
                self.trim_window_start = now
            self.trim_window.append(math.hypot(estimate.filtered_x_mm, estimate.filtered_y_mm))
            if now - self.trim_window_start >= cfg.auto_trim_evaluation_s and self.trim_window:
                window_rmse = math.sqrt(sum(value * value for value in self.trim_window) / len(self.trim_window))
                if window_rmse < self.trim_best_rmse:
                    self.trim_best_rmse = window_rmse
                    self.trim_best_xy = [self.trim_effective_x_deg, self.trim_effective_y_deg]
                elif window_rmse > self.trim_best_rmse * (1.0 + cfg.auto_trim_rollback_ratio):
                    self.trim_effective_x_deg = 0.5 * (
                        self.trim_effective_x_deg + self.trim_best_xy[0]
                    )
                    self.trim_effective_y_deg = 0.5 * (
                        self.trim_effective_y_deg + self.trim_best_xy[1]
                    )
                self.trim_window.clear()
                self.trim_window_start = now
        elif not cfg.auto_trim_enabled:
            self.trim_window.clear()
            self.trim_window_start = None
            trim_step = cfg.max_tilt_rate_deg_s * dt
            self.trim_effective_x_deg += clamp(-self.trim_effective_x_deg, -trim_step, trim_step)
            self.trim_effective_y_deg += clamp(-self.trim_effective_y_deg, -trim_step, trim_step)

        theta_eff_x_deg = math.degrees((desired_x / k_roll + self.offset_ax_m_s2) / G)
        theta_eff_y_deg = math.degrees((desired_y / k_roll + self.offset_ay_m_s2) / G)
        theta_eff_x_deg = cfg.tilt_assist * theta_eff_x_deg + self.trim_effective_x_deg
        theta_eff_y_deg = cfg.tilt_assist * theta_eff_y_deg + self.trim_effective_y_deg
        target_rx, target_ry = limit_norm(
            effective_slope_to_plate_tilt(theta_eff_x_deg, theta_eff_y_deg),
            cfg.max_tilt_deg,
        )
        # Keep the moving target one maximum command step inside the hard
        # angular envelope.  A discrete stopping-speed profile then approaches
        # it without snapping velocity to zero at target crossing.
        target_radius = max(0.0, cfg.max_tilt_deg - cfg.max_tilt_rate_deg_s * dt)
        target_rx, target_ry = limit_norm([target_rx, target_ry], target_radius)
        tilt_error = [target_rx - self.tilt_rx_deg, target_ry - self.tilt_ry_deg]
        tilt_distance = norm(tilt_error)
        if tilt_distance > EPS:
            # v*dt + v^2/(2a) <= remaining distance, solved for v.
            stopping_speed = max(
                0.0,
                -cfg.max_tilt_acc_deg_s2 * dt
                + math.sqrt(
                    (cfg.max_tilt_acc_deg_s2 * dt) ** 2
                    + 2.0 * cfg.max_tilt_acc_deg_s2 * tilt_distance
                ),
            )
            desired_tilt_velocity = vscale(
                tilt_error,
                min(cfg.max_tilt_rate_deg_s, stopping_speed) / tilt_distance,
            )
        else:
            desired_tilt_velocity = [0.0, 0.0]
        old_tilt_velocity = [self.tilt_vrx_deg_s, self.tilt_vry_deg_s]
        tilt_delta_velocity = limit_norm(
            vsub(desired_tilt_velocity, old_tilt_velocity),
            cfg.max_tilt_acc_deg_s2 * dt,
        )
        new_tilt_velocity = limit_norm(
            vadd(old_tilt_velocity, tilt_delta_velocity), cfg.max_tilt_rate_deg_s
        )
        self.tilt_vrx_deg_s, self.tilt_vry_deg_s = new_tilt_velocity
        next_tilt = [
            self.tilt_rx_deg + self.tilt_vrx_deg_s * dt,
            self.tilt_ry_deg + self.tilt_vry_deg_s * dt,
        ]
        self.tilt_rx_deg, self.tilt_ry_deg = limit_norm(next_tilt, cfg.max_tilt_deg)
        trim_rx_deg, trim_ry_deg = effective_slope_to_plate_tilt(
            self.trim_effective_x_deg, self.trim_effective_y_deg
        )

        return ControlOutput(
            timestamp=estimate.timestamp,
            translation_x_mm=1000.0 * self.offset_x_m,
            translation_y_mm=1000.0 * self.offset_y_m,
            translation_vx_mm_s=1000.0 * self.offset_vx_m_s,
            translation_vy_mm_s=1000.0 * self.offset_vy_m_s,
            translation_ax_mm_s2=1000.0 * self.offset_ax_m_s2,
            translation_ay_mm_s2=1000.0 * self.offset_ay_m_s2,
            tilt_rx_deg=self.tilt_rx_deg,
            tilt_ry_deg=self.tilt_ry_deg,
            desired_ax_m_s2=desired_x,
            desired_ay_m_s2=desired_y,
            trim_rx_deg=trim_rx_deg,
            trim_ry_deg=trim_ry_deg,
            mode="TRANSLATION_FIRST+TILT_RESIDUAL",
        )


class MetricsTracker:
    def __init__(self) -> None:
        self.errors: Deque[Tuple[float, float]] = deque(maxlen=5000)
        self.start_time: Optional[float] = None
        self.band_enter_time: Optional[float] = None
        self.overshoot = 0.0
        self.best_rmse = float("inf")
        self.best_trim = [0.0, 0.0]

    def reset(self, now: Optional[float] = None) -> None:
        self.errors.clear()
        self.start_time = now
        self.band_enter_time = None
        self.overshoot = 0.0

    def update(self, estimate: PositionEstimate, output: ControlOutput, cfg: AppConfig) -> PerformanceMetrics:
        result = PerformanceMetrics(best_rmse_mm=self.best_rmse, best_trim=list(self.best_trim))
        if not estimate.valid:
            return result
        error = math.hypot(estimate.filtered_x_mm, estimate.filtered_y_mm)
        now = estimate.timestamp
        if self.start_time is None:
            self.reset(now)
        self.errors.append((now, error))
        self.overshoot = max(self.overshoot, error)
        cutoff = now - 10.0
        recent = [value for stamp, value in self.errors if stamp >= cutoff]
        rmse = math.sqrt(sum(value * value for value in recent) / max(1, len(recent)))
        if error <= cfg.settling_band_mm:
            if self.band_enter_time is None:
                self.band_enter_time = now
        else:
            self.band_enter_time = None
        settled = self.band_enter_time is not None and now - self.band_enter_time >= cfg.settling_dwell_s
        settling = self.band_enter_time - self.start_time if settled and self.start_time is not None else float("nan")
        if cfg.auto_trim_enabled and len(recent) >= 20 and rmse < self.best_rmse:
            self.best_rmse = rmse
            self.best_trim = [output.trim_rx_deg, output.trim_ry_deg]
        return PerformanceMetrics(
            rmse_mm=rmse,
            current_error_mm=error,
            overshoot_mm=self.overshoot,
            settling_time_s=settling,
            settled=settled,
            best_rmse_mm=self.best_rmse,
            best_trim=list(self.best_trim),
        )


class ValidationManager:
    """Signal feasibility validation; it does not calibrate estimator gains."""

    def __init__(self) -> None:
        self.captures: Dict[str, Dict[str, float]] = {}
        self.status = "미수행"
        self.passed = False

    def reset(self) -> None:
        self.captures.clear()
        self.status = "미수행"
        self.passed = False

    def capture(self, label: str, history: Sequence[PositionEstimate], cfg: AppConfig) -> Tuple[bool, str]:
        recent = [item for item in history if item.valid and time.monotonic() - item.timestamp <= 2.0]
        needed = max(10, int(cfg.sample_hz * 0.5))
        if len(recent) < needed:
            return False, f"유효 샘플 부족({len(recent)}/{needed}); 1초간 정지 유지"
        recent = recent[-needed:]
        # Internal raw_x/raw_y are physical Tool Y/Tool Z by contract.
        tool_ys = [item.raw_x_mm for item in recent]
        tool_zs = [item.raw_y_mm for item in recent]
        capture = {
            "y": statistics.mean(tool_ys),
            "z": statistics.mean(tool_zs),
            "sy": statistics.stdev(tool_ys) if len(tool_ys) > 1 else 0.0,
            "sz": statistics.stdev(tool_zs) if len(tool_zs) > 1 else 0.0,
            "normal": statistics.mean(item.normal_ratio for item in recent),
        }
        self.captures[label] = capture
        self.passed, self.status = self._evaluate(cfg)
        return True, (
            f"{label}: Tool Y={capture['y']:.1f}, Z={capture['z']:.1f} mm, "
            f"σ=({capture['sy']:.1f},{capture['sz']:.1f})"
        )

    def _evaluate(self, cfg: AppConfig) -> Tuple[bool, str]:
        required = ("center", "plus_y", "minus_y", "plus_z", "minus_z")
        missing = [name for name in required if name not in self.captures]
        if missing:
            return False, "대기: " + ", ".join(missing)
        center, plus_y, minus_y, plus_z, minus_z = (
            self.captures[name] for name in required
        )
        distance, tolerance = cfg.validation_distance_mm, cfg.validation_tolerance_mm
        span_y = plus_y["y"] - minus_y["y"]
        span_z = plus_z["z"] - minus_z["z"]
        sigma_y = math.hypot(plus_y["sy"], minus_y["sy"])
        sigma_z = math.hypot(plus_z["sz"], minus_z["sz"])
        snr_y = abs(span_y) / max(sigma_y, 0.1)
        snr_z = abs(span_z) / max(sigma_z, 0.1)
        conditions = [
            math.hypot(center["y"], center["z"]) <= tolerance,
            abs((plus_y["y"] - center["y"]) - distance) <= tolerance,
            abs(plus_y["z"] - center["z"]) <= tolerance,
            abs((minus_y["y"] - center["y"]) + distance) <= tolerance,
            abs(minus_y["z"] - center["z"]) <= tolerance,
            abs((plus_z["z"] - center["z"]) - distance) <= tolerance,
            abs(plus_z["y"] - center["y"]) <= tolerance,
            abs((minus_z["z"] - center["z"]) + distance) <= tolerance,
            abs(minus_z["y"] - center["y"]) <= tolerance,
            snr_y >= cfg.validation_sigma_ratio,
            snr_z >= cfg.validation_sigma_ratio,
            all(cfg.min_normal_ratio <= self.captures[name]["normal"] <= cfg.max_normal_ratio for name in required),
        ]
        status = f"Tool ±Y/±Z SNR={snr_y:.1f}/{snr_z:.1f}; 부호/기하/대칭 검증"
        return all(conditions), ("통과 - " if all(conditions) else "실패 - ") + status


class CsvDataLogger:
    HEADER = [
        "monotonic_s", "source", "robot_state", "raw_tool_y_mm", "raw_tool_z_mm",
        "filtered_tool_y_mm", "filtered_tool_z_mm", "ball_v_tool_y_mm_s", "ball_v_tool_z_mm_s",
        "confidence", "f_tool_x_normal_n", "m_tool_y_nm", "m_tool_z_nm", "m_tool_x_residual_nm", "sigma_mm",
        "tcp_x_mm", "tcp_y_mm", "tcp_z_mm", "tcp_a_deg", "tcp_b_deg", "tcp_c_deg",
        "j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg",
        "cmd_d_tool_y_mm", "cmd_d_tool_z_mm", "cmd_r_about_tool_y_deg", "cmd_r_about_tool_z_deg", "event",
    ]

    _SENTINEL = object()

    def __init__(self) -> None:
        self.path = ""
        self._status_lock = threading.Lock()
        self._queue: "queue.Queue[Any]" = queue.Queue(maxsize=2000)
        self._thread: Optional[threading.Thread] = None
        self._active = False
        self._error = ""

    @property
    def active(self) -> bool:
        with self._status_lock:
            return self._active

    def start(self, path: str) -> None:
        self.stop()
        with self._status_lock:
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("이전 CSV writer thread가 종료되지 않음")
        target = Path(path).expanduser()
        target.parent.mkdir(parents=True, exist_ok=True)
        handle = target.open("w", newline="", encoding="utf-8")
        writer = csv.writer(handle)
        writer.writerow(self.HEADER)
        handle.flush()
        work_queue: "queue.Queue[Any]" = queue.Queue(maxsize=2000)
        thread = threading.Thread(
            target=self._writer_loop,
            args=(handle, writer, work_queue),
            name="ball-balancer-csv-writer",
            daemon=True,
        )
        with self._status_lock:
            self.path = str(target)
            self._queue = work_queue
            self._thread = thread
            self._active = True
            self._error = ""
        thread.start()

    def _writer_loop(self, handle: Any, writer: Any, work_queue: "queue.Queue[Any]") -> None:
        rows_since_flush = 0
        try:
            while True:
                item = work_queue.get()
                if item is self._SENTINEL:
                    break
                row, force_flush = item
                writer.writerow(row)
                rows_since_flush += 1
                if force_flush or rows_since_flush >= 20:
                    handle.flush()
                    rows_since_flush = 0
            handle.flush()
        except Exception as exc:  # disk-full, detached mount, encoding/I/O failure
            with self._status_lock:
                self._error = f"CSV writer 오류: {type(exc).__name__}: {exc}"
        finally:
            try:
                handle.close()
            except Exception as exc:
                with self._status_lock:
                    if not self._error:
                        self._error = f"CSV close 오류: {type(exc).__name__}: {exc}"
            with self._status_lock:
                if self._queue is work_queue:
                    self._active = False

    def stop(self) -> None:
        with self._status_lock:
            thread = self._thread
            work_queue = self._queue
            self._active = False
        if thread is None:
            return
        try:
            work_queue.put(self._SENTINEL, timeout=0.50)
        except queue.Full:
            # Never block robot callbacks behind a stalled logging sink.
            try:
                while True:
                    work_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                work_queue.put_nowait(self._SENTINEL)
            except queue.Full:
                pass
        thread.join(timeout=1.0)
        with self._status_lock:
            if thread.is_alive():
                self._error = "CSV writer 1.0s 종료 timeout; daemon thread를 격리함"
            elif self._thread is thread:
                self._thread = None

    def pop_error(self) -> str:
        with self._status_lock:
            error, self._error = self._error, ""
            return error

    def write(self, sample: RobotSample, estimate: PositionEstimate, output: ControlOutput, event: str = "") -> None:
        wrench = (estimate.wrench_plate + [float("nan")] * 6)[:6]
        pose = (sample.tcp_pose + [float("nan")] * 6)[:6]
        joints = (sample.joint_deg + [float("nan")] * 6)[:6]
        row = [
            f"{sample.timestamp:.6f}", sample.source, sample.robot_state,
            estimate.raw_x_mm, estimate.raw_y_mm, estimate.filtered_x_mm, estimate.filtered_y_mm,
            estimate.velocity_x_mm_s, estimate.velocity_y_mm_s, estimate.confidence,
            wrench[2], wrench[3], wrench[4], estimate.residual_nm, estimate.sigma_mm,
            *pose, *joints, output.translation_x_mm, output.translation_y_mm,
            output.tilt_rx_deg, output.tilt_ry_deg, event,
        ]
        with self._status_lock:
            if not self._active:
                return
            work_queue = self._queue
        try:
            work_queue.put_nowait((row, bool(event)))
        except queue.Full:
            with self._status_lock:
                self._active = False
                self._error = "CSV queue overflow; 실시간 제어를 위해 로깅을 비활성화함"
            try:
                while True:
                    work_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                work_queue.put_nowait(self._SENTINEL)
            except queue.Full:
                pass


class DryRunSimulator:
    def __init__(self) -> None:
        self.random = random.Random(60609)
        self.ball_present = False
        self.ball_x_m = self.ball_y_m = 0.0
        self.ball_vx_m_s = self.ball_vy_m_s = 0.0
        self.nominal_pose = [450.0, 0.0, 500.0, 0.0, 0.0, 0.0]
        self.joints = [0.0, -20.0, 90.0, 0.0, 70.0, 0.0]
        self.last_offset = [0.0, 0.0]
        self.last_tilt = [0.0, 0.0]
        self.tcp_velocity = [0.0] * 6

    def remove_ball(self) -> None:
        self.ball_present = False
        self.ball_vx_m_s = self.ball_vy_m_s = 0.0

    def place_ball(self, x_mm: float, y_mm: float, cfg: AppConfig) -> None:
        usable = max(1.0, cfg.plate_radius_mm - cfg.ball_radius_mm)
        radius = math.hypot(x_mm, y_mm)
        if radius > usable:
            scale = usable / radius
            x_mm, y_mm = x_mm * scale, y_mm * scale
        self.ball_present = True
        self.ball_x_m, self.ball_y_m = x_mm / 1000.0, y_mm / 1000.0
        self.ball_vx_m_s = self.ball_vy_m_s = 0.0

    def step(self, dt: float, output: ControlOutput, cfg: AppConfig) -> None:
        dt = clamp(dt, 1.0e-4, 0.05)
        if self.ball_present:
            k_roll = 1.0 / (1.0 + cfg.ball_inertia_ratio)
            theta_x_deg, theta_y_deg = plate_tilt_to_effective_slope(
                output.tilt_rx_deg, output.tilt_ry_deg
            )
            theta_x = math.radians(theta_x_deg)
            theta_y = math.radians(theta_y_deg)
            ax = k_roll * (G * theta_x - output.translation_ax_mm_s2 / 1000.0) - 0.18 * self.ball_vx_m_s
            ay = k_roll * (G * theta_y - output.translation_ay_mm_s2 / 1000.0) - 0.18 * self.ball_vy_m_s
            self.ball_vx_m_s += ax * dt
            self.ball_vy_m_s += ay * dt
            self.ball_x_m += self.ball_vx_m_s * dt
            self.ball_y_m += self.ball_vy_m_s * dt
            usable_m = max(0.001, (cfg.plate_radius_mm - cfg.ball_radius_mm) / 1000.0)
            if math.hypot(self.ball_x_m, self.ball_y_m) > usable_m:
                self.remove_ball()
        r_base_plate_nominal = mat_mul(
            zyz_matrix(*self.nominal_pose[3:6]),
            fixed_rpy_matrix(cfg.plate_roll_deg, cfg.plate_pitch_deg, cfg.plate_yaw_deg),
        )
        local_linear_velocity = [
            (output.translation_x_mm - self.last_offset[0]) / dt,
            (output.translation_y_mm - self.last_offset[1]) / dt,
            0.0,
        ]
        local_angular_velocity = [
            (output.tilt_rx_deg - self.last_tilt[0]) / dt,
            (output.tilt_ry_deg - self.last_tilt[1]) / dt,
            0.0,
        ]
        self.tcp_velocity[:3] = mat_vec(r_base_plate_nominal, local_linear_velocity)
        self.tcp_velocity[3:6] = mat_vec(r_base_plate_nominal, local_angular_velocity)
        self.last_offset = [output.translation_x_mm, output.translation_y_mm]
        self.last_tilt = [output.tilt_rx_deg, output.tilt_ry_deg]

    def make_sample(self, now: float, output: ControlOutput, cfg: AppConfig) -> RobotSample:
        r_nominal = zyz_matrix(*self.nominal_pose[3:6])
        r_tp = fixed_rpy_matrix(cfg.plate_roll_deg, cfg.plate_pitch_deg, cfg.plate_yaw_deg)
        r_plate_correction = fixed_rpy_matrix(output.tilt_rx_deg, output.tilt_ry_deg, 0.0)
        r_bt = mat_mul(mat_mul(mat_mul(r_nominal, r_tp), r_plate_correction), transpose(r_tp))
        r_bp = mat_mul(r_bt, r_tp)
        translation_base = mat_vec(mat_mul(r_nominal, r_tp), [output.translation_x_mm, output.translation_y_mm, 0.0])
        pose = [self.nominal_pose[i] + translation_base[i] for i in range(3)]
        pose += matrix_to_zyz_near(r_bt, self.nominal_pose[3:6])

        # A small fixed plate-frame bias emulates model/cable residual and is
        # intentionally removable by software zeroing.
        force_plate = [0.025, -0.018, 0.075]
        moment_center_plate = [0.0006, -0.0004, 0.0002]
        if self.ball_present:
            # Nominal gravity/load is Tool +X = plate +z.  Express that fixed
            # direction in the currently tilted plate axes for a coherent
            # wrench, while the rolling dynamics above use its small-angle
            # tangential components.
            ball_force = mat_vec(
                transpose(r_plate_correction),
                [0.0, 0.0, GRAVITY_NORMAL_SIGN * cfg.ball_mass_kg * G],
            )
            contact = [self.ball_x_m, self.ball_y_m, cfg.surface_z_mm / 1000.0]
            force_plate = vadd(force_plate, ball_force)
            moment_center_plate = vadd(moment_center_plate, cross(contact, ball_force))
        force_plate = [value + self.random.gauss(0.0, 0.003) for value in force_plate]
        moment_center_plate = [value + self.random.gauss(0.0, 0.00012) for value in moment_center_plate]
        p_tcp_m = [cfg.tcp_to_plate_x_mm / 1000.0, cfg.tcp_to_plate_y_mm / 1000.0, cfg.tcp_to_plate_z_mm / 1000.0]
        p_plate_m = mat_vec(transpose(r_tp), p_tcp_m)
        moment_tcp_plate = vadd(moment_center_plate, cross(p_plate_m, force_plate))
        wrench_base = mat_vec(r_bp, force_plate) + mat_vec(r_bp, moment_tcp_plate)
        moving = norm(self.tcp_velocity[:3]) > 0.1
        return RobotSample(
            timestamp=now,
            joint_deg=list(self.joints),
            joint_vel_deg_s=[0.0] * 6,
            tcp_pose=pose,
            tcp_vel=list(self.tcp_velocity),
            wrench=wrench_base,
            rotation_base_tcp=r_bt,
            robot_state=2 if moving else 1,
            singularity=0.2,
            source="simulation",
            jacobian_ratio=0.2,
            robot_state_timestamp=now,
            tcp_velocity_timestamp=now,
            joint_velocity_timestamp=now,
        )


def compose_corrected_pose(nominal_pose: Sequence[float], output: ControlOutput, cfg: AppConfig) -> List[float]:
    """Compose plate-local correction and return a Doosan BASE posx (ZYZ)."""
    r_nominal_tcp = zyz_matrix(*nominal_pose[3:6])
    r_tcp_plate = fixed_rpy_matrix(cfg.plate_roll_deg, cfg.plate_pitch_deg, cfg.plate_yaw_deg)
    r_nominal_plate = mat_mul(r_nominal_tcp, r_tcp_plate)
    delta_base_mm = mat_vec(r_nominal_plate, [output.translation_x_mm, output.translation_y_mm, 0.0])
    corrected_position = [float(nominal_pose[i]) + delta_base_mm[i] for i in range(3)]
    r_correction_plate = fixed_rpy_matrix(output.tilt_rx_deg, output.tilt_ry_deg, 0.0)
    r_corrected_tcp = mat_mul(mat_mul(r_nominal_plate, r_correction_plate), transpose(r_tcp_plate))
    corrected_orientation = matrix_to_zyz_near(r_corrected_tcp, nominal_pose[3:6])
    return corrected_position + corrected_orientation


def control_to_base_alter(sample: RobotSample, output: ControlOutput, cfg: AppConfig) -> List[float]:
    """Convert plate-local offset to exact BASE Fixed-XYZ correction."""
    r_tcp_plate = fixed_rpy_matrix(cfg.plate_roll_deg, cfg.plate_pitch_deg, cfg.plate_yaw_deg)
    r_base_plate = mat_mul(sample.rotation_base_tcp, r_tcp_plate)
    translation = mat_vec(r_base_plate, [output.translation_x_mm, output.translation_y_mm, 0.0])
    delta_plate = fixed_rpy_matrix(output.tilt_rx_deg, output.tilt_ry_deg, 0.0)
    delta_base = mat_mul(mat_mul(r_base_plate, delta_plate), transpose(r_base_plate))
    fixed_rotation = matrix_to_fixed_rpy_near(delta_base, [0.0, 0.0, 0.0])
    return translation + fixed_rotation


ROBOT_STATE_NAMES = {
    0: "INITIALIZING",
    1: "STANDBY",
    2: "MOVING",
    3: "SAFE_OFF",
    4: "TEACHING",
    5: "SAFE_STOP",
    6: "EMERGENCY_STOP",
    7: "HOMMING",
    8: "RECOVERY",
    9: "SAFE_STOP2",
    10: "SAFE_OFF2",
    11: "RESERVED1",
    12: "RESERVED2",
    13: "RESERVED3",
    14: "RESERVED4",
    15: "NOT_READY",
}


class BalancerCore:
    """Thread-safe state machine shared by ROS callbacks and Tk's main thread."""

    def __init__(self, config: Optional[AppConfig] = None) -> None:
        self.lock = threading.RLock()
        self.config = config or AppConfig()
        self.config.normalize()
        self.runtime = RuntimeState()
        self.runtime.connected_requested = self.config.dry_run
        self.runtime.connected = self.config.dry_run
        self.runtime.topics_ready = self.config.dry_run
        self.runtime.services_ready = self.config.dry_run
        self.runtime.state_source = "simulation" if self.config.dry_run else "없음"
        self.estimator = WrenchPositionEstimator()
        self.controller = TranslationTiltController()
        self.metrics_tracker = MetricsTracker()
        self.validation = ValidationManager()
        self.logger = CsvDataLogger()
        self.simulator = DryRunSimulator()
        self.sample: Optional[RobotSample] = None
        self.estimate = PositionEstimate()
        self.output = ControlOutput()
        self.metrics = PerformanceMetrics()
        self.nominal_task_pose: Optional[List[float]] = None
        self.events: Deque[Tuple[float, str, str]] = deque(maxlen=300)
        self.position_history: Deque[PositionEstimate] = deque(maxlen=1000)
        self.graph_details: Dict[str, str] = {}
        self.outgoing: Deque[Dict[str, Any]] = deque()
        self._raw_times: Deque[float] = deque(maxlen=100)
        self._processed_times: Deque[float] = deque(maxlen=100)
        self._last_processed = 0.0
        self._last_control = 0.0
        self._last_sim = time.monotonic()
        self._invalid_count = 0
        self._raw_invalid_since: Optional[float] = None
        self._raw_invalid_reason = ""
        self._kinematic_invalid_since: Optional[float] = None
        self._last_kinematic_sample: Optional[
            Tuple[float, List[float], List[float], List[float]]
        ] = None
        self._transport_loss_handled = False
        self._transport_loss_at = 0.0
        self._stop_settle_last_evidence = 0.0
        self._zero_was_active = False
        self._pending_log_events: Deque[str] = deque(maxlen=100)
        self._manual_motion_started = 0.0
        self._pending_handoff_command: Optional[Dict[str, Any]] = None
        self.add_event("INFO", "드라이런 모드로 시작" if self.config.dry_run else "ROS 연결 대기")

    def add_event(self, level: str, message: str) -> None:
        now = time.monotonic()
        self.events.append((now, level, message))
        self.runtime.last_event = f"[{level}] {message}"
        self.runtime.last_update = now
        self._pending_log_events.append(f"{level}:{message}")

    def drain_commands(self) -> List[Dict[str, Any]]:
        with self.lock:
            commands = list(self.outgoing)
            self.outgoing.clear()
            return commands

    def update_transport(
        self,
        *,
        topics_ready: bool,
        rt_publishers_unique: bool,
        services_ready: bool,
        gripper_discovered: bool,
        service_prefix: str,
        details: Optional[Dict[str, str]] = None,
    ) -> None:
        with self.lock:
            verified_at = time.monotonic()
            self.runtime.topics_ready = True if self.config.dry_run else bool(topics_ready)
            self.runtime.rt_publishers_unique = True if self.config.dry_run else bool(rt_publishers_unique)
            self.runtime.rt_graph_verified_at = (
                verified_at
                if self.config.dry_run or (bool(topics_ready) and bool(rt_publishers_unique))
                else 0.0
            )
            self.runtime.services_ready = True if self.config.dry_run else bool(services_ready)
            self.runtime.gripper_discovered = bool(gripper_discovered)
            self.runtime.service_prefix = service_prefix
            self.graph_details = dict(details or {})
            if not self.config.dry_run:
                fresh = (
                    self.sample is not None
                    and self.sample.trusted_rt
                    and time.monotonic() - self.sample.timestamp <= self.config.comm_timeout_s
                )
                self.runtime.connected = (
                    self.runtime.connected_requested
                    and not self._transport_loss_handled
                    and topics_ready
                    and fresh
                )

    def set_connected_requested(self, enabled: bool) -> None:
        with self.lock:
            if not enabled:
                self._stop_locked(0, "연결 해제", latch=False)
                self.runtime.connected = False
                if not self.config.dry_run:
                    self._invalidate_real_session_locked("사용자 ROS 연결 해제")
            self.runtime.connected_requested = bool(enabled)
            if self.config.dry_run:
                self.runtime.connected = bool(enabled)
                self.runtime.topics_ready = bool(enabled)
                self.runtime.services_ready = bool(enabled)
            self.add_event("INFO", "연결 요청" if enabled else "연결 해제 요청")

    def _invalidate_real_session_locked(self, reason: str) -> None:
        """Invalidate every physical assumption after a controller-session loss."""
        self.estimator.invalidate_zero()
        self.validation.reset()
        self.position_history.clear()
        self.nominal_task_pose = None
        self.sample = None
        self.estimate = PositionEstimate()
        self.runtime.zeroed = False
        self.runtime.zeroing = False
        self.runtime.validation_passed = False
        self.runtime.validation_status = "미수행"
        self.runtime.physical_estop_verified = False
        self.runtime.controller_safety_verified = False
        self.runtime.geometry_verified = False
        self.runtime.gripper_verified = False
        self.runtime.home_confirmed = False
        self.runtime.joint_alter_experimental_ack = False
        self.runtime.topics_ready = False
        self.runtime.rt_publishers_unique = False
        self.runtime.rt_graph_verified_at = 0.0
        self.runtime.last_stop_settled_at = 0.0
        self._raw_invalid_since = None
        self._raw_invalid_reason = ""
        self._kinematic_invalid_since = None
        self._last_kinematic_sample = None
        self.add_event("WARN", f"실물 세션 무효화({reason}): Zero/검증/승인/Home 재확인 필요")

    def handle_transport_loss(self, reason: str) -> None:
        with self.lock:
            self.runtime.connected = False
            if self._transport_loss_handled:
                return
            self._transport_loss_handled = True
            self._transport_loss_at = time.monotonic()
            self.runtime.fault_latched = True
            self.runtime.fault_message = reason
            self._stop_locked(0, "통신 세션 손실: " + reason, latch=True)
            self._invalidate_real_session_locked(reason)

    def set_approval(self, name: str, value: bool) -> None:
        with self.lock:
            if hasattr(self.runtime, name):
                setattr(self.runtime, name, bool(value))
                safety_approvals = {
                    "physical_estop_verified",
                    "controller_safety_verified",
                    "geometry_verified",
                    "gripper_verified",
                    "joint_alter_experimental_ack",
                }
                active = (
                    self.runtime.auto_balance
                    or self.runtime.baseline_motion_active
                    or self.runtime.manual_motion_active
                )
                if not value and not self.config.dry_run and active and name in safety_approvals:
                    self._stop_locked(0, f"실물 동작 중 사전점검 철회: {name}", latch=True)
                self.add_event("INFO", f"사전점검 {name}={bool(value)}")

    def update_config(self, updates: Dict[str, Any]) -> Tuple[bool, str]:
        with self.lock:
            old = copy.deepcopy(self.config)
            try:
                candidate = AppConfig.from_mapping({**asdict(self.config), **updates})
            except Exception as exc:
                return False, f"파라미터 오류: {exc}"
            namespace_changed = candidate.robot_namespace != old.robot_namespace
            robot_moving = self.sample is not None and self.sample.robot_state == 2
            if namespace_changed and (
                self.runtime.auto_balance
                or self.runtime.baseline_motion_active
                or self.runtime.manual_motion_active
                or self.runtime.alter_disable_pending
                or self.runtime.stop_pending
                or self.runtime.unresolved_motion_requests > 0
                or robot_moving
            ):
                return False, "로봇/기준궤적 동작 또는 MoveStop 정착 중 namespace 변경 금지"
            self.config = candidate
            filter_fields = {
                "sample_hz", "median_window", "lpf_cutoff_hz", "kalman_process_noise",
                "kalman_measurement_noise_mm", "outlier_sigma", "outlier_floor_mm", "deadzone_mm",
            }
            geometry_fields = {
                "surface_z_mm", "tcp_to_plate_x_mm", "tcp_to_plate_y_mm", "tcp_to_plate_z_mm",
                "plate_roll_deg", "plate_pitch_deg", "plate_yaw_deg",
            }
            changed = {name for name in updates if getattr(old, name, None) != getattr(candidate, name, None)}
            live_safety_fields = {
                "control_hz",
                "surface_z_mm", "tcp_to_plate_x_mm", "tcp_to_plate_y_mm", "tcp_to_plate_z_mm",
                "plate_roll_deg", "plate_pitch_deg", "plate_yaw_deg",
                "workspace_min", "workspace_max", "joint_min", "joint_max",
                "workspace_margin_mm", "joint_limit_margin_deg", "wrist_singularity_margin_deg",
                "jacobian_min_ratio", "comm_timeout_s", "rt_sync_slop_s", "service_timeout_s",
                "motion_start_timeout_s",
                "max_translation_mm", "max_translation_speed_mm_s", "max_translation_acc_mm_s2",
                "max_translation_jerk_mm_s3", "max_tilt_deg", "max_tilt_rate_deg_s",
                "max_tilt_acc_deg_s2",
                "motion_linear_vel_mm_s", "motion_angular_vel_deg_s", "motion_linear_acc_mm_s2",
                "motion_angular_acc_deg_s2", "motion_joint_vel_deg_s", "motion_joint_acc_deg_s2",
                "max_tcp_linear_speed_mm_s", "max_tcp_angular_speed_deg_s",
                "max_tcp_linear_acc_mm_s2", "max_tcp_angular_acc_deg_s2",
                "max_observed_joint_speed_deg_s", "max_observed_joint_acc_deg_s2",
                "plate_radius_mm", "ball_radius_mm", "ball_edge_margin_mm", "ball_mass_kg",
                "min_normal_force_n", "min_normal_ratio", "max_normal_ratio",
                "residual_moment_limit_nm", "max_position_sigma_mm", "confidence_min",
                "raw_safety_grace_s", "invalid_grace_samples",
            }
            validation_fields = filter_fields | {
                "plate_radius_mm", "ball_radius_mm", "ball_edge_margin_mm", "ball_mass_kg",
                "min_normal_force_n", "min_normal_ratio", "max_normal_ratio",
                "residual_moment_limit_nm", "max_position_sigma_mm", "confidence_min",
                "validation_distance_mm", "validation_tolerance_mm", "validation_sigma_ratio",
            }
            live_safety_fields |= validation_fields
            active_motion = (
                self.runtime.auto_balance or self.runtime.baseline_motion_active or self.runtime.manual_motion_active
            )
            if not candidate.dry_run and active_motion and changed & live_safety_fields:
                self._stop_locked(0, "실물 동작 중 안전·기하·모션 파라미터 변경 - 재시작 필요", latch=True)
            controller_state_fields = {
                "control_hz", "kp", "ki", "kd", "integral_limit_m_s",
                "translation_priority", "tilt_assist", "return_kp", "return_kd",
                "max_translation_mm", "max_translation_speed_mm_s",
                "max_translation_acc_mm_s2", "max_translation_jerk_mm_s3",
                "max_tilt_deg", "max_tilt_rate_deg_s", "max_tilt_acc_deg_s2",
            }
            if changed & controller_state_fields and (candidate.dry_run or not active_motion):
                # A limit/control-period change defines a new trajectory
                # viability set.  Do not carry velocity/acceleration state
                # across that boundary (real active motion was stopped above).
                self.controller.reset(keep_trim=False)
                self.output = ControlOutput(mode="PARAMETER_RESET")
            if changed & filter_fields:
                self.estimator.reset_filters()
            if changed & geometry_fields:
                self.estimator.invalidate_zero()
                self.validation.reset()
                self.runtime.zeroed = False
                self.runtime.validation_passed = False
                self.runtime.geometry_verified = False
                self.add_event("WARN", "기하 변경: Zeroing/검증/기하 확인 무효화")
            if changed & validation_fields:
                self.validation.reset()
                self.runtime.validation_passed = False
                self.runtime.validation_status = "미수행 - 추정/검증 파라미터 변경"
                self.add_event("WARN", "추정/검증 파라미터 변경: 실물 feasibility 재검증 필요")
            if "home_joint" in changed:
                self.runtime.home_confirmed = False
                self.add_event("WARN", "Home 값 변경: 현재 자세 캡처 확인 무효화")
            if "robot_namespace" in changed:
                self.estimator.invalidate_zero()
                self.validation.reset()
                self.position_history.clear()
                self.sample = None
                self.estimate = PositionEstimate()
                self.runtime.connected = False
                self.runtime.topics_ready = False
                self.runtime.rt_publishers_unique = False
                self.runtime.rt_graph_verified_at = 0.0
                self.runtime.last_stop_settled_at = 0.0
                self.runtime.zeroed = False
                self.runtime.validation_passed = False
                self.runtime.validation_status = "미수행"
                self.runtime.physical_estop_verified = False
                self.runtime.controller_safety_verified = False
                self.runtime.geometry_verified = False
                self.runtime.gripper_verified = False
                self.runtime.home_confirmed = False
                self.runtime.joint_alter_experimental_ack = False
                self.add_event(
                    "WARN",
                    "namespace 변경: Zero/검증/Home/실물·MoveJ+Alter 사전점검 전부 무효화",
                )
            return True, "적용됨"

    def set_dry_run(self, enabled: bool) -> Tuple[bool, str]:
        with self.lock:
            if self.runtime.executor_failure_latched:
                return False, "ROS executor failure interlock; 프로그램을 재시작하세요"
            if enabled == self.config.dry_run:
                return True, "이미 선택한 transport 모드입니다"
            if not self.config.dry_run:
                sample = self.sample
                fresh_standby = (
                    sample is not None
                    and sample.robot_state == 1
                    and time.monotonic() - sample.timestamp <= self.config.comm_timeout_s
                    and norm(sample.tcp_vel[:3]) <= self.config.zero_max_tcp_speed_mm_s
                    and norm(sample.tcp_vel[3:6]) <= self.config.zero_max_angular_speed_deg_s
                    and max((abs(value) for value in sample.joint_vel_deg_s[:6]), default=float("inf"))
                    <= self.config.zero_max_joint_speed_deg_s
                )
                settled = (
                    fresh_standby
                    and sample is not None
                    and sample.trusted_rt
                    and self.runtime.topics_ready
                    and self.runtime.rt_publishers_unique
                    and self.runtime.last_stop_settled_at > 0.0
                    and not self.runtime.auto_balance
                    and not self.runtime.baseline_motion_active
                    and not self.runtime.manual_motion_active
                    and not self.runtime.alter_enabled
                    and not self.runtime.alter_disable_pending
                    and not self.runtime.stop_pending
                    and self.runtime.unresolved_motion_requests == 0
                )
                if not settled:
                    if not self.runtime.stop_pending:
                        self._stop_locked(0, "실물→dry 전환 전 정지 요청", latch=False)
                    self.add_event("WARN", "실물 RT 감시 유지: 정지 정착 후 dry-run을 다시 누르세요")
                    return False, "MoveStop+신규 STANDBY+DisableAlter 확인 전이므로 실물 모드를 유지합니다"
            else:
                # Entering real mode from a simulator cannot have a physical
                # trajectory to stop.  Reset local state without manufacturing
                # a MoveStop request before services have even been discovered.
                self.runtime.auto_balance = False
                self.runtime.baseline_motion_active = False
                self.runtime.baseline_motion_kind = ""
                self.runtime.manual_motion_active = False
                self.runtime.alter_enabled = False
                self.runtime.alter_disable_pending = False
                self.controller.reset(keep_trim=False)
                self.output = ControlOutput(mode="OFF")
            self.config.dry_run = bool(enabled)
            self.runtime.connected_requested = bool(enabled)
            self.runtime.connected = bool(enabled)
            self.runtime.topics_ready = bool(enabled)
            self.runtime.services_ready = bool(enabled)
            self.runtime.state_source = "simulation" if enabled else "없음"
            # A transport transition changes the physical authority boundary.
            # Never carry acknowledgements made in simulation or for another
            # live session into the next real-control session.
            self.runtime.physical_estop_verified = False
            self.runtime.controller_safety_verified = False
            self.runtime.geometry_verified = False
            self.runtime.gripper_verified = False
            self.runtime.home_confirmed = False
            self.runtime.joint_alter_experimental_ack = False
            self.runtime.rt_publishers_unique = bool(enabled)
            self.runtime.rt_graph_verified_at = time.monotonic() if enabled else 0.0
            self.runtime.last_stop_settled_at = 0.0
            self.estimator.invalidate_zero()
            self.validation.reset()
            self.runtime.validation_status = "미수행"
            self.runtime.zeroed = False
            self.runtime.validation_passed = False
            self.position_history.clear()
            self.sample = None
            self.estimate = PositionEstimate()
            self.simulator = DryRunSimulator()
            self._raw_invalid_since = None
            self._raw_invalid_reason = ""
            self._kinematic_invalid_since = None
            self._last_kinematic_sample = None
            self.add_event(
                "WARN",
                ("드라이런 ON" if enabled else "실물 ROS 모드 - 연결 필요")
                + "; 실물 사전점검·Home 확인을 전부 초기화함",
            )
            return True, "드라이런 ON" if enabled else "실물 ROS 모드; 재연결·사전점검 필요"

    def request_zero(self) -> Tuple[bool, str]:
        with self.lock:
            if self.runtime.auto_balance or self.runtime.baseline_motion_active or self.runtime.manual_motion_active:
                return False, "모든 제어/수동 궤적을 먼저 정지하세요"
            if self.sample is None:
                return False, "상태 샘플이 없습니다"
            authority_reason = self._trusted_rt_authority_reason_locked(
                require_standby=True,
                require_stationary=True,
            )
            if authority_reason:
                return False, authority_reason
            self.estimator.begin_zero()
            self.runtime.tracking_enabled = True
            self.validation.reset()
            self.runtime.validation_passed = False
            self.add_event("INFO", "소프트웨어 Zeroing 시작 - 공을 반드시 제거")
            return True, "Zeroing 샘플 수집 중"

    def set_tracking(self, enabled: bool) -> None:
        with self.lock:
            if not enabled and self.runtime.auto_balance:
                self._stop_locked(2, "추적 OFF", latch=False)
            self.runtime.tracking_enabled = bool(enabled)
            if not enabled:
                self.estimate = PositionEstimate(reason="추적 OFF - 이전 추정치 무효")
            self.add_event("INFO", f"공 추적 {'ON' if enabled else 'OFF'}")

    def _trusted_rt_authority_reason_locked(
        self,
        *,
        require_standby: bool = False,
        require_stationary: bool = False,
    ) -> str:
        """Return why the current sample cannot authorize a real operation."""
        if self.config.dry_run:
            return ""
        if self.runtime.executor_failure_latched:
            return "ROS executor failure interlock; 프로그램 재시작 필요"
        if self._transport_loss_handled:
            return "신규 trusted RT frame으로 transport-loss epoch 복구 확인 필요"
        if self.sample is None or not self.sample.trusted_rt:
            return "legacy/custom state는 모니터링 전용; trusted RT sample 필요"
        if not self.runtime.connected:
            return "현재 trusted RT controller session 연결 필요"
        if not self.runtime.topics_ready or not self.runtime.rt_publishers_unique:
            return "8개 absolute RT endpoint READY/단일 publisher 검증 필요"
        if (
            self.runtime.rt_graph_verified_at <= 0.0
            or time.monotonic() - self.runtime.rt_graph_verified_at > 0.75
        ):
            return "RT publisher graph 검증결과 stale"
        if (
            self.runtime.stop_pending
            or self.runtime.handoff_pending
            or self.runtime.alter_disable_pending
            or self.runtime.unresolved_motion_requests > 0
        ):
            return "Stop/handoff/Disable/motion future 정착 대기 중"
        if self.runtime.fault_latched or self.runtime.software_stop_latched:
            return "정지/고장 latch 해제 필요"
        if require_standby and self.sample.robot_state != 1:
            return "trusted RT STANDBY 상태 필요"
        if require_stationary and (
            norm(self.sample.tcp_vel[:3]) > self.config.zero_max_tcp_speed_mm_s
            or norm(self.sample.tcp_vel[3:6]) > self.config.zero_max_angular_speed_deg_s
            or max((abs(value) for value in self.sample.joint_vel_deg_s[:6]), default=float("inf"))
            > self.config.zero_max_joint_speed_deg_s
        ):
            return "trusted RT 선형/각/관절 속도 정착 필요"
        return ""

    def _manual_preflight_locked(self, *, allow_active_auto_baseline: bool = False) -> List[str]:
        if self.config.dry_run:
            return []
        reasons: List[str] = []
        if not self.runtime.connected:
            reasons.append("ROS 상태 토픽 연결 안 됨")
        if not self.runtime.services_ready:
            reasons.append("필수 motion service 없음")
        if not self.runtime.rt_publishers_unique:
            reasons.append("각 절대경로 /rt_topic 퍼블리셔가 정확히 1개여야 함")
        authority_reason = self._trusted_rt_authority_reason_locked()
        if authority_reason:
            reasons.append(authority_reason)
        if self.runtime.manual_motion_active or (
            self.runtime.baseline_motion_active and not allow_active_auto_baseline
        ):
            reasons.append("이전 명령 궤적이 아직 동작 중")
        if self.runtime.handoff_pending:
            reasons.append("기존 MoveL 정지 후 AlterMotion handoff 정착 대기 중")
        if self.runtime.alter_disable_pending:
            reasons.append("DisableAlterMotion 완료 대기 중")
        if self.runtime.stop_pending:
            reasons.append("MoveStop 응답·STANDBY 정착 확인 대기 중")
        if self.runtime.unresolved_motion_requests:
            reasons.append(
                f"timeout 후 미해결 motion service {self.runtime.unresolved_motion_requests}건"
            )
        if self.runtime.software_stop_latched or self.runtime.fault_latched:
            reasons.append("정지/고장 latch 해제 필요")
        if not self.runtime.physical_estop_verified:
            reasons.append("물리 E-stop/Safety I/O 확인 필요")
        if not self.runtime.controller_safety_verified:
            reasons.append("티치펜던트 Robot Limits/Tool Shape/Space Limit 확인 필요")
        if not self.runtime.geometry_verified:
            reasons.append(
                "실측 공 질량/TCP→플레이트 기하/Tool Weight/TCP/Mount/±tilt 자세 검증 필요"
            )
        if not self.runtime.gripper_verified:
            reasons.append("RG2 파지 및 플레이트 체결 확인 필요")
        if self.sample is None or self.sample.robot_state not in (1, 2):
            reasons.append("로봇이 STANDBY/MOVING 상태가 아님")
        else:
            reasons.extend(self._sample_safety_reasons_locked())
        return reasons

    def _auto_preflight_locked(self, *, allow_active_auto_baseline: bool = False) -> List[str]:
        reasons = self._manual_preflight_locked(
            allow_active_auto_baseline=allow_active_auto_baseline
        )
        if not self.runtime.tracking_enabled:
            reasons.append("공 추적 OFF")
        if not self.estimator.zeroed:
            reasons.append("공 없음 Zeroing 미수행")
        if not self.estimate.valid:
            reasons.append(f"공 위치 무효: {self.estimate.reason}")
        fresh_limit = min(self.config.comm_timeout_s, max(0.05, 2.0 / self.config.sample_hz))
        if (
            self.estimate.timestamp <= 0.0
            or time.monotonic() - self.estimate.timestamp > fresh_limit
            or (
                self.sample is not None
                and self.sample.timestamp - self.estimate.timestamp
                > 2.0 / self.config.sample_hz + self.config.rt_sync_slop_s
            )
        ):
            reasons.append("전처리 공 위치 추정치 stale")
        if self.estimate.confidence < self.config.confidence_min:
            reasons.append(f"신뢰도 {self.estimate.confidence:.2f} < {self.config.confidence_min:.2f}")
        if not self.config.dry_run and not self.validation.passed:
            reasons.append("중앙/Tool ±Y/±Z 5σ 실물 feasibility 검증 미통과")
        reasons.extend(self._sample_safety_reasons_locked())
        return list(dict.fromkeys(reasons))

    def _sample_safety_reasons_locked(self) -> List[str]:
        cfg, sample = self.config, self.sample
        reasons: List[str] = []
        if sample is None:
            return ["로봇 상태 없음"]
        if not cfg.dry_run and (not self.runtime.connected or not self.runtime.topics_ready):
            reasons.append("ROS 상태 스트림 연결/필수 토픽 비정상")
        if not cfg.dry_run and not self.runtime.services_ready:
            reasons.append("필수 motion/MoveStop service graph 손실")
        if time.monotonic() - sample.timestamp > cfg.comm_timeout_s:
            reasons.append("상태 토픽 stale")
        if sample.disconnected:
            reasons.append("컨트롤러 disconnected")
        if not finite(sample.joint_deg + sample.joint_vel_deg_s + sample.tcp_pose + sample.tcp_vel + sample.wrench):
            reasons.append("NaN/Inf 상태")
        for i, value in enumerate(sample.joint_deg[:6]):
            if value <= cfg.joint_min[i] + cfg.joint_limit_margin_deg or value >= cfg.joint_max[i] - cfg.joint_limit_margin_deg:
                reasons.append(f"J{i + 1} 리미트 margin 진입")
        for i, axis in enumerate("XYZ"):
            value = sample.tcp_pose[i]
            if value <= cfg.workspace_min[i] + cfg.workspace_margin_mm or value >= cfg.workspace_max[i] - cfg.workspace_margin_mm:
                reasons.append(f"TCP {axis} workspace margin 진입")
        if sample.robot_state not in (1, 2):
            reasons.append(f"비운전 robot state={sample.robot_state}")
        # Current Humble truncates the vendor singularity scalar to int.  Use
        # the independently computed RT Jacobian singular-value ratio instead.
        if not cfg.dry_run and sample.jacobian_ratio is None:
            reasons.append("RT Jacobian 특이점 지표 없음")
        elif sample.jacobian_ratio is not None and sample.jacobian_ratio < cfg.jacobian_min_ratio:
            reasons.append(
                f"Jacobian σmin/σmax={sample.jacobian_ratio:.4g} < {cfg.jacobian_min_ratio:.4g}"
            )
        if sample.singularity is not None and 0.0 < sample.singularity < cfg.singularity_min:
            reasons.append("자코비안 특이점 지표 저하")
        if len(sample.joint_deg) >= 5 and abs(sample.joint_deg[4]) < cfg.wrist_singularity_margin_deg:
            reasons.append("J5 손목 특이점 margin")
        return reasons

    def set_auto_balance(self, enabled: bool) -> Tuple[bool, str]:
        with self.lock:
            if enabled:
                reasons = self._auto_preflight_locked()
                start_authority_reason = self._trusted_rt_authority_reason_locked(
                    require_standby=True,
                    require_stationary=True,
                )
                if start_authority_reason:
                    reasons.append(start_authority_reason)
                if reasons:
                    message = "; ".join(reasons)
                    self.add_event("WARN", "자동 제어 차단: " + message)
                    return False, message
                self.runtime.auto_balance = True
                self.runtime.last_stop_settled_at = 0.0
                self.runtime.software_stop_latched = False
                self.controller.reset(keep_trim=self.config.auto_trim_enabled)
                self.metrics_tracker.reset(time.monotonic())
                self._last_control = 0.0
                self.nominal_task_pose = list(self.sample.tcp_pose) if self.sample else None
                self._invalid_count = 0
                self._raw_invalid_since = None
                self._raw_invalid_reason = ""
                self._kinematic_invalid_since = None
                self._last_kinematic_sample = None
                self.add_event("INFO", "자동 밸런싱 ON")
                return True, "자동 밸런싱 ON"
            self._stop_locked(2, "자동 밸런싱 OFF", latch=False)
            return True, "자동 밸런싱 OFF"

    def _stop_locked(self, mode: int, reason: str, latch: bool, allow_in_dry: bool = False) -> None:
        was_active = (
            self.runtime.auto_balance
            or self.runtime.baseline_motion_active
            or self.runtime.manual_motion_active
            or self.runtime.alter_enabled
        )
        self.runtime.auto_balance = False
        self.runtime.handoff_pending = False
        self._pending_handoff_command = None
        self.runtime.baseline_motion_active = False
        self.runtime.baseline_motion_kind = ""
        self.runtime.manual_motion_active = False
        self.runtime.alter_enabled = False
        if latch:
            self.runtime.software_stop_latched = True
        self.controller.reset(keep_trim=False)
        self.output = ControlOutput(mode="STOPPED")
        self._raw_invalid_since = None
        self._raw_invalid_reason = ""
        self._kinematic_invalid_since = None
        self._last_kinematic_sample = None
        needs_stop = was_active or mode == 0
        if needs_stop:
            stop_request_id = self.runtime.stop_request_id
            if not self.config.dry_run or allow_in_dry:
                self.runtime.stop_request_id += 1
                stop_request_id = self.runtime.stop_request_id
                self.runtime.stop_pending = True
                self.runtime.stop_acknowledged = False
                self.runtime.stop_acknowledged_at = 0.0
                self.runtime.stop_settle_frames = 0
                self.runtime.last_stop_settled_at = 0.0
                self._stop_settle_last_evidence = 0.0
                self.runtime.stop_requested_at = time.monotonic()
                self.runtime.stop_mode = int(mode)
                # Controller-side AlterMotion remains unknown until the
                # DisableAlterMotion service explicitly acknowledges success.
                self.runtime.alter_disable_pending = True
                self.runtime.alter_disable_request_id += 1
            else:
                self.runtime.alter_disable_pending = False
            self.outgoing.append({
                "type": "stop",
                "mode": int(mode),
                "reason": reason,
                "allow_in_dry": bool(allow_in_dry),
                "stop_request_id": stop_request_id,
            })
            self.outgoing.append({
                "type": "disable_alter",
                "allow_in_dry": bool(allow_in_dry),
                "disable_request_id": self.runtime.alter_disable_request_id,
            })
        self.add_event("STOP", reason)

    def software_stop(self, reason: str = "GUI 소프트웨어 모션 정지") -> None:
        with self.lock:
            self._stop_locked(0, reason, latch=True)

    def compensating_stop(self, reason: str) -> None:
        """Reissue a real stop even if the GUI has since entered dry-run."""
        with self.lock:
            self.runtime.fault_latched = True
            self.runtime.fault_message = reason
            self._stop_locked(0, reason, latch=True, allow_in_dry=True)

    def latch_executor_failure(self, reason: str) -> Tuple[bool, bool]:
        """Permanently poison motion authority after an uncaught ROS callback.

        Returns ``(newly_latched, hardware_stop_required)``.  A process that
        has remained purely dry-run must not manufacture a real service call.
        """
        with self.lock:
            hardware_stop_required = not self.config.dry_run
            if self.runtime.executor_failure_latched:
                return False, hardware_stop_required
            self.runtime.executor_failure_latched = True
            self.runtime.fault_latched = True
            self.runtime.fault_message = reason
            if hardware_stop_required:
                self._stop_locked(0, reason, latch=True)
                self.runtime.physical_estop_required = True
                self.runtime.physical_estop_verified = False
                self.add_event("CRITICAL", reason + "; 물리 E-stop으로 정지를 확인하세요")
            else:
                self.add_event("CRITICAL", reason + "; dry-run 재시작 필요")
            return True, hardware_stop_required

    def trip_fault(self, reason: str) -> None:
        with self.lock:
            if self.runtime.fault_latched and self.runtime.software_stop_latched:
                return
            self.runtime.fault_latched = True
            self.runtime.fault_message = reason
            self._stop_locked(0, "페일세이프: " + reason, latch=True)

    def clear_fault(self) -> Tuple[bool, str]:
        with self.lock:
            if self.runtime.executor_failure_latched:
                return False, "ROS executor 예외 후에는 프로그램을 완전 재시작해야 합니다"
            if self.runtime.stop_pending:
                return False, "MoveStop 응답 후 새 STANDBY 상태를 확인할 때까지 해제 금지"
            if self.runtime.unresolved_motion_requests:
                return False, "timeout된 motion service 응답이 아직 미해결이므로 해제 금지"
            if self.runtime.alter_disable_pending:
                return False, "DisableAlterMotion success 확인 전에는 해제 금지"
            if self.runtime.physical_estop_required and not self.runtime.physical_estop_verified:
                return False, "물리 E-stop으로 정지를 확인한 후 해당 사전점검을 다시 표시하세요"
            if not self.config.dry_run:
                if self.sample is None or self.sample.robot_state not in (1,):
                    return False, "로봇 STANDBY와 물리 원인 해제를 먼저 확인"
                if time.monotonic() - self.sample.timestamp > self.config.comm_timeout_s:
                    return False, "상태 토픽 stale"
            self.runtime.fault_latched = False
            self.runtime.software_stop_latched = False
            self.runtime.fault_message = ""
            self.runtime.physical_estop_required = False
            self._invalid_count = 0
            self.add_event("INFO", "정지/고장 latch 해제(자동 재개 안 함)")
            return True, "해제됨; 자동 제어는 수동으로 다시 켜세요"

    def mark_stop_acknowledged(self, stop_request_id: int) -> None:
        with self.lock:
            if self.runtime.stop_pending and int(stop_request_id) == self.runtime.stop_request_id:
                self.runtime.stop_acknowledged = True
                self.runtime.stop_acknowledged_at = time.monotonic()
                # A later retry acknowledgement becomes the new ordering
                # barrier.  Never retain stationary frames collected before
                # the most recently accepted MoveStop response.
                self.runtime.stop_settle_frames = 0
                self._stop_settle_last_evidence = 0.0

    def require_physical_estop(self, reason: str) -> None:
        with self.lock:
            if self.runtime.physical_estop_required:
                return
            self.runtime.physical_estop_required = True
            self.runtime.physical_estop_verified = False
            self.runtime.fault_latched = True
            self.runtime.fault_message = reason
            self.add_event("CRITICAL", reason + "; 물리 E-stop으로 정지를 확인하세요")

    def mark_motion_request_timed_out(self, count: int = 1) -> None:
        with self.lock:
            self.runtime.unresolved_motion_requests += max(0, int(count))

    def resolve_timed_out_motion_request(self, count: int = 1) -> None:
        with self.lock:
            self.runtime.unresolved_motion_requests = max(
                0, self.runtime.unresolved_motion_requests - max(0, int(count))
            )

    def _begin_manual_handoff_locked(self, command: Dict[str, Any], kind: str) -> None:
        """Stop feedback MoveL, settle, then start one Alter baseline.

        Feedback-only auto control continually replaces asynchronous MoveL
        targets.  Enabling AlterMotion before that physical trajectory has
        stopped would double-apply the correction and make motion lifecycle
        attribution ambiguous.  This planned stop keeps auto intent armed but
        pauses all outputs until the normal stop barriers have settled.
        """
        self._pending_handoff_command = dict(command)
        self.runtime.handoff_pending = True
        self.runtime.baseline_motion_active = False
        self.runtime.baseline_motion_kind = kind
        self.runtime.alter_enabled = False
        self.controller.reset(keep_trim=self.config.auto_trim_enabled)
        self.output = ControlOutput(mode="MANUAL_HANDOFF_STOP")
        self.runtime.stop_request_id += 1
        self.runtime.stop_pending = True
        self.runtime.stop_acknowledged = False
        self.runtime.stop_acknowledged_at = 0.0
        self.runtime.stop_settle_frames = 0
        self.runtime.last_stop_settled_at = 0.0
        self._stop_settle_last_evidence = 0.0
        self.runtime.stop_requested_at = time.monotonic()
        self.runtime.stop_mode = 0
        self.runtime.alter_disable_pending = True
        self.runtime.alter_disable_request_id += 1
        self.outgoing.append({
            "type": "stop",
            "mode": 0,
            "reason": f"{kind}+AlterMotion 안전 handoff",
            "allow_in_dry": False,
            "stop_request_id": self.runtime.stop_request_id,
        })
        self.outgoing.append({
            "type": "disable_alter",
            "allow_in_dry": False,
            "disable_request_id": self.runtime.alter_disable_request_id,
        })
        self.add_event("MOTION", f"{kind}+AlterMotion handoff: 기존 MoveL 정지·정착 대기")

    def _handoff_safety_reasons_locked(self, command: Dict[str, Any]) -> List[str]:
        """Revalidate the settled pose and target before Alter is re-enabled."""
        reasons = self._auto_preflight_locked()
        alter_envelope = math.sqrt(2.0) * self.config.max_translation_mm
        if self.sample is None:
            reasons.append("handoff 정착 TCP 상태 없음")
        else:
            for index, axis in enumerate("XYZ"):
                low = self.config.workspace_min[index] + self.config.workspace_margin_mm + alter_envelope
                high = self.config.workspace_max[index] - self.config.workspace_margin_mm - alter_envelope
                if not low <= self.sample.tcp_pose[index] <= high:
                    reasons.append(f"handoff 후 현재 TCP {axis} AlterMotion clearance 부족")
        target = list(command.get("target", []))
        if command.get("type") == "move_line_alter":
            if len(target) != 6 or not finite(target):
                reasons.append("handoff MoveL 목표 결손/NaN")
            else:
                for index, axis in enumerate("XYZ"):
                    low = self.config.workspace_min[index] + self.config.workspace_margin_mm + alter_envelope
                    high = self.config.workspace_max[index] - self.config.workspace_margin_mm - alter_envelope
                    if not low <= target[index] <= high:
                        reasons.append(f"handoff MoveL 목표 {axis} AlterMotion envelope 위반")
        elif command.get("type") == "move_joint_alter":
            if len(target) != 6 or not finite(target):
                reasons.append("handoff MoveJ 목표 결손/NaN")
            else:
                for index, value in enumerate(target):
                    low = self.config.joint_min[index] + self.config.joint_limit_margin_deg
                    high = self.config.joint_max[index] - self.config.joint_limit_margin_deg
                    if not low <= value <= high:
                        reasons.append(f"handoff MoveJ 목표 J{index + 1} limit margin 위반")
        else:
            reasons.append("handoff command type 비정상")
        return list(dict.fromkeys(reasons))

    def settle_stop_if_standby(self) -> bool:
        with self.lock:
            if not self.runtime.stop_pending or not self.runtime.stop_acknowledged or self.config.dry_run:
                return False
            if self.runtime.unresolved_motion_requests or self.runtime.alter_disable_pending:
                return False
            if not (
                self.runtime.topics_ready
                and self.runtime.rt_publishers_unique
                and self.sample is not None
                and self.sample.trusted_rt
            ):
                self.runtime.stop_settle_frames = 0
                self._stop_settle_last_evidence = 0.0
                return False
            if self.sample is None or self.sample.robot_state != 1:
                self.runtime.stop_settle_frames = 0
                self._stop_settle_last_evidence = 0.0
                return False
            evidence_stamp = min(
                self.sample.robot_state_timestamp,
                self.sample.tcp_velocity_timestamp,
                self.sample.joint_velocity_timestamp,
            )
            graph_verified_at = self.runtime.rt_graph_verified_at
            if (
                self.runtime.stop_acknowledged_at <= 0.0
                or evidence_stamp <= self.runtime.stop_acknowledged_at
                or time.monotonic() - evidence_stamp > self.config.comm_timeout_s
                # Absolute RT topics are shared across namespaces.  Accept a
                # stop frame only when all eight publisher counts were checked
                # after both the MoveStop response and this evidence frame.
                or graph_verified_at <= self.runtime.stop_acknowledged_at
                or graph_verified_at < evidence_stamp
                or time.monotonic() - graph_verified_at > 0.75
            ):
                self.runtime.stop_settle_frames = 0
                self._stop_settle_last_evidence = 0.0
                return False
            if (
                norm(self.sample.tcp_vel[:3]) > self.config.zero_max_tcp_speed_mm_s
                or norm(self.sample.tcp_vel[3:6]) > self.config.zero_max_angular_speed_deg_s
                or max((abs(value) for value in self.sample.joint_vel_deg_s[:6]), default=float("inf"))
                > self.config.zero_max_joint_speed_deg_s
            ):
                self.runtime.stop_settle_frames = 0
                self._stop_settle_last_evidence = 0.0
                return False
            if evidence_stamp > self._stop_settle_last_evidence:
                self._stop_settle_last_evidence = evidence_stamp
                self.runtime.stop_settle_frames += 1
            if self.runtime.stop_settle_frames < 2:
                return False
            self.runtime.stop_pending = False
            self.runtime.stop_acknowledged = False
            self.runtime.stop_acknowledged_at = 0.0
            self.runtime.stop_settle_frames = 0
            self.runtime.last_stop_settled_at = time.monotonic()
            self._stop_settle_last_evidence = 0.0
            self.add_event("INFO", "MoveStop 응답 + 신규 STANDBY 정착 확인")
            handoff_command = self._pending_handoff_command
            if self.runtime.handoff_pending and handoff_command is not None:
                self.runtime.handoff_pending = False
                self._pending_handoff_command = None
                reasons = self._handoff_safety_reasons_locked(handoff_command)
                if reasons:
                    self.runtime.auto_balance = False
                    self.runtime.baseline_motion_kind = ""
                    self.runtime.fault_latched = True
                    self.runtime.fault_message = "handoff 재검증 실패: " + "; ".join(reasons)
                    self.add_event("ERROR", self.runtime.fault_message)
                else:
                    self.runtime.baseline_motion_active = True
                    self.runtime.last_stop_settled_at = 0.0
                    self.runtime.baseline_motion_kind = (
                        "MoveL" if handoff_command.get("type") == "move_line_alter" else "MoveJ"
                    )
                    self._last_kinematic_sample = None
                    self._manual_motion_started = time.monotonic()
                    self.outgoing.append(handoff_command)
                    self.add_event(
                        "MOTION",
                        f"{self.runtime.baseline_motion_kind}+AlterMotion baseline handoff 시작",
                    )
            return True

    def request_task_move(self, target: Sequence[float]) -> Tuple[bool, str]:
        with self.lock:
            if len(target) != 6 or not finite(target):
                return False, "Task 타겟은 유한한 6개 값이어야 합니다"
            reasons = self._manual_preflight_locked()
            alter_envelope = math.sqrt(2.0) * self.config.max_translation_mm if self.runtime.auto_balance else 0.0
            for i, axis in enumerate("XYZ"):
                low = self.config.workspace_min[i] + self.config.workspace_margin_mm + alter_envelope
                high = self.config.workspace_max[i] - self.config.workspace_margin_mm - alter_envelope
                if not low <= target[i] <= high:
                    reasons.append(f"목표 {axis} workspace/AlterMotion envelope margin 위반")
                if self.runtime.auto_balance and self.sample is not None and not low <= self.sample.tcp_pose[i] <= high:
                    reasons.append(f"현재 TCP {axis}에 AlterMotion 보정 clearance 부족")
            if reasons:
                return False, "; ".join(reasons)
            target_pose = [float(value) for value in target]
            if self.config.dry_run:
                self.simulator.nominal_pose = list(target_pose)
                self.nominal_task_pose = list(target_pose)
            elif self.runtime.auto_balance:
                self._begin_manual_handoff_locked(
                    {"type": "move_line_alter", "target": target_pose, "purpose": "manual"},
                    "MoveL",
                )
            else:
                if self.sample is not None and self.sample.robot_state != 1:
                    return False, "수동 MoveL은 로봇 STANDBY에서만 시작하세요"
                self.nominal_task_pose = list(target_pose)
                self.outgoing.append({"type": "move_line", "target": target_pose, "purpose": "manual"})
                self.runtime.manual_motion_active = True
                self.runtime.last_stop_settled_at = 0.0
                self._last_kinematic_sample = None
                self._manual_motion_started = time.monotonic()
            self.add_event("MOTION", "Task 목표 요청" + (" + AlterMotion 밸런싱 중첩" if self.runtime.auto_balance else ""))
            if self.runtime.handoff_pending:
                return True, "기존 자동 MoveL 정지·정착 후 Task+AlterMotion을 시작합니다"
            return True, "Task 이동 요청됨"

    def request_joint_move(self, target: Sequence[float], purpose: str = "manual") -> Tuple[bool, str]:
        with self.lock:
            if len(target) != 6 or not finite(target):
                return False, "Joint 타겟은 유한한 6개 값이어야 합니다"
            reasons = self._manual_preflight_locked()
            for i, value in enumerate(target):
                low = self.config.joint_min[i] + self.config.joint_limit_margin_deg
                high = self.config.joint_max[i] - self.config.joint_limit_margin_deg
                if not low <= value <= high:
                    reasons.append(f"목표 J{i + 1} 리미트 margin 위반")
            if self.runtime.auto_balance and not self.runtime.joint_alter_experimental_ack:
                reasons.append("MoveJ+AlterMotion 비검증 중첩 실험 동의 필요")
            if self.runtime.auto_balance and self.sample is not None:
                alter_envelope = math.sqrt(2.0) * self.config.max_translation_mm
                for i, axis in enumerate("XYZ"):
                    low = self.config.workspace_min[i] + self.config.workspace_margin_mm + alter_envelope
                    high = self.config.workspace_max[i] - self.config.workspace_margin_mm - alter_envelope
                    if not low <= self.sample.tcp_pose[i] <= high:
                        reasons.append(f"현재 TCP {axis}에 AlterMotion 보정 clearance 부족")
            if not self.runtime.auto_balance and self.sample is not None and self.sample.robot_state != 1:
                reasons.append("수동 MoveJ는 로봇 STANDBY에서만 시작 가능")
            if reasons:
                return False, "; ".join(reasons)
            if self.config.dry_run:
                self.simulator.joints = [float(value) for value in target]
                self.add_event("MOTION", "드라이런 Joint 위치 적용")
                return True, "드라이런 Joint 이동 완료"
            command_type = "move_joint_alter" if self.runtime.auto_balance else "move_joint"
            if command_type == "move_joint_alter":
                self._begin_manual_handoff_locked(
                    {"type": command_type, "target": [float(value) for value in target], "purpose": purpose},
                    "MoveJ",
                )
            else:
                self.outgoing.append({"type": command_type, "target": [float(value) for value in target], "purpose": purpose})
                self.runtime.manual_motion_active = True
                self.runtime.last_stop_settled_at = 0.0
                self._last_kinematic_sample = None
                self._manual_motion_started = time.monotonic()
            self.add_event("MOTION", "Joint 이동 요청" + (" + AlterMotion" if command_type.endswith("alter") else ""))
            if self.runtime.handoff_pending:
                return True, "기존 자동 MoveL 정지·정착 후 Joint+AlterMotion을 시작합니다"
            return True, "Joint 이동 요청됨"

    def mark_alter_enabled(self, enabled: bool) -> bool:
        with self.lock:
            if enabled and (
                not self.runtime.auto_balance
                or not self.runtime.baseline_motion_active
                or self.runtime.stop_pending
                or self.runtime.fault_latched
                or self.runtime.software_stop_latched
                or self.runtime.alter_disable_pending
                or self.runtime.unresolved_motion_requests > 0
            ):
                self.add_event("WARN", "stop/fault 중 늦은 EnableAlterMotion success 적용 거부")
                return False
            self.runtime.alter_enabled = bool(enabled)
            return True

    def mark_alter_disabled(self, disable_request_id: int) -> None:
        with self.lock:
            if int(disable_request_id) != self.runtime.alter_disable_request_id:
                return
            self.runtime.alter_enabled = False
            self.runtime.alter_disable_pending = False

    def manual_joint_complete(self) -> None:
        with self.lock:
            if not self.runtime.baseline_motion_active:
                return
            kind = self.runtime.baseline_motion_kind
            self.runtime.baseline_motion_active = False
            self.runtime.baseline_motion_kind = ""
            self.runtime.alter_enabled = False
            self.runtime.alter_disable_pending = True
            self.runtime.alter_disable_request_id += 1
            self.outgoing.append({
                "type": "disable_alter",
                "disable_request_id": self.runtime.alter_disable_request_id,
            })
            if self.sample is not None:
                self.nominal_task_pose = list(self.sample.tcp_pose)
            self.controller.reset(keep_trim=self.config.auto_trim_enabled)
            self.add_event("INFO", f"{kind or '기준'} 기준궤적 종료; 현재 TCP를 새 nominal로 캡처")

    def manual_motion_complete(self) -> None:
        with self.lock:
            if not self.runtime.manual_motion_active:
                return
            self.runtime.manual_motion_active = False
            self.add_event("INFO", "수동/Home 비동시 궤적 종료")

    def capture_home(self) -> Tuple[bool, str]:
        with self.lock:
            if self.sample is None:
                return False, "현재 Joint 상태 없음"
            authority_reason = self._trusted_rt_authority_reason_locked(
                require_standby=True,
                require_stationary=True,
            )
            if authority_reason:
                return False, authority_reason
            if not self.config.dry_run and self.sample.robot_state != 1:
                return False, "로봇 STANDBY에서만 Home을 캡처하세요"
            self.config.home_joint = list(self.sample.joint_deg[:6])
            self.runtime.home_confirmed = True
            self.add_event("INFO", "현재 자세를 Home으로 캡처")
            return True, "Home 캡처 완료"

    def go_home(self) -> Tuple[bool, str]:
        with self.lock:
            if not self.runtime.home_confirmed:
                return False, "먼저 현재 자세를 Home으로 캡처하세요"
            if self.runtime.auto_balance or self.runtime.baseline_motion_active or self.runtime.manual_motion_active:
                self._stop_locked(2, "Home 복귀 전 자동/기준궤적 정지", latch=False)
                return False, "먼저 동작을 정지했습니다. STANDBY 확인 후 Home을 다시 누르세요"
        return self.request_joint_move(self.config.home_joint, purpose="home")

    def capture_validation(self, label: str) -> Tuple[bool, str]:
        with self.lock:
            if self.sample is None or self.sample.robot_state != 1:
                return False, "로봇 STANDBY에서만 검증 캡처 가능"
            authority_reason = self._trusted_rt_authority_reason_locked(
                require_standby=True,
                require_stationary=True,
            )
            if authority_reason:
                return False, authority_reason
            if (
                norm(self.sample.tcp_vel[:3]) > self.config.zero_max_tcp_speed_mm_s
                or norm(self.sample.tcp_vel[3:6]) > self.config.zero_max_angular_speed_deg_s
                or max((abs(value) for value in self.sample.joint_vel_deg_s[:6]), default=float("inf"))
                > self.config.zero_max_joint_speed_deg_s
            ):
                return False, "선형/각/관절 속도가 낮아진 후 검증을 캡처하세요"
            ok, message = self.validation.capture(label, list(self.position_history), self.config)
            self.runtime.validation_passed = self.validation.passed
            self.runtime.validation_status = self.validation.status
            self.add_event("INFO" if ok else "WARN", "검증 캡처: " + message)
            return ok, message

    def simulation_remove_ball(self) -> None:
        with self.lock:
            if self.config.dry_run:
                self.simulator.remove_ball()
                self.add_event("SIM", "공 제거")

    def simulation_place_ball(self, x_mm: float, y_mm: float) -> None:
        with self.lock:
            if self.config.dry_run:
                self.simulator.place_ball(x_mm, y_mm, self.config)
                self.add_event("SIM", f"공 배치 Tool (Y={x_mm:.1f}, Z={y_mm:.1f}) mm")

    def start_logging(self, path: str) -> Tuple[bool, str]:
        try:
            self.logger.start(path)
        except Exception as exc:
            return False, f"로깅 시작 실패: {exc}"
        with self.lock:
            self._pending_log_events.clear()
            self.runtime.logging = True
            self.runtime.logging_path = self.logger.path
            self.add_event("INFO", "CSV 로깅 시작: " + self.logger.path)
            return True, self.logger.path

    def stop_logging(self) -> None:
        with self.lock:
            path = self.logger.path
            self.runtime.logging = False
            self.add_event("INFO", "CSV 로깅 종료: " + path)
        self.logger.stop()
        error = self.logger.pop_error()
        if error:
            with self.lock:
                self.add_event("ERROR", error)

    def ingest_sample(self, sample: RobotSample) -> None:
        with self.lock:
            self._ingest_sample_locked(sample)

    def _raw_ball_safety_reason_locked(self, sample: RobotSample) -> str:
        """Hard physical ball gate evaluated at the full joined RT rate."""
        cfg = self.config
        if not self.estimator.zeroed:
            return "Zeroing 기준 소실"
        try:
            wrench = vsub(self.estimator.transform_wrench(sample, cfg), self.estimator.baseline)
        except Exception as exc:
            return f"wrench 변환 실패: {exc}"
        if len(wrench) != 6 or not finite(wrench):
            return "raw wrench NaN/결손"
        fx, fy, fz, mx, my, mz = wrench
        abs_fz = abs(fz)
        if abs_fz < cfg.min_normal_force_n:
            return "raw 법선 힘 부족/공 없음"
        normal_ratio = abs_fz / max(cfg.ball_mass_kg * G, EPS)
        if not cfg.min_normal_ratio <= normal_ratio <= cfg.max_normal_ratio:
            return f"raw Fnormal(Tool Fx)/mg={normal_ratio:.3f} 범위 이탈"
        h = cfg.surface_z_mm / 1000.0
        x_m = (h * fx - my) / fz
        y_m = (mx + h * fy) / fz
        residual = abs(mz - (x_m * fy - y_m * fx))
        if residual > cfg.residual_moment_limit_nm:
            return f"raw Mnormal(Tool Mx) residual={residual:.4g} Nm 초과"
        safe_radius_mm = cfg.plate_radius_mm - cfg.ball_radius_mm - cfg.ball_edge_margin_mm
        radius_mm = 1000.0 * math.hypot(x_m, y_m)
        if radius_mm > safe_radius_mm:
            return f"raw 공 중심 반경={radius_mm:.1f} mm edge 침범"
        return ""

    def _raw_motion_safety_reason_locked(self, sample: RobotSample) -> str:
        """Observe the total baseline+Alter motion at the full RT rate."""
        cfg = self.config
        linear_velocity = list(sample.tcp_vel[:3])
        angular_velocity = list(sample.tcp_vel[3:6])
        joint_velocity = list(sample.joint_vel_deg_s[:6])
        previous = self._last_kinematic_sample
        self._last_kinematic_sample = (
            sample.timestamp,
            list(linear_velocity),
            list(angular_velocity),
            list(joint_velocity),
        )
        linear_speed = norm(linear_velocity)
        angular_speed = norm(angular_velocity)
        joint_speed = max((abs(value) for value in joint_velocity), default=0.0)
        if linear_speed > 1.05 * cfg.max_tcp_linear_speed_mm_s:
            return f"total TCP linear speed={linear_speed:.1f} mm/s 초과"
        if angular_speed > 1.05 * cfg.max_tcp_angular_speed_deg_s:
            return f"total TCP angular speed={angular_speed:.1f} deg/s 초과"
        if joint_speed > 1.05 * cfg.max_observed_joint_speed_deg_s:
            return f"observed joint speed={joint_speed:.1f} deg/s 초과"
        if previous is not None:
            previous_time, previous_linear, previous_angular, previous_joint = previous
            dt = sample.timestamp - previous_time
            if not 1.0e-4 <= dt <= 0.20:
                return f"가속도 감시 RT cadence 비정상(dt={dt:.3f}s)"
            linear_acc = norm(vsub(linear_velocity, previous_linear)) / dt
            angular_acc = norm(vsub(angular_velocity, previous_angular)) / dt
            joint_acc = max(
                (abs(joint_velocity[i] - previous_joint[i]) / dt for i in range(6)),
                default=0.0,
            )
            if linear_acc > 1.20 * cfg.max_tcp_linear_acc_mm_s2:
                return f"observed TCP linear acceleration={linear_acc:.1f} mm/s² 초과"
            if angular_acc > 1.20 * cfg.max_tcp_angular_acc_deg_s2:
                return f"observed TCP angular acceleration={angular_acc:.1f} deg/s² 초과"
            if joint_acc > 1.20 * cfg.max_observed_joint_acc_deg_s2:
                return f"observed joint acceleration={joint_acc:.1f} deg/s² 초과"
        return ""

    def _ingest_sample_locked(self, sample: RobotSample) -> None:
        cfg, now = self.config, sample.timestamp
        self.sample = sample
        self.runtime.state_source = sample.source
        self.runtime.robot_state_text = ROBOT_STATE_NAMES.get(sample.robot_state, str(sample.robot_state))
        if not cfg.dry_run and sample.trusted_rt and sample.robot_state == 2:
            # A settled Stop token proves only the physical epoch in which it
            # was collected.  Any motion, including an external TP/client jog,
            # consumes that proof before real→dry may stop monitoring.
            self.runtime.last_stop_settled_at = 0.0
        self.runtime.last_update = now
        self._raw_times.append(now)
        if len(self._raw_times) >= 2:
            elapsed = self._raw_times[-1] - self._raw_times[0]
            self.runtime.raw_topic_hz = (len(self._raw_times) - 1) / elapsed if elapsed > 0.0 else 0.0
        if not cfg.dry_run:
            graph_fresh = (
                self.runtime.rt_graph_verified_at > 0.0
                and time.monotonic() - self.runtime.rt_graph_verified_at <= 0.75
            )
            recovered = (
                self._transport_loss_handled
                and self.runtime.connected_requested
                and self.runtime.topics_ready
                and self.runtime.rt_publishers_unique
                and graph_fresh
                and sample.trusted_rt
                and sample.timestamp > self._transport_loss_at
            )
            if recovered:
                self._transport_loss_handled = False
                self.add_event("ROS", "RT 스트림 재개; 실물 승인/Zero/검증은 계속 무효")
            self.runtime.connected = (
                self.runtime.connected_requested
                and not self._transport_loss_handled
                and self.runtime.topics_ready
                and self.runtime.rt_publishers_unique
                and graph_fresh
                and sample.trusted_rt
            )
        if self.runtime.auto_balance and not cfg.dry_run:
            raw_reason = self._raw_ball_safety_reason_locked(sample)
            if raw_reason:
                if self._raw_invalid_since is None:
                    self._raw_invalid_since = now
                self._raw_invalid_reason = raw_reason
                if (
                    now - self._raw_invalid_since >= cfg.raw_safety_grace_s
                    and not self.runtime.fault_latched
                ):
                    self.runtime.fault_latched = True
                    self.runtime.fault_message = raw_reason
                    self._stop_locked(0, "raw RT 공/센서 하드 게이트: " + raw_reason, latch=True)
            else:
                self._raw_invalid_since = None
                self._raw_invalid_reason = ""
        active_motion = (
            self.runtime.auto_balance
            or self.runtime.baseline_motion_active
            or self.runtime.manual_motion_active
        )
        if active_motion and not cfg.dry_run:
            state_reasons = self._sample_safety_reasons_locked()
            if state_reasons and not self.runtime.fault_latched:
                self.runtime.fault_latched = True
                self.runtime.fault_message = "; ".join(state_reasons)
                self._stop_locked(0, "full-rate 상태/리미트 게이트: " + state_reasons[0], latch=True)
                return
            kinematic_reason = self._raw_motion_safety_reason_locked(sample)
            if kinematic_reason and not self.runtime.fault_latched:
                # Motion limits are authority boundaries, not noisy ball
                # presence estimates: one valid RT frame over the limit stops.
                self._kinematic_invalid_since = now
                self.runtime.fault_latched = True
                self.runtime.fault_message = kinematic_reason
                self._stop_locked(0, "full-rate 합성 속도/가속도 게이트: " + kinematic_reason, latch=True)
            else:
                self._kinematic_invalid_since = None
        if not cfg.dry_run and not sample.trusted_rt:
            # Legacy RobotState remains visible for diagnostics, but it must
            # never feed zero, filters, validation history, or control state.
            self.estimate = PositionEstimate(
                timestamp=now,
                reason="legacy/custom RobotState monitor-only; trusted RT required",
            )
            return
        if not self.runtime.tracking_enabled:
            return
        if now - self._last_processed + 1.0e-9 < 1.0 / cfg.sample_hz:
            return
        self._last_processed = now
        previous_zero = self.estimator.zeroed
        self.estimate = self.estimator.process(sample, cfg, self.runtime.auto_balance)
        self.runtime.zeroed = self.estimator.zeroed
        self.runtime.zeroing = self.estimator.zero_requested
        self.runtime.zeroing_progress = (
            len(self.estimator.zero_samples_buffer) / max(1, cfg.zero_samples) if self.estimator.zero_requested else 0.0
        )
        if self.estimator.zeroed and not previous_zero:
            self.add_event("INFO", "Zeroing 완료; 실물에서 중앙/Tool ±Y/±Z 검증 필요")
        self.position_history.append(copy.deepcopy(self.estimate))
        self._processed_times.append(now)
        if len(self._processed_times) >= 2:
            elapsed = self._processed_times[-1] - self._processed_times[0]
            self.runtime.effective_sample_hz = (len(self._processed_times) - 1) / elapsed if elapsed > 0 else 0.0
        if self.runtime.auto_balance:
            if not self.estimate.valid or self.estimate.confidence < cfg.confidence_min:
                self._invalid_count += 1
            else:
                self._invalid_count = 0
            if self._invalid_count >= cfg.invalid_grace_samples:
                self.runtime.fault_latched = True
                self.runtime.fault_message = self.estimate.reason
                self._stop_locked(0, "센서/공 이탈: " + self.estimate.reason, latch=True)
        if self.logger.active:
            self.logger.write(sample, self.estimate, self.output, " | ".join(self._pending_log_events))
            self._pending_log_events.clear()
        log_error = self.logger.pop_error()
        if log_error:
            self.runtime.logging = False
            self.add_event("ERROR", log_error)

    def tick(self, now: Optional[float] = None) -> None:
        now = time.monotonic() if now is None else now
        with self.lock:
            cfg = self.config
            if cfg.dry_run:
                dt = clamp(now - self._last_sim, 1.0e-4, 0.05)
                self._last_sim = now
                self.simulator.step(dt, self.output, cfg)
                self._ingest_sample_locked(self.simulator.make_sample(now, self.output, cfg))
            elif self.runtime.connected_requested and self.sample is not None:
                if now - self.sample.timestamp > cfg.comm_timeout_s:
                    self.handle_transport_loss("ROS 상태 토픽 타임아웃")
                elif self.runtime.manual_motion_active or self.runtime.baseline_motion_active:
                    reasons = self._sample_safety_reasons_locked()
                    if reasons:
                        self.runtime.fault_latched = True
                        self.runtime.fault_message = "; ".join(reasons)
                        self._stop_locked(0, "수동 동작 중 안전 조건 위반: " + reasons[0], latch=True)

            if not self.runtime.auto_balance:
                return
            if (
                self.runtime.stop_pending
                or self.runtime.handoff_pending
                or self.runtime.alter_disable_pending
                or self.runtime.fault_latched
                or self.runtime.software_stop_latched
            ):
                # These are intentional control pauses, not scheduler misses.
                # Re-arm the cadence epoch so handoff or ordered Disable can
                # resume without a false missed-cycle stop.
                self._last_control = 0.0
                return
            if now - self._last_control < 1.0 / cfg.control_hz:
                return
            control_period = 1.0 / cfg.control_hz
            elapsed_control = control_period if self._last_control <= 0.0 else now - self._last_control
            if (
                not cfg.dry_run
                and self._last_control > 0.0
                and elapsed_control > max(1.5 * control_period, control_period + 0.05)
            ):
                self.runtime.fault_latched = True
                self.runtime.fault_message = (
                    f"제어 주기 누락({elapsed_control:.3f}s > {control_period:.3f}s nominal)"
                )
                self._stop_locked(0, self.runtime.fault_message, latch=True)
                return
            self._last_control = now
            reasons = self._auto_preflight_locked(
                allow_active_auto_baseline=self.runtime.baseline_motion_active
            )
            if reasons:
                self.runtime.fault_latched = True
                self.runtime.fault_message = "; ".join(reasons)
                self._stop_locked(0, "제어 중 안전 조건 위반: " + reasons[0], latch=True)
                return
            try:
                candidate_output = self.controller.compute(self.estimate, cfg, control_period)
            except Exception as exc:
                self.runtime.fault_latched = True
                self.runtime.fault_message = f"제어 연산 예외: {type(exc).__name__}: {exc}"
                self._stop_locked(0, self.runtime.fault_message, latch=True)
                return
            output_values = [
                candidate_output.timestamp,
                candidate_output.translation_x_mm,
                candidate_output.translation_y_mm,
                candidate_output.translation_vx_mm_s,
                candidate_output.translation_vy_mm_s,
                candidate_output.translation_ax_mm_s2,
                candidate_output.translation_ay_mm_s2,
                candidate_output.tilt_rx_deg,
                candidate_output.tilt_ry_deg,
                candidate_output.desired_ax_m_s2,
                candidate_output.desired_ay_m_s2,
                candidate_output.trim_rx_deg,
                candidate_output.trim_ry_deg,
            ]
            if not finite(output_values):
                self.runtime.fault_latched = True
                self.runtime.fault_message = "제어 출력 NaN/Inf"
                self._stop_locked(0, self.runtime.fault_message, latch=True)
                return
            self.output = candidate_output
            self.metrics = self.metrics_tracker.update(self.estimate, self.output, cfg)
            if cfg.dry_run:
                return
            if self.runtime.baseline_motion_active:
                if self.runtime.alter_enabled and self.sample is not None:
                    alter_envelope = math.sqrt(2.0) * cfg.max_translation_mm
                    for i, axis in enumerate("XYZ"):
                        low = cfg.workspace_min[i] + cfg.workspace_margin_mm + alter_envelope
                        high = cfg.workspace_max[i] - cfg.workspace_margin_mm - alter_envelope
                        if not low <= self.sample.tcp_pose[i] <= high:
                            self.runtime.fault_latched = True
                            self.runtime.fault_message = f"AlterMotion {axis} workspace clearance 부족"
                            self._stop_locked(0, self.runtime.fault_message, latch=True)
                            return
                    try:
                        alter_offset = control_to_base_alter(self.sample, self.output, cfg)
                    except Exception as exc:
                        self.runtime.fault_latched = True
                        self.runtime.fault_message = (
                            f"AlterMotion 좌표변환 예외: {type(exc).__name__}: {exc}"
                        )
                        self._stop_locked(0, self.runtime.fault_message, latch=True)
                        return
                    if len(alter_offset) != 6 or not finite(alter_offset):
                        self.runtime.fault_latched = True
                        self.runtime.fault_message = "AlterMotion 병진 NaN/Inf"
                        self._stop_locked(0, self.runtime.fault_message, latch=True)
                        return
                    self.outgoing.append({"type": "alter", "offset": alter_offset})
                elif now - self._manual_motion_started > 2.0:
                    self.runtime.fault_latched = True
                    self.runtime.fault_message = "AlterMotion 활성화 시간 초과"
                    self._stop_locked(0, self.runtime.fault_message, latch=True)
                return
            if self.nominal_task_pose is None:
                self.nominal_task_pose = list(self.sample.tcp_pose)
            try:
                target = compose_corrected_pose(self.nominal_task_pose, self.output, cfg)
            except Exception as exc:
                self.runtime.fault_latched = True
                self.runtime.fault_message = f"보정 목표 좌표변환 예외: {type(exc).__name__}: {exc}"
                self._stop_locked(0, self.runtime.fault_message, latch=True)
                return
            if len(target) != 6 or not finite(target):
                self.runtime.fault_latched = True
                self.runtime.fault_message = "보정 목표 NaN/Inf"
                self._stop_locked(0, self.runtime.fault_message, latch=True)
                return
            for i in range(3):
                low = cfg.workspace_min[i] + cfg.workspace_margin_mm
                high = cfg.workspace_max[i] - cfg.workspace_margin_mm
                if not low <= target[i] <= high:
                    self.runtime.fault_latched = True
                    self.runtime.fault_message = "보정 목표 workspace 위반"
                    self._stop_locked(0, self.runtime.fault_message, latch=True)
                    return
            self.outgoing.append({"type": "balance_move_line", "target": target, "purpose": "balance"})

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "config": copy.deepcopy(self.config),
                "runtime": copy.deepcopy(self.runtime),
                "sample": copy.deepcopy(self.sample),
                "estimate": copy.deepcopy(self.estimate),
                "output": copy.deepcopy(self.output),
                "metrics": copy.deepcopy(self.metrics),
                "events": list(self.events),
                "history": list(self.position_history)[-300:],
                "validation_captures": copy.deepcopy(self.validation.captures),
                "graph_details": copy.deepcopy(self.graph_details),
            }


class DoosanBallBalancerNode(Node):
    """ROS 2 transport adapter for the official Doosan Humble interfaces.

    The primary state path is the controller's selected RT topics.  They are
    absolute ``/rt_topic/*`` Float32MultiArray topics on Humble and have no
    timestamp, so the adapter joins them by monotonic arrival time.  A custom
    ``/<name>/state`` RobotState publisher is accepted only as a legacy
    fallback; the current upstream Humble controller does not publish it.
    """

    RT_KEYS = (
        "actual_joint_position",
        "actual_joint_velocity",
        "actual_tcp_position",
        "actual_tcp_velocity",
        "singularity",
        "robot_state",
        "jacobian_matrix",
        "external_tcp_force",
    )
    ARRAY_WIDTHS = {
        "actual_joint_position": 6,
        "actual_joint_velocity": 6,
        "actual_tcp_position": 6,
        "actual_tcp_velocity": 6,
        "external_tcp_force": 6,
        "singularity": 1,
        "robot_state": 1,
        "jacobian_matrix": 36,
    }
    SERVICE_TYPES = {
        "move_joint": MoveJoint,
        "move_line": MoveLine,
        "move_stop": MoveStop,
        "enable_alter_motion": EnableAlterMotion,
        "alter_motion": AlterMotion,
        "disable_alter_motion": DisableAlterMotion,
    }

    @classmethod
    def _verified_rt_endpoint_fingerprint(
        cls,
        publishers_by_key: Dict[str, Sequence[Any]],
        expected_topic_type: str,
        expected_node_namespace: Optional[str] = None,
    ) -> Tuple[bool, Dict[str, Tuple[str, str, str, Tuple[int, ...]]], str]:
        """Validate one coherent controller endpoint for all absolute RT topics.

        Humble rclpy does not expose rmw publisher_gid to subscription
        callbacks.  Its public graph API does expose TopicEndpointInfo GIDs,
        so bind each transport session to one exactly-one endpoint snapshot and
        invalidate every physical approval when that snapshot changes.
        """
        fingerprint: Dict[str, Tuple[str, str, str, Tuple[int, ...]]] = {}
        identities: set[Tuple[str, str]] = set()
        for key in cls.RT_KEYS:
            endpoints = list(publishers_by_key.get(key, []))
            if len(endpoints) != 1:
                return False, {}, "publisher count != 1"
            endpoint = endpoints[0]
            node_name = str(getattr(endpoint, "node_name", ""))
            node_namespace = str(getattr(endpoint, "node_namespace", ""))
            topic_type = str(getattr(endpoint, "topic_type", ""))
            try:
                endpoint_gid = tuple(int(value) for value in getattr(endpoint, "endpoint_gid", []))
            except (TypeError, ValueError):
                return False, {}, "endpoint GID invalid"
            if not node_name or not endpoint_gid or topic_type != expected_topic_type:
                return False, {}, "endpoint identity/type/GID invalid"
            identities.add((node_name, node_namespace))
            fingerprint[key] = (node_name, node_namespace, topic_type, endpoint_gid)
        if len(identities) != 1:
            return False, {}, "8 RT topics are not from one controller node"
        node_name, node_namespace = next(iter(identities))
        canonical_namespace = "/" + node_namespace.strip("/") if node_namespace.strip("/") else "/"
        if expected_node_namespace is not None:
            canonical_expected = (
                "/" + expected_node_namespace.strip("/")
                if expected_node_namespace.strip("/")
                else "/"
            )
            if canonical_namespace != canonical_expected:
                return False, {}, (
                    f"RT controller namespace {canonical_namespace} != {canonical_expected}"
                )
        return True, fingerprint, f"{canonical_namespace.rstrip('/')}/{node_name}"

    def __init__(self, core: BalancerCore) -> None:
        if not ROS_AVAILABLE:  # pragma: no cover - guarded by main
            raise RuntimeError(ROS_IMPORT_ERROR)
        super().__init__("doosan_ball_balancer_gui")
        self.core = core
        self._namespace = core.config.robot_namespace
        self._requested_namespace: Optional[str] = None
        self._namespace_lock = threading.Lock()
        self._rt_values: Dict[str, Tuple[List[float], float]] = {}
        self._approved_rt_endpoints: Dict[
            str, Tuple[str, str, str, Tuple[int, ...]]
        ] = {}
        self._last_scan_dry_run = bool(core.config.dry_run)
        self._last_legacy_rx = 0.0
        self._last_rt_rx = 0.0
        self._joint_state: Optional[Tuple[List[float], List[float], float]] = None
        # Keep application-owned endpoint indexes separate from rclpy.Node's
        # private ``_subscriptions`` and ``_clients`` lists.  Overwriting
        # either makes create_subscription/create_client corrupt or fail.
        self._namespaced_subscriptions: List[Any] = []
        self._rt_subscriptions: List[Any] = []
        self._service_clients_by_prefix: Dict[str, Dict[str, Any]] = {}
        self._active_prefix = ""
        self._pending: Dict[str, PendingServiceCall] = {}
        self._timed_out_slots: set[str] = set()
        self._pending_lock = threading.RLock()
        self._alter_baseline: Optional[Dict[str, Any]] = None
        self._deferred_baseline: Optional[Dict[str, Any]] = None
        self._deferred_disable: Optional[Dict[str, Any]] = None
        self._deferred_manual: Optional[Dict[str, Any]] = None
        self._latest_balance: Optional[Dict[str, Any]] = None
        self._latest_alter: Optional[Dict[str, Any]] = None
        self._motion_watch_started = 0.0
        self._motion_seen_moving = False
        self._motion_watch_service_key = ""
        self._motion_generation = 0
        self._last_move_stop_attempt = 0.0
        self._last_disable_attempt = 0.0
        self._stop_retry_request_id = -1
        self._stop_retry_attempts = 0
        self._disable_retry_request_id = -1
        self._disable_retry_attempts = 0
        self._shutting_down = False
        self._transport_poisoned = False
        self._transport_poison_lock = threading.Lock()

        distro = os.environ.get("ROS_DISTRO", "humble").lower()
        self._rt_message_type = Float64MultiArray if distro in {"jazzy", "kilted", "rolling"} else Float32MultiArray
        self._create_rt_subscriptions()
        self._create_namespaced_endpoints(self._namespace)
        self._tick_timer = self.create_timer(
            0.01,
            lambda: self._guarded_ros_callback("transport timer", self._transport_tick),
        )
        self._graph_timer = self.create_timer(
            0.50,
            lambda: self._guarded_ros_callback("graph timer", self._scan_graph),
        )
        with self.core.lock:
            self.core.add_event("ROS", f"rclpy node 시작; ROS_DISTRO={distro}, RT type={self._rt_message_type.__name__}")

    @staticmethod
    def _clean_namespace(value: str) -> str:
        return str(value).strip().strip("/") or "dsr01"

    def _core_view(self) -> Tuple[AppConfig, RuntimeState, Optional[RobotSample]]:
        """Cheap transport view; never copy GUI history/event buffers at RT rate."""
        with self.core.lock:
            return (
                copy.deepcopy(self.core.config),
                copy.deepcopy(self.core.runtime),
                copy.deepcopy(self.core.sample),
            )

    def _poison_ros_callback(self, name: str, failure: BaseException) -> None:
        reason = f"ROS {name} callback failure: {type(failure).__name__}: {failure}"
        with self._transport_poison_lock:
            self._transport_poisoned = True
        self.core.latch_executor_failure(reason)

    def _guarded_ros_callback(
        self,
        name: str,
        callback: Callable[..., Any],
        *args: Any,
    ) -> Any:
        try:
            return callback(*args)
        except BaseException as exc:
            # MultiThreadedExecutor can schedule the next ready handler before
            # surfacing a previous worker exception.  Poison command authority
            # here, inside the failing callback, so that next transport tick is
            # safe-only even if the supervisor has not observed the exception.
            self._poison_ros_callback(name, exc)
            raise

    def request_namespace(self, value: str) -> None:
        with self._namespace_lock:
            self._requested_namespace = self._clean_namespace(value)

    def _create_rt_subscriptions(self) -> None:
        for key in self.RT_KEYS:
            callback = lambda msg, selected=key: self._guarded_ros_callback(
                f"RT {selected}", self._rt_callback, selected, msg
            )
            sub = self.create_subscription(
                self._rt_message_type,
                f"/rt_topic/{key}",
                callback,
                qos_profile_sensor_data,
            )
            self._rt_subscriptions.append(sub)

    def _invalidate_rt_join_cache(self) -> None:
        """Require all eight headerless RT components from a new session."""
        self._rt_values.clear()
        self._last_rt_rx = 0.0

    def _create_namespaced_endpoints(self, namespace: str) -> None:
        self._namespace = self._clean_namespace(namespace)
        base = f"/{self._namespace}"
        self._namespaced_subscriptions.extend([
            self.create_subscription(
                RobotState,
                f"{base}/state",
                lambda msg: self._guarded_ros_callback(
                    "legacy state", self._legacy_state_callback, msg
                ),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                JointState,
                f"{base}/joint_states",
                lambda msg: self._guarded_ros_callback(
                    "joint state", self._joint_state_callback, msg
                ),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                RobotDisconnection,
                f"{base}/robot_disconnection",
                lambda msg: self._guarded_ros_callback(
                    "robot disconnection", self._disconnection_callback, msg
                ),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                RobotError,
                f"{base}/error",
                lambda msg: self._guarded_ros_callback(
                    "robot error", self._robot_error_callback, msg
                ),
                10,
            ),
        ])
        prefixes = (f"{base}/motion", f"{base}/dsr_controller2/motion")
        self._service_clients_by_prefix = {
            prefix: {
                key: self.create_client(service_type, f"{prefix}/{key}")
                for key, service_type in self.SERVICE_TYPES.items()
            }
            for prefix in prefixes
        }
        self._active_prefix = ""
        self._invalidate_rt_join_cache()

    def _destroy_namespaced_endpoints(self) -> None:
        for sub in self._namespaced_subscriptions:
            try:
                self.destroy_subscription(sub)
            except Exception:
                pass
        self._namespaced_subscriptions.clear()
        for clients in self._service_clients_by_prefix.values():
            for client in clients.values():
                try:
                    self.destroy_client(client)
                except Exception:
                    pass
        self._service_clients_by_prefix.clear()

    def _apply_requested_namespace(self) -> None:
        with self._namespace_lock:
            requested, self._requested_namespace = self._requested_namespace, None
        if requested is None or requested == self._namespace:
            return
        _cfg, runtime, sample = self._core_view()
        with self._pending_lock:
            pending = bool(self._pending)
        pending = pending or any(
            item is not None
            for item in (
                self._alter_baseline,
                self._deferred_baseline,
                self._deferred_disable,
                self._deferred_manual,
                self._latest_balance,
                self._latest_alter,
            )
        )
        moving = sample is not None and sample.robot_state == 2
        if (
            runtime.auto_balance
            or runtime.baseline_motion_active
            or runtime.manual_motion_active
            or runtime.alter_disable_pending
            or runtime.stop_pending
            or runtime.unresolved_motion_requests > 0
            or moving
            or pending
        ):
            # Keep the request queued; never destroy clients while a service
            # request or physical trajectory may still be active.
            with self._namespace_lock:
                self._requested_namespace = requested
            return
        self._destroy_namespaced_endpoints()
        self._create_namespaced_endpoints(requested)
        with self.core.lock:
            self.core.sample = None
            self.core.runtime.connected = False
            self.core.add_event("ROS", f"namespace 재구성: /{requested}")

    def _joint_state_callback(self, msg: Any) -> None:
        names = list(getattr(msg, "name", []))
        positions = list(getattr(msg, "position", []))
        velocities = list(getattr(msg, "velocity", []))
        ordered_pos, ordered_vel = [float("nan")] * 6, [0.0] * 6
        for index in range(6):
            wanted = f"joint_{index + 1}"
            if wanted not in names:
                continue
            source = names.index(wanted)
            if source < len(positions):
                ordered_pos[index] = math.degrees(float(positions[source]))
            if source < len(velocities):
                ordered_vel[index] = math.degrees(float(velocities[source]))
        if finite(ordered_pos):
            self._joint_state = (ordered_pos, ordered_vel, time.monotonic())
        # JointState.effort is intentionally ignored: dsr_hardware2 does not
        # populate it as an external force estimate.

    @staticmethod
    def _legacy_rotation(msg: Any, pose: Sequence[float]) -> List[List[float]]:
        rows = list(getattr(msg, "rotation_matrix", []))
        try:
            matrix = [[float(value) for value in list(row.data)[:3]] for row in rows[:3]]
            if len(matrix) == 3 and all(len(row) == 3 for row in matrix) and finite(sum(matrix, [])):
                return matrix
        except Exception:
            pass
        return zyz_matrix(*pose[3:6])

    def _legacy_state_callback(self, msg: Any) -> None:
        now = time.monotonic()
        # Do not interleave the custom legacy frame convention with primary RT
        # samples.  Resume this fallback only after the joined RT stream is stale.
        cfg, runtime, _sample = self._core_view()
        if cfg.dry_run:
            return
        if now - self._last_rt_rx <= cfg.comm_timeout_s:
            return
        if self._last_rt_rx > 0.0 and runtime.connected_requested:
            self.core.handle_transport_loss("primary RT selected-topic stream timeout; legacy is monitor-only")
            self._invalidate_rt_join_cache()
        pose = [float(value) for value in list(getattr(msg, "current_posx", []))[:6]]
        joints = [float(value) for value in list(getattr(msg, "current_posj", []))[:6]]
        joint_vel = [float(value) for value in list(getattr(msg, "current_velj", []))[:6]]
        tcp_vel = [float(value) for value in list(getattr(msg, "current_velx", []))[:6]]
        wrench = [float(value) for value in list(getattr(msg, "actual_ett", []))[:6]]
        if not all(len(values) == 6 and finite(values) for values in (pose, joints, joint_vel, tcp_vel, wrench)):
            if runtime.connected_requested:
                self.core.trip_fault("legacy RobotState 크기/NaN 오류")
            return
        sample = RobotSample(
            timestamp=now,
            joint_deg=joints,
            joint_vel_deg_s=joint_vel,
            tcp_pose=pose,
            tcp_vel=tcp_vel,
            wrench=wrench,
            rotation_base_tcp=self._legacy_rotation(msg, pose),
            robot_state=int(getattr(msg, "robot_state", -1)),
            singularity=None,
            source="legacy RobotState (force BASE, moment TOOL)",
            disconnected=bool(getattr(msg, "disconnected", False)),
            robot_state_timestamp=now,
            tcp_velocity_timestamp=now,
            joint_velocity_timestamp=now,
        )
        self._last_legacy_rx = now
        self.core.ingest_sample(sample)

    def _rt_callback(self, key: str, msg: Any) -> None:
        cfg, runtime, _sample = self._core_view()
        if cfg.dry_run:
            return
        data = [float(value) for value in list(getattr(msg, "data", []))]
        if len(data) != self.ARRAY_WIDTHS[key] or not finite(data):
            if runtime.connected_requested:
                self.core.trip_fault(f"RT {key} 크기/NaN 오류")
            return
        now = time.monotonic()
        self._rt_values[key] = (data, now)
        if key != "external_tcp_force":
            return
        if any(required not in self._rt_values for required in self.RT_KEYS):
            return
        stamps = [self._rt_values[required][1] for required in self.RT_KEYS]
        if max(stamps) - min(stamps) > cfg.rt_sync_slop_s:
            return
        if min(stamps) <= self._last_rt_rx:
            # Every component must be newer than the previous joined frame;
            # never reuse one headerless array across multiple wrench samples.
            return
        values = {required: self._rt_values[required][0] for required in self.RT_KEYS}
        pose = list(values["actual_tcp_position"])
        sample = RobotSample(
            timestamp=now,
            joint_deg=list(values["actual_joint_position"]),
            joint_vel_deg_s=list(values["actual_joint_velocity"]),
            tcp_pose=pose,
            tcp_vel=list(values["actual_tcp_velocity"]),
            wrench=list(values["external_tcp_force"]),
            rotation_base_tcp=zyz_matrix(*pose[3:6]),
            robot_state=int(round(values["robot_state"][0])),
            singularity=float(values["singularity"][0]),
            source="RT selected topics (BASE wrench)",
            jacobian_ratio=jacobian_singular_ratio(values["jacobian_matrix"]),
            robot_state_timestamp=self._rt_values["robot_state"][1],
            tcp_velocity_timestamp=self._rt_values["actual_tcp_velocity"][1],
            joint_velocity_timestamp=self._rt_values["actual_joint_velocity"][1],
            trusted_rt=True,
        )
        self._last_rt_rx = now
        self.core.ingest_sample(sample)

    def _disconnection_callback(self, _msg: Any) -> None:
        cfg, runtime, _sample = self._core_view()
        if cfg.dry_run or not runtime.connected_requested:
            with self.core.lock:
                self.core.add_event("ROS", "dry-run에서 robot_disconnection 이벤트 무시")
            return
        self.core.handle_transport_loss("/robot_disconnection 이벤트 수신")
        self._invalidate_rt_join_cache()

    def _robot_error_callback(self, msg: Any) -> None:
        level = int(getattr(msg, "level", 0))
        code = int(getattr(msg, "code", 0))
        details = " ".join(
            str(getattr(msg, name, "")) for name in ("msg1", "msg2", "msg3") if getattr(msg, name, "")
        )
        text_value = f"Doosan error level={level}, code={code}: {details}".strip()
        cfg, runtime, _sample = self._core_view()
        if level >= 3 and not cfg.dry_run and runtime.connected_requested:
            self.core.trip_fault(text_value)
        else:
            with self.core.lock:
                self.core.add_event("ROBOT", text_value)

    def _scan_graph(self) -> None:
        now = time.monotonic()
        cfg, _runtime, _sample = self._core_view()
        if bool(cfg.dry_run) != self._last_scan_dry_run:
            self._approved_rt_endpoints = {}
            self._last_scan_dry_run = bool(cfg.dry_run)
        legacy_fresh = now - self._last_legacy_rx <= cfg.comm_timeout_s
        rt_fresh = (
            now - self._last_rt_rx <= cfg.comm_timeout_s
            and all(key in self._rt_values and now - self._rt_values[key][1] <= cfg.comm_timeout_s for key in self.RT_KEYS)
        )
        selected_prefix = ""
        for prefix, clients in self._service_clients_by_prefix.items():
            if all(client.service_is_ready() for client in clients.values()):
                selected_prefix = prefix
                break
        self._active_prefix = selected_prefix
        try:
            topic_names = [name for name, _types in self.get_topic_names_and_types()]
            service_names = [name for name, _types in self.get_service_names_and_types()]
        except Exception:
            topic_names, service_names = [], []
        graph_text = " ".join(topic_names + service_names).lower()
        gripper_discovered = any(token in graph_text for token in ("rg2", "onrobot", "gripper"))
        try:
            publishers_by_key = {
                key: list(self.get_publishers_info_by_topic(f"/rt_topic/{key}"))
                for key in self.RT_KEYS
            }
        except Exception:
            publishers_by_key = {key: [] for key in self.RT_KEYS}
        publisher_counts = {key: len(value) for key, value in publishers_by_key.items()}
        expected_topic_type = f"std_msgs/msg/{self._rt_message_type.__name__}"
        rt_publishers_unique, endpoint_fingerprint, controller_identity = (
            self._verified_rt_endpoint_fingerprint(
                publishers_by_key,
                expected_topic_type,
                f"/{self._namespace}",
            )
        )
        endpoint_session_changed = bool(self._approved_rt_endpoints) and (
            not rt_publishers_unique or endpoint_fingerprint != self._approved_rt_endpoints
        )
        self._approved_rt_endpoints = endpoint_fingerprint if rt_publishers_unique else {}
        if endpoint_session_changed and not cfg.dry_run:
            self.core.handle_transport_loss(
                "absolute RT publisher endpoint/GID set changed; controller session cannot be proven"
            )
            self._invalidate_rt_join_cache()
        publisher_summary = ", ".join(f"{key}={count}" for key, count in publisher_counts.items())
        details = {
            "RT selected topics": (
                "READY" if rt_fresh and rt_publishers_unique
                else "blocked: missing/stale or publisher count != 1"
            ),
            "RT publisher counts": publisher_summary,
            "RT controller endpoint": (
                controller_identity if rt_publishers_unique else controller_identity or "unverified"
            ),
            "legacy state fallback": (
                "monitor only; READY" if legacy_fresh else "not present (upstream Humble에서 정상)"
            ),
            "joint_states": "seen" if f"/{self._namespace}/joint_states" in topic_names else "missing",
            "motion services": selected_prefix or "missing",
            "RG2 graph": "name discovered" if gripper_discovered else "official upstream interface 없음; 운영자 확인 필수",
        }
        self.core.update_transport(
            topics_ready=rt_fresh and rt_publishers_unique,
            rt_publishers_unique=rt_publishers_unique,
            services_ready=bool(selected_prefix),
            gripper_discovered=gripper_discovered,
            service_prefix=selected_prefix or "미발견",
            details=details,
        )
        # Settlement is intentionally evaluated only immediately after this
        # publisher-count scan.  Calling it from the 10 ms transport timer
        # would allow two interleaved absolute-RT frames to consume a stale
        # uniqueness result before the next graph epoch.
        self.core.settle_stop_if_standby()

    def _client(self, key: str) -> Optional[Any]:
        if self._active_prefix and self._active_prefix in self._service_clients_by_prefix:
            client = self._service_clients_by_prefix[self._active_prefix].get(key)
            if client is not None and client.service_is_ready():
                return client
        for clients in self._service_clients_by_prefix.values():
            client = clients.get(key)
            if client is not None and client.service_is_ready():
                return client
        return None

    def _record_transport_failure(self, reason: str, request_stop: bool = True) -> None:
        if request_stop:
            self.core.trip_fault(reason)
            return
        with self.core.lock:
            self.core.runtime.fault_latched = True
            self.core.runtime.fault_message = reason
            self.core.add_event("ERROR", reason)

    @staticmethod
    def _restart_sensitive_service(key: str) -> bool:
        return key in {
            "move_joint",
            "move_line",
            "move_stop",
            "enable_alter_motion",
            "alter_motion",
            "disable_alter_motion",
        }

    def _guard_pre_stop_requests(self) -> None:
        """Block restart until every pre-stop motion future is resolved."""
        newly_guarded = 0
        with self._pending_lock:
            for call in self._pending.values():
                if (
                    self._restart_sensitive_service(call.key)
                    and call.generation < self._motion_generation
                    and not call.restart_guarded
                ):
                    call.restart_guarded = True
                    newly_guarded += 1
            if newly_guarded:
                self.core.mark_motion_request_timed_out(newly_guarded)

    def _send_service(
        self,
        key: str,
        request: Any,
        tag: str,
        on_success: Optional[Callable[[], None]] = None,
        failure_requests_stop: bool = True,
        serialize: bool = True,
    ) -> bool:
        slot = key if serialize else f"{key}:{time.monotonic_ns()}"
        generation = self._motion_generation
        with self._pending_lock:
            if serialize and key in self._pending:
                return False
            client = self._client(key)
            if client is None:
                self._record_transport_failure(f"서비스 준비 안 됨: {key}", request_stop=failure_requests_stop)
                return False
            try:
                future = client.call_async(request)
            except Exception as exc:
                self._record_transport_failure(f"{key} 호출 실패: {exc}", request_stop=failure_requests_stop)
                return False
            self._pending[slot] = PendingServiceCall(
                future=future,
                started=time.monotonic(),
                tag=tag,
                key=key,
                generation=generation,
                failure_requests_stop=failure_requests_stop,
            )

        def completed(done: Any) -> None:
            accepted = False
            timed_out = False
            with self._pending_lock:
                current = self._pending.get(slot)
                if current is not None and current.future is done:
                    self._pending.pop(slot, None)
                    timed_out = slot in self._timed_out_slots
                    self._timed_out_slots.discard(slot)
                    accepted = True
            if not accepted:
                return
            motion_capable = key in {"move_joint", "move_line", "enable_alter_motion", "alter_motion"}
            try:
                try:
                    response = done.result()
                    success = bool(getattr(response, "success", False))
                except Exception as exc:  # pragma: no cover - requires ROS failure
                    if motion_capable and (
                        timed_out
                        or generation != self._motion_generation
                        or (current is not None and current.restart_guarded)
                    ):
                        # The client transport cannot prove whether the
                        # controller accepted this old command before the
                        # response failed.  Establish a new Stop/Disable
                        # generation while the unresolved barrier is held.
                        self.core.compensating_stop(f"timeout/stop 후 {tag} 응답 불명: {exc}")
                        return
                    if timed_out:
                        with self.core.lock:
                            self.core.add_event("ROS", f"timeout 후 {tag} 응답 예외: {exc}")
                        return
                    self._record_transport_failure(
                        f"{tag} 응답 예외: {exc}", request_stop=failure_requests_stop
                    )
                    return
                if not success:
                    if (
                        timed_out
                        or generation != self._motion_generation
                        or (current is not None and current.restart_guarded)
                    ):
                        with self.core.lock:
                            self.core.add_event(
                                "ROS", f"timeout/stop 후 {tag} success=false 거부 확인"
                            )
                        return
                    self._record_transport_failure(
                        f"{tag} 응답 success=false", request_stop=failure_requests_stop
                    )
                    return
                if motion_capable and (timed_out or generation != self._motion_generation):
                    # A successful motion response received after timeout/stop
                    # may have restarted physical motion.  Issue a newly
                    # tokenized compensating stop; never run its callback.
                    self.core.compensating_stop(f"timeout/stop 후 늦은 {tag} 성공 응답")
                    return
                if on_success is not None:
                    try:
                        on_success()
                    except BaseException as exc:
                        self._poison_ros_callback(f"{tag} completion", exc)
                        raise
            finally:
                if current is not None and current.restart_guarded:
                    self.core.resolve_timed_out_motion_request()

        future.add_done_callback(completed)
        return True

    @staticmethod
    def _fill_move_line(
        request: Any,
        target: Sequence[float],
        cfg: AppConfig,
        *,
        override: bool = False,
        with_alter: bool = False,
    ) -> None:
        request.pos = [float(value) for value in target]
        linear_vel = min(cfg.motion_linear_vel_mm_s, cfg.max_tcp_linear_speed_mm_s)
        angular_vel = min(cfg.motion_angular_vel_deg_s, cfg.max_tcp_angular_speed_deg_s)
        linear_acc = min(cfg.motion_linear_acc_mm_s2, cfg.max_tcp_linear_acc_mm_s2)
        angular_acc = min(cfg.motion_angular_acc_deg_s2, cfg.max_tcp_angular_acc_deg_s2)
        if with_alter:
            linear_vel = min(
                linear_vel,
                cfg.max_tcp_linear_speed_mm_s - cfg.max_translation_speed_mm_s,
            )
            angular_vel = min(
                angular_vel,
                cfg.max_tcp_angular_speed_deg_s - cfg.max_tilt_rate_deg_s,
            )
            linear_acc = min(
                linear_acc,
                cfg.max_tcp_linear_acc_mm_s2 - cfg.max_translation_acc_mm_s2,
            )
            angular_acc = min(
                angular_acc,
                cfg.max_tcp_angular_acc_deg_s2 - cfg.max_tilt_acc_deg_s2,
            )
        request.vel = [float(linear_vel), float(angular_vel)]
        request.acc = [float(linear_acc), float(angular_acc)]
        request.time = 0.0
        request.radius = 0.0
        request.ref = 0  # DR_BASE
        request.mode = 0  # absolute
        # DR_MV_MOD is required for ordinary one-shot targets.  Repeated
        # feedback targets must use DR_MV_RA_OVERRIDE so stale asynchronous
        # MoveL paths do not remain queued behind the newest correction.
        request.blend_type = 1 if override else 0
        request.sync_type = 1  # async; sync service can block until motion ends

    @staticmethod
    def _fill_move_joint(
        request: Any,
        target: Sequence[float],
        cfg: AppConfig,
        *,
        override: bool = False,
    ) -> None:
        request.pos = [float(value) for value in target]
        request.vel = float(cfg.motion_joint_vel_deg_s)
        request.acc = float(cfg.motion_joint_acc_deg_s2)
        request.time = 0.0
        request.radius = 0.0
        request.mode = 0
        request.blend_type = 1 if override else 0
        request.sync_type = 1

    def _send_move_line(self, command: Dict[str, Any], tag: str) -> bool:
        request = MoveLine.Request()
        cfg, _runtime, _sample = self._core_view()
        self._fill_move_line(
            request,
            command["target"],
            cfg,
            override=command.get("type") in {"balance_move_line", "move_line_alter"},
            with_alter=command.get("type") == "move_line_alter",
        )
        return self._send_service("move_line", request, tag)

    def _send_move_joint(self, command: Dict[str, Any], tag: str) -> bool:
        request = MoveJoint.Request()
        cfg, _runtime, _sample = self._core_view()
        self._fill_move_joint(
            request,
            command["target"],
            cfg,
            override=command.get("type") == "move_joint_alter",
        )
        return self._send_service("move_joint", request, tag)

    def _send_stop(self, command: Dict[str, Any]) -> bool:
        request = MoveStop.Request()
        request.stop_mode = int(command.get("mode", 0))
        stop_request_id = int(command.get("stop_request_id", -1))
        if stop_request_id != self._stop_retry_request_id:
            self._stop_retry_request_id = stop_request_id
            self._stop_retry_attempts = 0
        self._stop_retry_attempts += 1
        self._last_move_stop_attempt = time.monotonic()
        return self._send_service(
            "move_stop",
            request,
            f"MoveStop mode={request.stop_mode}",
            on_success=lambda request_id=stop_request_id: self.core.mark_stop_acknowledged(request_id),
            failure_requests_stop=False,
            serialize=False,
        )

    def _send_disable_alter(
        self,
        command: Optional[Dict[str, Any]] = None,
        *,
        failure_requests_stop: bool = True,
        serialize: bool = True,
    ) -> bool:
        self._latest_alter = None
        self._alter_baseline = None
        self._deferred_baseline = None
        self._deferred_disable = None
        disable_request_id = int((command or {}).get("disable_request_id", -1))
        if disable_request_id != self._disable_retry_request_id:
            self._disable_retry_request_id = disable_request_id
            self._disable_retry_attempts = 0
        self._disable_retry_attempts += 1
        self._last_disable_attempt = time.monotonic()
        request = DisableAlterMotion.Request()
        return self._send_service(
            "disable_alter_motion",
            request,
            "DisableAlterMotion",
            on_success=lambda request_id=disable_request_id: self.core.mark_alter_disabled(request_id),
            failure_requests_stop=failure_requests_stop,
            serialize=serialize,
        )

    def _request_ordered_disable(self, command: Dict[str, Any]) -> None:
        """Drain accepted Alter calls before a normal DisableAlterMotion.

        A stop path uses generation guards and may disable immediately.  A
        normal baseline completion instead serializes the endpoints so an old
        Alter response can never arrive after Disable and a resumed MoveL.
        """
        self._latest_alter = None
        self._alter_baseline = None
        self._deferred_baseline = None
        self._deferred_disable = dict(command)
        self._try_deferred_disable()

    def _try_deferred_disable(self) -> None:
        command = self._deferred_disable
        if command is None:
            return
        with self._pending_lock:
            alter_pending = any(call.key == "alter_motion" for call in self._pending.values())
        if alter_pending:
            return
        self._deferred_disable = None
        self._send_disable_alter(command)

    def _start_alter_baseline(self, command: Dict[str, Any]) -> None:
        if self._alter_baseline is not None or self._deferred_baseline is not None:
            self.core.trip_fault("동시 기준궤적 요청 차단")
            return
        cfg, _runtime, _sample = self._core_view()
        request = EnableAlterMotion.Request()
        request.n = max(1, int(round(10.0 / cfg.control_hz)))
        request.mode = 0  # DR_DPOS, bounded accumulated correction
        request.ref = 0  # DR_BASE
        request.limit_dpos = [float(cfg.max_translation_mm), float(cfg.max_tilt_deg)]
        request.limit_dpos_per = [
            float(cfg.max_translation_speed_mm_s / cfg.control_hz),
            float(cfg.max_tilt_rate_deg_s / cfg.control_hz),
        ]
        self._alter_baseline = dict(command)
        self._latest_balance = None

        def enabled() -> None:
            if not self.core.mark_alter_enabled(True):
                self._alter_baseline = None
                self.core.compensating_stop("정지 중 늦은 EnableAlterMotion success")
                return
            self._deferred_baseline = self._alter_baseline
            self._alter_baseline = None

        if not self._send_service("enable_alter_motion", request, "EnableAlterMotion", on_success=enabled):
            self._alter_baseline = None

    def _try_deferred_baseline(self) -> None:
        command = self._deferred_baseline
        if command is None:
            return
        if command["type"] == "move_line_alter":
            sent = self._send_move_line(command, "MoveL baseline + AlterMotion")
        else:
            sent = self._send_move_joint(command, "MoveJ baseline + AlterMotion (experimental)")
        if sent:
            self._deferred_baseline = None
            self._mark_motion_dispatched("move_line" if command["type"] == "move_line_alter" else "move_joint")

    def _send_latest_alter(self) -> None:
        command = self._latest_alter
        if (
            command is None
            or self._alter_baseline is not None
            or self._deferred_baseline is not None
            or self._deferred_disable is not None
        ):
            return
        request = AlterMotion.Request()
        request.pos = [float(value) for value in command["offset"]]
        if self._send_service("alter_motion", request, "AlterMotion"):
            self._latest_alter = None

    def _send_latest_balance(self) -> None:
        command = self._latest_balance
        if command is None:
            return
        if self._send_move_line(command, "10 Hz balance MoveL"):
            self._latest_balance = None

    def _service_pending(self, key: str) -> bool:
        with self._pending_lock:
            return key in self._pending

    def _service_inflight(self, key: str) -> bool:
        with self._pending_lock:
            return any(
                call.key == key and slot not in self._timed_out_slots
                for slot, call in self._pending.items()
            )

    def _service_outstanding_count(self, key: str) -> int:
        with self._pending_lock:
            return sum(1 for call in self._pending.values() if call.key == key)

    @staticmethod
    def _retry_interval(attempts: int) -> float:
        return min(5.0, 0.50 * (2.0 ** min(max(0, int(attempts) - 1), 4)))

    def _retry_pending_stop_services(self) -> None:
        cfg, runtime, _sample = self._core_view()
        if not runtime.stop_pending:
            return
        now = time.monotonic()
        with self._pending_lock:
            quarantined_motion_keys = {
                call.key
                for call in self._pending.values()
                if call.restart_guarded
                and call.key in {"move_joint", "move_line", "enable_alter_motion", "alter_motion"}
            }
        # A pre-stop motion service can be accepted by the controller after an
        # earlier MoveStop/Disable response because distinct ROS services do
        # not provide a cross-service ordering guarantee.  Keep placing Stop
        # after any such unresolved request; Enable/Alter also needs repeated
        # Disable until its future is conclusively resolved.
        motion_quarantine = bool(quarantined_motion_keys)
        alter_quarantine = bool(
            quarantined_motion_keys.intersection({"enable_alter_motion", "alter_motion"})
        )
        if runtime.stop_request_id != self._stop_retry_request_id:
            self._stop_retry_request_id = runtime.stop_request_id
            self._stop_retry_attempts = 0
        if runtime.alter_disable_request_id != self._disable_retry_request_id:
            self._disable_retry_request_id = runtime.alter_disable_request_id
            self._disable_retry_attempts = 0
        if now - runtime.stop_requested_at >= max(2.0, 2.0 * cfg.service_timeout_s):
            missing = []
            if not runtime.stop_acknowledged:
                missing.append("MoveStop")
            if runtime.alter_disable_pending:
                missing.append("DisableAlterMotion")
            if runtime.unresolved_motion_requests:
                missing.append(f"late motion future {runtime.unresolved_motion_requests}건")
            if not missing:
                missing.append("신뢰 RT 정지 상태(2 frame)")
            self.core.require_physical_estop(
                "/".join(missing) + " 정지 응답을 확인할 수 없음"
            )
        if (
            (not runtime.stop_acknowledged or motion_quarantine)
            and not self._service_inflight("move_stop")
            and self._service_outstanding_count("move_stop") < 3
            and now - self._last_move_stop_attempt
            >= (0.50 if motion_quarantine else self._retry_interval(self._stop_retry_attempts))
        ):
            self._send_stop({
                "mode": runtime.stop_mode,
                "stop_request_id": runtime.stop_request_id,
                "reason": "pending stop retry",
            })
        if (
            (runtime.alter_disable_pending or alter_quarantine)
            and not self._service_inflight("disable_alter_motion")
            and self._service_outstanding_count("disable_alter_motion") < 3
            and now - self._last_disable_attempt
            >= (0.50 if alter_quarantine else self._retry_interval(self._disable_retry_attempts))
        ):
            self._send_disable_alter(
                {"disable_request_id": runtime.alter_disable_request_id},
                failure_requests_stop=False,
                serialize=False,
            )

    def _mark_motion_dispatched(self, service_key: str) -> None:
        self._motion_watch_started = time.monotonic()
        self._motion_seen_moving = False
        self._motion_watch_service_key = service_key

    def _try_deferred_manual(self) -> None:
        command = self._deferred_manual
        if command is None:
            return
        if command.get("type") == "move_line":
            sent = self._send_move_line(command, "manual MoveL")
        else:
            sent = self._send_move_joint(command, "manual MoveJ")
        if sent:
            self._deferred_manual = None
            self._mark_motion_dispatched("move_line" if command.get("type") == "move_line" else "move_joint")

    def _handle_commands(self) -> None:
        commands = self.core.drain_commands()
        cfg, _runtime, _sample = self._core_view()
        if cfg.dry_run:
            # Dry-run must never affect a live controller.  The sole exception
            # is a compensating stop for a late pre-stop service success; the
            # ordinary real→dry transition remains real until fully settled.
            stop_commands = [
                command for command in commands
                if command.get("type") == "stop" and command.get("allow_in_dry", False)
            ]
            if stop_commands:
                self._motion_generation += 1
                self._guard_pre_stop_requests()
                self._motion_watch_started = 0.0
                self._motion_seen_moving = False
                self._motion_watch_service_key = ""
                self._send_stop(stop_commands[-1])
                if any(
                    command.get("type") == "disable_alter" and command.get("allow_in_dry", False)
                    for command in commands
                ):
                    disable_commands = [
                        command for command in commands
                        if command.get("type") == "disable_alter" and command.get("allow_in_dry", False)
                    ]
                    self._send_disable_alter(
                        disable_commands[-1] if disable_commands else None,
                        failure_requests_stop=False,
                        serialize=False,
                    )
            return
        stop_commands = [command for command in commands if command.get("type") == "stop"]
        if stop_commands:
            self._motion_generation += 1
            self._guard_pre_stop_requests()
            self._motion_watch_started = 0.0
            self._motion_seen_moving = False
            self._motion_watch_service_key = ""
            self._latest_balance = None
            self._latest_alter = None
            self._deferred_baseline = None
            self._deferred_manual = None
            self._send_stop(stop_commands[-1])
            disable_commands = [command for command in commands if command.get("type") == "disable_alter"]
            self._send_disable_alter(
                disable_commands[-1] if disable_commands else None,
                failure_requests_stop=False,
                serialize=False,
            )
            return
        disable_commands = [command for command in commands if command.get("type") == "disable_alter"]
        if disable_commands:
            self._request_ordered_disable(disable_commands[-1])
        baseline = [
            command for command in commands if command.get("type") in {"move_line_alter", "move_joint_alter"}
        ]
        if baseline:
            self._start_alter_baseline(baseline[-1])
        for command in commands:
            _current_cfg, current_runtime, _current_sample = self._core_view()
            if (
                current_runtime.stop_pending
                or current_runtime.fault_latched
                or current_runtime.software_stop_latched
            ):
                break
            kind = command.get("type")
            if kind == "move_line":
                if self._send_move_line(command, "manual MoveL"):
                    self._mark_motion_dispatched("move_line")
                elif self._service_pending("move_line"):
                    self._deferred_manual = command
            elif kind == "move_joint":
                if self._send_move_joint(command, "manual MoveJ"):
                    self._mark_motion_dispatched("move_joint")
                elif self._service_pending("move_joint"):
                    self._deferred_manual = command
            elif kind == "balance_move_line":
                self._latest_balance = command
            elif kind == "alter":
                self._latest_alter = command
        _current_cfg, current_runtime, _current_sample = self._core_view()
        if not (
            current_runtime.stop_pending
            or current_runtime.fault_latched
            or current_runtime.software_stop_latched
        ):
            self._try_deferred_disable()
            self._try_deferred_baseline()
            self._try_deferred_manual()
            self._send_latest_alter()
            self._send_latest_balance()

    def _check_pending_timeouts(self) -> None:
        now = time.monotonic()
        cfg, _runtime, _sample = self._core_view()
        timeout = cfg.service_timeout_s
        expired: List[PendingServiceCall] = []
        with self._pending_lock:
            for slot, call in list(self._pending.items()):
                if now - call.started > timeout and slot not in self._timed_out_slots:
                    self._timed_out_slots.add(slot)
                    if self._restart_sensitive_service(call.key) and not call.restart_guarded:
                        call.restart_guarded = True
                        self.core.mark_motion_request_timed_out()
                    expired.append(call)
        for call in expired:
            self._record_transport_failure(
                f"{call.tag} 서비스 응답 {timeout:.2f}s timeout",
                request_stop=call.failure_requests_stop,
            )

    def _watch_commanded_motion(self) -> None:
        cfg, runtime, sample = self._core_view()
        active = runtime.baseline_motion_active or runtime.manual_motion_active
        if not active or self._motion_watch_started <= 0.0 or sample is None:
            return
        if sample.robot_state == 2:
            self._motion_seen_moving = True
        elapsed = time.monotonic() - self._motion_watch_started
        if sample.robot_state == 1 and self._motion_seen_moving:
            if runtime.baseline_motion_active:
                self.core.manual_joint_complete()
            else:
                self.core.manual_motion_complete()
            self._motion_watch_started = 0.0
            self._motion_seen_moving = False
            self._motion_watch_service_key = ""
        elif (
            not self._motion_seen_moving
            and elapsed > cfg.motion_start_timeout_s
            and not self._service_pending(self._motion_watch_service_key)
        ):
            self._motion_watch_started = 0.0
            self._motion_watch_service_key = ""
            self.core.trip_fault(
                f"명령 접수 후 {cfg.motion_start_timeout_s:.1f}s 내 MOVING 상태 미관측"
            )
        elif elapsed > 120.0:
            self._motion_watch_started = 0.0
            self._motion_watch_service_key = ""
            self.core.trip_fault("명령 궤적 120s 시간 한도 초과")

    def _transport_tick(self) -> None:
        if self._shutting_down:
            return
        if self._transport_poisoned:
            # Permanent executor interlock blocks every new motion source.  The
            # remaining path is deliberately limited to dispatching/retrying
            # Stop+Disable and resolving their futures while graph/RT callbacks
            # continue to provide shutdown evidence.
            self._handle_commands()
            self._check_pending_timeouts()
            self._handle_commands()
            self._retry_pending_stop_services()
            self._handle_commands()
            return
        cfg, runtime, _sample = self._core_view()
        if (
            not cfg.dry_run
            and runtime.connected_requested
            and self._last_rt_rx > 0.0
            and time.monotonic() - self._last_rt_rx > cfg.comm_timeout_s
        ):
            self.core.handle_transport_loss("primary RT selected-topic stream timeout")
            self._invalidate_rt_join_cache()
        self.core.tick()
        self._handle_commands()
        _cfg, runtime, _sample = self._core_view()
        if not (runtime.stop_pending or runtime.fault_latched or runtime.software_stop_latched):
            self._try_deferred_disable()
            self._try_deferred_baseline()
            self._try_deferred_manual()
            self._send_latest_alter()
            self._send_latest_balance()
        self._check_pending_timeouts()
        # A timeout can enqueue a new fail-safe stop token.  Dispatch its
        # initial MoveStop/Disable pair before the retry scheduler observes the
        # token, otherwise a "retry" can overtake the initial generation.
        self._handle_commands()
        self._retry_pending_stop_services()
        self._watch_commanded_motion()
        # Service failures and the motion watcher can enqueue a fail-safe stop
        # after the first drain.  Flush it in this same 10 ms transport tick.
        self._handle_commands()
        # Rebind only after queued stop/motion commands have been dispatched
        # and their pending state has been evaluated against the old namespace.
        self._apply_requested_namespace()

    def request_shutdown_stop(self) -> None:
        self.core.software_stop("GUI 종료 - 소프트웨어 모션 정지")

    def finish_shutdown(self) -> None:
        self._shutting_down = True
        self.core.stop_logging()


class ApplicationBackend:
    """Own the background executor or the non-ROS dry-run ticker."""

    def __init__(self, core: BalancerCore, ros_args: Optional[List[str]] = None) -> None:
        self.core = core
        self.node: Optional[DoosanBallBalancerNode] = None
        self.executor: Optional[Any] = None
        self.thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._ros_failure_lock = threading.Lock()
        self._ros_failure_reason = ""
        self._ros_spin_heartbeat = time.monotonic()
        self.supports_ros = ROS_AVAILABLE
        if ROS_AVAILABLE:
            rclpy.init(
                args=ros_args,
                signal_handler_options=rclpy.SignalHandlerOptions.NO,
            )
            self.node = DoosanBallBalancerNode(core)
            self.executor = MultiThreadedExecutor(num_threads=3)
            self.executor.add_node(self.node)
            self.thread = threading.Thread(
                target=self._ros_spin_supervised,
                name="rclpy-executor",
                daemon=True,
            )
        else:
            self.thread = threading.Thread(target=self._dry_loop, name="dry-run-loop", daemon=True)
        self.thread.start()

    def _dry_loop(self) -> None:
        while not self._stop_event.wait(0.01):
            self.core.tick()

    def _latch_ros_executor_failure(self, failure: BaseException) -> None:
        reason = f"ROS executor callback failure: {type(failure).__name__}: {failure}"
        with self._ros_failure_lock:
            if self._ros_failure_reason:
                return
            self._ros_failure_reason = reason
        # Keep the monitor process alive, but never claim software safety after
        # an uncaught callback failure.  Tokenize a fresh Stop/Disable pair and
        # dispatch it directly from the supervised ROS thread when possible.
        try:
            _newly_latched, hardware_stop_required = self.core.latch_executor_failure(reason)
        except BaseException as core_exc:
            print(f"CRITICAL: {reason}; fail-safe state update failed: {core_exc}", file=sys.stderr)
            hardware_stop_required = True
        node = self.node
        if node is not None and hardware_stop_required:
            try:
                node._handle_commands()
            except BaseException as dispatch_exc:
                with self.core.lock:
                    self.core.add_event(
                        "CRITICAL",
                        f"executor failure Stop dispatch also failed: {type(dispatch_exc).__name__}: {dispatch_exc}",
                    )

    def _ros_spin_supervised(self) -> None:
        """Continue ROS monitoring after callback exceptions; never die silently."""
        try:
            while not self._stop_event.is_set():
                if not self._ros_context_is_ok():
                    raise RuntimeError("rclpy context stopped before staged robot shutdown")
                executor = self.executor
                if executor is None:
                    raise RuntimeError("ROS executor disappeared")
                try:
                    self._ros_spin_heartbeat = time.monotonic()
                    executor.spin_once(timeout_sec=0.10)
                    self._ros_spin_heartbeat = time.monotonic()
                except BaseException as exc:
                    if self._stop_event.is_set():
                        return
                    self._latch_ros_executor_failure(exc)
                    # Continue taking callbacks so Stop responses and RT state
                    # remain observable after the first fault.
        except BaseException as exc:
            if not self._stop_event.is_set():
                self._latch_ros_executor_failure(exc)

    def _ros_context_is_ok(self) -> bool:
        return bool(rclpy is not None and rclpy.ok())

    def check_health(self) -> None:
        """GUI-side independent liveness check for the supervised ROS thread."""
        thread = self.thread
        if (
            self.supports_ros
            and not self._stop_event.is_set()
            and thread is not None
            and (
                not thread.is_alive()
                or time.monotonic() - self._ros_spin_heartbeat > 1.0
            )
        ):
            state = "terminated" if not thread.is_alive() else "heartbeat stalled >1.0s"
            self._latch_ros_executor_failure(RuntimeError(f"ROS executor thread {state}"))

    def request_namespace(self, value: str) -> None:
        if self.node is not None:
            self.node.request_namespace(value)

    def request_shutdown_stop(self) -> None:
        if self.node is not None:
            self.node.request_shutdown_stop()
        else:
            self.core.software_stop("GUI 종료")

    def shutdown_stop_confirmed(self) -> bool:
        runtime = self.core.snapshot()["runtime"]
        return (
            not runtime.stop_pending
            and not runtime.alter_disable_pending
            and runtime.unresolved_motion_requests == 0
            and not runtime.auto_balance
            and not runtime.baseline_motion_active
            and not runtime.manual_motion_active
            and not runtime.handoff_pending
            and (
                not runtime.physical_estop_required
                or runtime.physical_estop_verified
            )
        )

    def finalize_shutdown(self) -> None:
        if self._stop_event.is_set():
            return
        self._stop_event.set()
        if self.node is not None:
            self.node.finish_shutdown()
            if self.executor is not None:
                self.executor.shutdown(timeout_sec=1.0)
                self.executor.remove_node(self.node)
            self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        else:
            self.core.stop_logging()
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=1.5)

    def shutdown(self, wait_timeout_s: float = 5.0, force: bool = False) -> bool:
        """Headless/exception fallback; GUI close uses its nonblocking poll."""
        if self._stop_event.is_set():
            return True
        self.request_shutdown_stop()
        deadline = time.monotonic() + max(0.0, wait_timeout_s)
        while not self.shutdown_stop_confirmed() and time.monotonic() < deadline:
            time.sleep(0.02)
        confirmed = self.shutdown_stop_confirmed()
        if not confirmed and not force:
            return False
        if not confirmed:
            print(
                "경고: MoveStop/STANDBY/DisableAlter 확인 전 강제 종료. 물리 E-STOP을 확보하세요.",
                file=sys.stderr,
            )
        self.finalize_shutdown()
        return confirmed


class BallBalancerGUI:
    """Tk main-thread GUI; ROS callbacks never touch a Tk object."""

    def __init__(self, root: Any, backend: ApplicationBackend) -> None:
        self.root = root
        self.backend = backend
        self.core = backend.core
        self.closed = False
        self._closing = False
        self._close_deadline = 0.0
        self.param_vars: Dict[str, Any] = {}
        self.param_value_labels: Dict[str, Any] = {}
        self.entry_vars: Dict[str, Any] = {}
        self.approval_vars: Dict[str, Any] = {}
        self._last_event_signature: Tuple[int, float] = (0, -1.0)
        self._after_id: Optional[str] = None
        self._status_message = tk.StringVar(value="준비")
        self._top_status = tk.StringVar(value="초기화 중")
        self._top_rates = tk.StringVar(value="raw 0.0 Hz / filter 0.0 Hz / control 10.0 Hz")
        self._confidence_text = tk.StringVar(value="신뢰도: 이상 0.00")
        self._dry_var = tk.BooleanVar(value=self.core.config.dry_run)
        self._tracking_var = tk.BooleanVar(value=True)
        self._auto_var = tk.BooleanVar(value=False)
        self._auto_trim_var = tk.BooleanVar(value=self.core.config.auto_trim_enabled)

        self.root.title(f"Doosan M0609 Ball Balancer {APP_VERSION}")
        self.root.geometry("1460x940")
        self.root.minsize(1120, 760)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self._configure_style()
        self._build_top_bar()
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill="both", expand=True, padx=8, pady=(0, 6))
        self._build_monitor_tab()
        self._build_filter_tab()
        self._build_control_tab()
        self._build_manual_tab()
        self._build_safety_tab()
        ttk.Label(self.root, textvariable=self._status_message, anchor="w", relief="sunken").pack(
            fill="x", padx=8, pady=(0, 6)
        )
        self._refresh()

    def _configure_style(self) -> None:
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("Title.TLabel", font=("TkDefaultFont", 12, "bold"))
        style.configure("Section.TLabelframe.Label", font=("TkDefaultFont", 10, "bold"))
        style.configure("Warn.TLabel", foreground="#9a4d00")
        style.configure("Danger.TLabel", foreground="#a60000", font=("TkDefaultFont", 10, "bold"))

    def _build_top_bar(self) -> None:
        bar = ttk.Frame(self.root, padding=8)
        bar.pack(fill="x")
        ttk.Label(
            bar,
            text="M0609 + RG2 / RT TCP wrench / Tool Y-Z plate",
            style="Title.TLabel",
        ).grid(row=0, column=0, sticky="w")
        ttk.Label(bar, textvariable=self._top_status).grid(row=1, column=0, columnspan=4, sticky="w", pady=(3, 0))
        ttk.Label(bar, textvariable=self._top_rates).grid(row=2, column=0, columnspan=4, sticky="w")
        self.confidence_label = tk.Label(
            bar,
            textvariable=self._confidence_text,
            bg="#9e9e9e",
            fg="white",
            padx=10,
            pady=5,
            font=("TkDefaultFont", 10, "bold"),
        )
        self.confidence_label.grid(row=0, column=4, rowspan=2, padx=8)
        ttk.Checkbutton(bar, text="Dry-run", variable=self._dry_var, command=self._toggle_dry).grid(row=0, column=5)
        ttk.Button(bar, text="연결/해제", command=self._toggle_connection).grid(row=0, column=6, padx=3)
        ttk.Checkbutton(bar, text="추적", variable=self._tracking_var, command=self._toggle_tracking).grid(row=0, column=7)
        ttk.Checkbutton(bar, text="자동 밸런싱", variable=self._auto_var, command=self._toggle_auto).grid(row=0, column=8)
        tk.Button(
            bar,
            text="모션 즉시 정지\n(안전 E-STOP 아님)",
            command=self._software_stop,
            bg="#c62828",
            activebackground="#8e0000",
            fg="white",
            font=("TkDefaultFont", 10, "bold"),
            padx=14,
            pady=5,
        ).grid(row=0, column=9, rowspan=2, padx=(10, 0))
        ttk.Button(bar, text="Latch 해제", command=self._clear_fault).grid(row=2, column=8, sticky="e")
        ttk.Label(
            bar,
            text="물리 E-STOP·STO·Safety I/O는 반드시 독립 확보",
            style="Danger.TLabel",
        ).grid(row=2, column=9, sticky="e")
        bar.columnconfigure(0, weight=1)

    @staticmethod
    def _scrollable_tab(notebook: Any, title: str) -> Tuple[Any, Any]:
        outer = ttk.Frame(notebook)
        notebook.add(outer, text=title)
        canvas = tk.Canvas(outer, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        inner = ttk.Frame(canvas, padding=8)
        window = canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        inner.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(window, width=event.width))
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        return outer, inner

    def _build_monitor_tab(self) -> None:
        tab = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(tab, text="실시간 모니터")
        plates = ttk.Frame(tab)
        plates.pack(fill="x")
        raw_box = ttk.LabelFrame(plates, text="A. Raw 플레이트", style="Section.TLabelframe")
        filtered_box = ttk.LabelFrame(plates, text="B. Filtered 플레이트", style="Section.TLabelframe")
        raw_box.pack(side="left", fill="both", expand=True, padx=(0, 4))
        filtered_box.pack(side="left", fill="both", expand=True, padx=(4, 0))
        self.raw_canvas = tk.Canvas(raw_box, height=280, bg="#fafafa", highlightthickness=0)
        self.filtered_canvas = tk.Canvas(filtered_box, height=280, bg="#fafafa", highlightthickness=0)
        self.raw_canvas.pack(fill="both", expand=True)
        self.filtered_canvas.pack(fill="both", expand=True)
        self.raw_value = tk.StringVar(value="Tool Y=--, Z=--")
        self.filtered_value = tk.StringVar(value="Tool Y=--, Z=--")
        ttk.Label(raw_box, textvariable=self.raw_value, anchor="center").pack(fill="x")
        ttk.Label(filtered_box, textvariable=self.filtered_value, anchor="center").pack(fill="x")

        info = ttk.Frame(tab)
        info.pack(fill="both", expand=True, pady=(8, 0))
        left = ttk.LabelFrame(info, text="좌표변환·상태", style="Section.TLabelframe")
        right = ttk.LabelFrame(info, text="제어·성능", style="Section.TLabelframe")
        left.pack(side="left", fill="both", expand=True, padx=(0, 4))
        right.pack(side="left", fill="both", expand=True, padx=(4, 0))
        self.transform_text = tk.StringVar(value="데이터 대기")
        self.control_text = tk.StringVar(value="제어 OFF")
        ttk.Label(left, textvariable=self.transform_text, justify="left", anchor="nw").pack(fill="both", padx=8, pady=8)
        ttk.Label(right, textvariable=self.control_text, justify="left", anchor="nw").pack(fill="both", padx=8, pady=8)
        chart_box = ttk.LabelFrame(
            tab,
            text="위치 이력 (적=Tool Y, 청=Tool Z, 실선=filtered)",
            style="Section.TLabelframe",
        )
        chart_box.pack(fill="both", expand=True, pady=(8, 0))
        self.history_canvas = tk.Canvas(chart_box, height=190, bg="#11151a", highlightthickness=0)
        self.history_canvas.pack(fill="both", expand=True)

    def _add_slider(
        self,
        parent: Any,
        label: str,
        field_name: str,
        low: float,
        high: float,
        description: str,
        integer: bool = False,
    ) -> None:
        frame = ttk.Frame(parent, padding=(4, 4))
        frame.pack(fill="x")
        variable = tk.DoubleVar(value=float(getattr(self.core.config, field_name)))
        value_label = ttk.Label(frame, width=12, anchor="e")
        ttk.Label(frame, text=label, width=30).grid(row=0, column=0, sticky="w")
        scale = ttk.Scale(frame, from_=low, to=high, variable=variable)
        scale.grid(row=0, column=1, sticky="ew", padx=5)
        value_label.grid(row=0, column=2, sticky="e")
        ttk.Label(frame, text=description, foreground="#555", wraplength=980).grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(1, 2)
        )
        frame.columnconfigure(1, weight=1)
        self.param_vars[field_name] = variable
        self.param_value_labels[field_name] = value_label

        def changed(raw: str) -> None:
            value: Any = int(round(float(raw))) if integer else float(raw)
            ok, message = self.core.update_config({field_name: value})
            if not ok:
                self._status_message.set(message)
                return
            actual = getattr(self.core.snapshot()["config"], field_name)
            value_label.configure(text=f"{actual:d}" if isinstance(actual, int) else f"{actual:.4g}")

        scale.configure(command=changed)
        initial = getattr(self.core.config, field_name)
        value_label.configure(text=f"{initial:d}" if isinstance(initial, int) else f"{initial:.4g}")

    def _add_entry_section(
        self,
        parent: Any,
        title: str,
        specs: Sequence[Tuple[str, str]],
        note: str = "",
    ) -> None:
        box = ttk.LabelFrame(parent, text=title, style="Section.TLabelframe", padding=7)
        box.pack(fill="x", pady=5)
        for index, (field_name, label) in enumerate(specs):
            row, column = divmod(index, 4)
            ttk.Label(box, text=label).grid(row=2 * row, column=2 * column, sticky="w", padx=(3, 2))
            variable = tk.StringVar(value=str(getattr(self.core.config, field_name)))
            ttk.Entry(box, textvariable=variable, width=13).grid(
                row=2 * row, column=2 * column + 1, sticky="ew", padx=(0, 8)
            )
            self.entry_vars[field_name] = variable
        final_row = 2 * ((len(specs) - 1) // 4 + 1)
        ttk.Button(box, text="이 섹션 적용", command=lambda values=specs: self._apply_scalar_entries(values)).grid(
            row=final_row, column=0, columnspan=2, sticky="w", pady=(6, 0)
        )
        if note:
            ttk.Label(box, text=note, foreground="#555", wraplength=1050).grid(
                row=final_row, column=2, columnspan=6, sticky="w", pady=(6, 0)
            )
        for column in range(8):
            box.columnconfigure(column, weight=1 if column % 2 else 0)

    def _apply_scalar_entries(self, specs: Sequence[Tuple[str, str]]) -> None:
        updates: Dict[str, Any] = {}
        try:
            for field_name, _label in specs:
                current = getattr(self.core.config, field_name)
                raw = self.entry_vars[field_name].get().strip()
                updates[field_name] = int(raw) if isinstance(current, int) and not isinstance(current, bool) else float(raw)
        except ValueError as exc:
            self._show_result(False, f"숫자 입력 오류: {exc}")
            return
        ok, message = self.core.update_config(updates)
        self._show_result(ok, message)
        self._sync_config_inputs()

    def _build_filter_tab(self) -> None:
        _outer, tab = self._scrollable_tab(self.notebook, "필터·물리·Zero")
        filter_box = ttk.LabelFrame(tab, text="실시간 전처리", style="Section.TLabelframe")
        filter_box.pack(fill="x")
        self._add_slider(
            filter_box, "전처리 샘플링 Hz", "sample_hz", 10, 100,
            "ROS 콜백은 발행 주기 그대로 받고, 이 빈도로만 다운샘플링합니다. 높으면 빠르지만 노이즈에 민감합니다."
        )
        self._add_slider(filter_box, "Median window", "median_window", 1, 31, "짧은 스파이크를 제거하는 홀수 샘플 창입니다.", integer=True)
        self._add_slider(filter_box, "LPF cutoff (Hz)", "lpf_cutoff_hz", 0.05, 20, "낮으면 부드럽지만 지연이 커집니다. Nyquist 안전범위로 자동 제한됩니다.")
        self._add_slider(filter_box, "Kalman process noise", "kalman_process_noise", 1, 500, "큰 값은 실제 공 움직임을 더 빠르게 따르도록 합니다.")
        self._add_slider(filter_box, "Kalman measurement σ (mm)", "kalman_measurement_noise_mm", 0.2, 25, "큰 값은 위치 측정을 더 덜 믿어 부드럽게 합니다.")
        self._add_slider(filter_box, "Outlier MAD σ", "outlier_sigma", 1, 12, "Median absolute deviation 기반 스파이크 거부 배수입니다.")
        self._add_slider(filter_box, "Outlier floor (mm)", "outlier_floor_mm", 1, 40, "정상적인 빠른 이동을 이상치로 버리지 않게 하는 최소 폭입니다.")
        self._add_slider(filter_box, "Dead-zone (mm)", "deadzone_mm", 0, 12, "중앙 근처 작은 흔들림을 0으로 처리합니다.")

        self._add_entry_section(tab, "플레이트·공 물리", [
            ("plate_radius_mm", "Plate R mm"), ("ball_radius_mm", "Ball R mm"),
            ("ball_edge_margin_mm", "edge margin mm"), ("ball_mass_kg", "Ball kg"),
            ("ball_inertia_ratio", "I/(mR²)"),
            ("surface_z_mm", "Contact normal(+Tool X) mm"),
        ], (
            "내부 plate x/y/z=Tool +Y/+Z/+X. 실체구는 I/(mR²)=0.4입니다. "
            "Ball kg 기본 0.04593은 골프공 기준 상한이므로 반드시 실제 공의 실측 질량으로 바꾸세요."
        ))
        self._add_entry_section(tab, "TCP → 플레이트 중심 오프셋 (변경 시 Zero/검증 무효)", [
            ("tcp_to_plate_x_mm", "offset X mm"), ("tcp_to_plate_y_mm", "offset Y mm"),
            ("tcp_to_plate_z_mm", "offset Z mm"),
        ], (
            "오프셋은 TCP 좌표계입니다. plate RPY=90/0/90, 즉 plate x/y/z=Tool +Y/+Z/+X는 "
            "사용자가 확인한 장착축으로 고정됩니다."
        ))
        self._add_entry_section(tab, "추정 신뢰도 게이트", [
            ("min_normal_force_n", "min |Fnormal| N"), ("min_normal_ratio", "min mg ratio"),
            ("max_normal_ratio", "max mg ratio"), ("residual_moment_limit_nm", "Mnormal residual Nm"),
            ("max_position_sigma_mm", "max σ mm"), ("confidence_min", "min confidence"),
        ])
        zero_box = ttk.LabelFrame(tab, text="무부하 Zeroing·실물 feasibility", style="Section.TLabelframe", padding=8)
        zero_box.pack(fill="x", pady=5)
        ttk.Button(zero_box, text="공 제거 후 Zeroing 시작", command=self._request_zero).grid(row=0, column=0, padx=3)
        ttk.Button(zero_box, text="중앙 캡처", command=lambda: self._capture_validation("center")).grid(row=0, column=1, padx=3)
        ttk.Button(zero_box, text="Tool +Y 캡처", command=lambda: self._capture_validation("plus_y")).grid(row=0, column=2, padx=3)
        ttk.Button(zero_box, text="Tool -Y 캡처", command=lambda: self._capture_validation("minus_y")).grid(row=0, column=3, padx=3)
        ttk.Button(zero_box, text="Tool +Z 캡처", command=lambda: self._capture_validation("plus_z")).grid(row=0, column=4, padx=3)
        ttk.Button(zero_box, text="Tool -Z 캡처", command=lambda: self._capture_validation("minus_z")).grid(row=0, column=5, padx=3)
        self.zero_status = tk.StringVar(value="Zeroing 미수행")
        self.validation_status = tk.StringVar(value="검증 미수행")
        ttk.Label(zero_box, textvariable=self.zero_status).grid(row=1, column=0, columnspan=6, sticky="w", pady=(6, 0))
        ttk.Label(zero_box, textvariable=self.validation_status, wraplength=1000).grid(row=2, column=0, columnspan=6, sticky="w")
        ttk.Label(
            zero_box,
            text=(
                "캘리브레이션 이득을 맞추지 않습니다. 중앙·Tool ±Y·Tool ±Z 알려진 점으로 "
                "부호/기하/대칭/5σ SNR만 검증합니다."
            ),
            foreground="#555",
        ).grid(row=3, column=0, columnspan=6, sticky="w", pady=(4, 0))

    def _build_control_tab(self) -> None:
        _outer, tab = self._scrollable_tab(self.notebook, "밸런싱 제어")
        loop_box = ttk.LabelFrame(tab, text="제어 루프·PID", style="Section.TLabelframe")
        loop_box.pack(fill="x")
        self._add_slider(
            loop_box,
            "Control Hz",
            "control_hz",
            2,
            10,
            "AlterMotion n×100 ms와 일치하도록 10/n Hz(10, 5, 3.33, 2.5, 2)로 자동 양자화됩니다.",
        )
        self._add_slider(loop_box, "Kp", "kp", 0, 10, "중앙 위치 오차에 대한 비례 가속도 이득입니다.")
        self._add_slider(loop_box, "Ki", "ki", 0, 2, "잔류 편향을 줄이지만 wind-up에 주의하세요.")
        self._add_slider(loop_box, "Kd", "kd", 0, 6, "공 속도에 비례한 감쇠 항입니다.")
        self._add_slider(loop_box, "Translation 우선 비중", "translation_priority", 0, 1, "1에 가까울수록 수평 이동으로 먼저 제어합니다.")
        self._add_slider(loop_box, "Tilt residual 비중", "tilt_assist", 0, 1, "수평이동으로 해소하지 못한 가속도만 작은 기울기로 배분합니다.")
        self._add_slider(loop_box, "Return Kp", "return_kp", 0, 5, "플레이트 이동 오프셋을 nominal로 되돌리는 이득입니다.")
        self._add_slider(loop_box, "Return Kd", "return_kd", 0, 5, "플레이트 복귀 속도 감쇠입니다.")
        self._add_entry_section(tab, "병진·회전 제한", [
            ("integral_limit_m_s", "I limit m·s"), ("max_translation_mm", "max dYZ mm"),
            ("max_translation_speed_mm_s", "max dV mm/s"), ("max_translation_acc_mm_s2", "max dA mm/s²"),
            ("max_translation_jerk_mm_s3", "max jerk mm/s³"), ("max_tilt_deg", "max tilt deg"),
            ("max_tilt_rate_deg_s", "tilt rate deg/s"),
            ("max_tilt_acc_deg_s2", "tilt accel deg/s²"),
        ], "Tool YZ 평면의 병진/틸트 합성 벡터를 제한하고, jerk·정지거리 guard로 경계 전에 감속합니다.")
        trim_box = ttk.LabelFrame(tab, text="자동 최적 자세 탐색 (제한된 adaptive trim)", style="Section.TLabelframe", padding=7)
        trim_box.pack(fill="x", pady=5)
        ttk.Checkbutton(trim_box, text="자동 trim ON", variable=self._auto_trim_var, command=self._toggle_auto_trim).pack(anchor="w")
        ttk.Label(
            trim_box,
            text="오차 이력으로 작은 편향각을 projected adaptation하고, 평가 창 RMSE가 악화되면 best-known trim 방향으로 rollback합니다.",
            foreground="#555",
            wraplength=1050,
        ).pack(anchor="w", pady=(2, 4))
        self._add_slider(trim_box, "Trim rate (deg/mm/s)", "auto_trim_rate_deg_per_mm_s", 0, 0.003, "편향각 탐색 속도입니다. 작게 시작하세요.")
        self._add_slider(trim_box, "Trim max (deg)", "auto_trim_limit_deg", 0, 2, "자동 탐색이 만들 수 있는 절대 편향각 제한입니다.")
        self._add_slider(trim_box, "Evaluation window (s)", "auto_trim_evaluation_s", 1, 15, "후보 trim의 RMSE를 비교하는 시간창입니다.")
        self._add_slider(trim_box, "Rollback ratio", "auto_trim_rollback_ratio", 0.01, 0.5, "best RMSE보다 이 비율 이상 악화되면 돌아갑니다.")
        self._add_entry_section(tab, "Doosan MoveJ/MoveL 명령 프로파일", [
            ("motion_linear_vel_mm_s", "MoveL mm/s"), ("motion_angular_vel_deg_s", "MoveL deg/s"),
            ("motion_linear_acc_mm_s2", "MoveL mm/s²"), ("motion_angular_acc_deg_s2", "MoveL deg/s²"),
            ("motion_joint_vel_deg_s", "MoveJ deg/s"), ("motion_joint_acc_deg_s2", "MoveJ deg/s²"),
        ])
        self._add_entry_section(tab, "중첩 후 총 관측 운동 하드 게이트", [
            ("max_tcp_linear_speed_mm_s", "total TCP mm/s"),
            ("max_tcp_angular_speed_deg_s", "total TCP deg/s"),
            ("max_tcp_linear_acc_mm_s2", "total TCP mm/s²"),
            ("max_tcp_angular_acc_deg_s2", "total TCP deg/s²"),
            ("max_observed_joint_speed_deg_s", "observed joint deg/s"),
            ("max_observed_joint_acc_deg_s2", "observed joint deg/s²"),
        ], "MoveL+Alter는 baseline에 보정 속도/가속도 budget을 미리 예약하고 RT 관측값을 독립적으로 즉시 게이트합니다.")
        self.live_output_text = tk.StringVar(value="제어 OFF")
        ttk.Label(tab, textvariable=self.live_output_text, justify="left", padding=8).pack(fill="x")

    def _build_manual_tab(self) -> None:
        tab = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(tab, text="수동 로봇·동시제어")
        warning = ttk.Label(
            tab,
            text="자세는 Doosan posx A/B/C = Euler Z-Y-Z (deg)입니다. 일반 RPY로 해석하지 마세요.",
            style="Warn.TLabel",
        )
        warning.pack(anchor="w", pady=(0, 6))
        task_box = ttk.LabelFrame(tab, text="Task space / BASE", style="Section.TLabelframe", padding=8)
        task_box.pack(fill="x", pady=4)
        joint_box = ttk.LabelFrame(tab, text="Joint space / degree", style="Section.TLabelframe", padding=8)
        joint_box.pack(fill="x", pady=4)
        self.task_current = tk.StringVar(value="current: --")
        self.joint_current = tk.StringVar(value="current: --")
        self.task_target_vars: List[Any] = []
        self.joint_target_vars: List[Any] = []
        ttk.Label(task_box, textvariable=self.task_current).grid(row=0, column=0, columnspan=12, sticky="w", pady=(0, 5))
        for index, name in enumerate(("X mm", "Y mm", "Z mm", "A/Rz₁ deg", "B/Ry deg", "C/Rz₂ deg")):
            ttk.Label(task_box, text=name).grid(row=1, column=2 * index, sticky="w")
            variable = tk.StringVar(value="0")
            ttk.Entry(task_box, textvariable=variable, width=11).grid(row=1, column=2 * index + 1, padx=(2, 7))
            self.task_target_vars.append(variable)
        ttk.Button(task_box, text="현재값 불러오기", command=self._load_current_task).grid(row=2, column=0, columnspan=2, sticky="w", pady=6)
        ttk.Button(task_box, text="MoveL 요청", command=self._move_task).grid(row=2, column=2, columnspan=2, sticky="w", pady=6)

        ttk.Label(joint_box, textvariable=self.joint_current).grid(row=0, column=0, columnspan=12, sticky="w", pady=(0, 5))
        for index in range(6):
            ttk.Label(joint_box, text=f"J{index + 1}").grid(row=1, column=2 * index, sticky="w")
            variable = tk.StringVar(value="0")
            ttk.Entry(joint_box, textvariable=variable, width=11).grid(row=1, column=2 * index + 1, padx=(2, 7))
            self.joint_target_vars.append(variable)
        ttk.Button(joint_box, text="현재값 불러오기", command=self._load_current_joint).grid(row=2, column=0, columnspan=2, sticky="w", pady=6)
        ttk.Button(joint_box, text="MoveJ 요청", command=self._move_joint).grid(row=2, column=2, columnspan=2, sticky="w", pady=6)
        experimental = tk.BooleanVar(value=False)
        self.approval_vars["joint_alter_experimental_ack"] = experimental
        ttk.Checkbutton(
            joint_box,
            text="MoveJ + AlterMotion 중첩은 공식 호환성 미검증임을 인지하고 실험",
            variable=experimental,
            command=lambda: self.core.set_approval("joint_alter_experimental_ack", experimental.get()),
        ).grid(row=2, column=4, columnspan=8, sticky="w")

        mode_box = ttk.LabelFrame(tab, text="동시 제어·Home", style="Section.TLabelframe", padding=8)
        mode_box.pack(fill="x", pady=6)
        ttk.Checkbutton(mode_box, text="수동 궤적 중에도 자동 밸런싱", variable=self._auto_var, command=self._toggle_auto).grid(row=0, column=0, padx=4)
        ttk.Button(mode_box, text="현재 Joint를 Home으로 캡처", command=self._capture_home).grid(row=0, column=1, padx=4)
        ttk.Button(mode_box, text="Home 복귀", command=self._go_home).grid(row=0, column=2, padx=4)
        tk.Button(
            mode_box,
            text="모션 즉시 정지 (안전 E-STOP 아님)",
            command=self._software_stop,
            bg="#c62828",
            fg="white",
        ).grid(row=0, column=3, padx=10)
        ttk.Label(
            mode_box,
            text="MoveL+AlterMotion은 문서화된 중첩 경로입니다. MoveJ 중첩은 위 동의가 필요합니다.",
            foreground="#555",
        ).grid(row=1, column=0, columnspan=4, sticky="w", pady=(6, 0))

    def _limit_editor(self, parent: Any, title: str, prefix: str, width: int) -> Any:
        box = ttk.LabelFrame(parent, text=title, style="Section.TLabelframe", padding=7)
        box.pack(fill="x", pady=4)
        labels = list("XYZ") if width == 3 else [f"J{i + 1}" for i in range(width)]
        variables: Dict[str, List[Any]] = {"min": [], "max": []}
        cfg = self.core.config
        for row, kind in enumerate(("min", "max")):
            ttk.Label(box, text=kind.upper()).grid(row=row, column=0, sticky="w")
            values = list(getattr(cfg, f"{prefix}_{kind}"))
            for index, label in enumerate(labels):
                ttk.Label(box, text=label).grid(row=row, column=1 + 2 * index, sticky="e")
                variable = tk.StringVar(value=str(values[index]))
                ttk.Entry(box, textvariable=variable, width=10).grid(row=row, column=2 + 2 * index, padx=(2, 6))
                variables[kind].append(variable)

        def apply_limits() -> None:
            try:
                updates = {
                    f"{prefix}_min": [float(item.get()) for item in variables["min"]],
                    f"{prefix}_max": [float(item.get()) for item in variables["max"]],
                }
            except ValueError as exc:
                self._show_result(False, f"리미트 입력 오류: {exc}")
                return
            self._show_result(*self.core.update_config(updates))

        ttk.Button(box, text="리미트 적용", command=apply_limits).grid(row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        return variables

    def _build_safety_tab(self) -> None:
        _outer, tab = self._scrollable_tab(self.notebook, "안전·ROS·로그·프리셋")
        approvals = ttk.LabelFrame(tab, text="실물 운전 사전점검 (자동 복원/프리셋 저장 안 됨)", style="Section.TLabelframe", padding=7)
        approvals.pack(fill="x", pady=4)
        approval_specs = (
            ("physical_estop_verified", "물리 E-STOP/STO/Safety I/O 실제 작동 확인"),
            ("controller_safety_verified", "TP Robot Limits·Tool Shape·Space/Crushing Zone 확인"),
            (
                "geometry_verified",
                "실측 공 질량 + Tool Weight/TCP/Mount + TCP→plate 기하 + ±tilt 자세 검증 확인",
            ),
            ("gripper_verified", "RG2 파지력·플레이트 체결 운영자 확인"),
        )
        for row, (field_name, text_value) in enumerate(approval_specs):
            variable = tk.BooleanVar(value=False)
            self.approval_vars[field_name] = variable
            ttk.Checkbutton(
                approvals,
                text=text_value,
                variable=variable,
                command=lambda name=field_name, var=variable: self.core.set_approval(name, var.get()),
            ).grid(row=row, column=0, sticky="w")
        ttk.Label(
            approvals,
            text="GUI 정지는 MoveStop을 호출하는 비안전등급 소프트웨어 정지입니다. GUI 리미트도 hard limit가 아닙니다.",
            style="Danger.TLabel",
        ).grid(row=4, column=0, sticky="w", pady=(5, 0))

        ros_box = ttk.LabelFrame(tab, text="ROS 2 연결", style="Section.TLabelframe", padding=7)
        ros_box.pack(fill="x", pady=4)
        self.namespace_var = tk.StringVar(value=self.core.config.robot_namespace)
        ttk.Label(ros_box, text="Robot namespace").grid(row=0, column=0, sticky="w")
        ttk.Entry(ros_box, textvariable=self.namespace_var, width=20).grid(row=0, column=1, padx=4)
        ttk.Button(ros_box, text="Namespace 적용/재탐색", command=self._apply_namespace).grid(row=0, column=2, padx=4)
        ttk.Button(ros_box, text="연결/해제", command=self._toggle_connection).grid(row=0, column=3, padx=4)
        ttk.Label(
            ros_box,
            text="Primary: /rt_topic/* (Humble Float32MultiArray). use_rt_topic_pub가 bringup 전 YAML에서 켜져야 합니다.",
            foreground="#555",
        ).grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 0))
        self.graph_status = tk.StringVar(value="ROS graph 대기")
        ttk.Label(ros_box, textvariable=self.graph_status, justify="left", wraplength=1100).grid(row=2, column=0, columnspan=4, sticky="w", pady=(4, 0))

        self.workspace_vars = self._limit_editor(tab, "GUI workspace soft limits (mm)", "workspace", 3)
        self.joint_limit_vars = self._limit_editor(tab, "GUI joint soft limits (deg)", "joint", 6)
        self._add_entry_section(tab, "페일세이프·검증 파라미터", [
            ("comm_timeout_s", "topic timeout s"), ("service_timeout_s", "service timeout s"),
            ("motion_start_timeout_s", "MOVING start timeout s"),
            ("raw_safety_grace_s", "raw ball gate grace s"),
            ("rt_sync_slop_s", "RT sync slop s"), ("invalid_grace_samples", "invalid samples"),
            ("joint_limit_margin_deg", "joint margin deg"), ("workspace_margin_mm", "workspace margin mm"),
            ("wrist_singularity_margin_deg", "J5 margin deg"), ("singularity_min", "vendor singularity min"),
            ("jacobian_min_ratio", "Jacobian σ ratio min"), ("zero_samples", "zero samples"),
            ("zero_max_tcp_speed_mm_s", "zero linear mm/s"),
            ("zero_max_angular_speed_deg_s", "zero angular deg/s"),
            ("zero_max_joint_speed_deg_s", "zero joint deg/s"),
            ("validation_distance_mm", "validation mm"), ("validation_tolerance_mm", "validation tol mm"),
            ("validation_sigma_ratio", "validation SNR"), ("settling_band_mm", "settle band mm"),
            ("settling_dwell_s", "settle dwell s"),
        ])

        sim_box = ttk.LabelFrame(tab, text="Dry-run 공 조작", style="Section.TLabelframe", padding=7)
        sim_box.pack(fill="x", pady=4)
        self.sim_x_var, self.sim_y_var = tk.StringVar(value="40"), tk.StringVar(value="-25")
        ttk.Label(sim_box, text="Tool Y mm").grid(row=0, column=0)
        ttk.Entry(sim_box, textvariable=self.sim_x_var, width=10).grid(row=0, column=1, padx=3)
        ttk.Label(sim_box, text="Tool Z mm").grid(row=0, column=2)
        ttk.Entry(sim_box, textvariable=self.sim_y_var, width=10).grid(row=0, column=3, padx=3)
        ttk.Button(sim_box, text="공 배치", command=self._sim_place).grid(row=0, column=4, padx=5)
        ttk.Button(sim_box, text="공 제거", command=self.core.simulation_remove_ball).grid(row=0, column=5, padx=5)

        data_box = ttk.LabelFrame(tab, text="CSV 로그·프리셋", style="Section.TLabelframe", padding=7)
        data_box.pack(fill="x", pady=4)
        default_log = str(Path.cwd() / "ball_balancer_log.csv")
        self.log_path_var = tk.StringVar(value=default_log)
        ttk.Entry(data_box, textvariable=self.log_path_var).grid(row=0, column=0, sticky="ew")
        ttk.Button(data_box, text="로그 경로", command=self._browse_log).grid(row=0, column=1, padx=3)
        ttk.Button(data_box, text="로깅 시작", command=self._start_logging).grid(row=0, column=2, padx=3)
        ttk.Button(data_box, text="로깅 정지", command=self.core.stop_logging).grid(row=0, column=3, padx=3)
        self.preset_path_var = tk.StringVar(value=str(Path.cwd() / "ball_balancer_preset.json"))
        ttk.Entry(data_box, textvariable=self.preset_path_var).grid(row=1, column=0, sticky="ew", pady=(5, 0))
        ttk.Button(data_box, text="프리셋 경로", command=self._browse_preset).grid(row=1, column=1, padx=3, pady=(5, 0))
        ttk.Button(data_box, text="저장", command=self._save_preset).grid(row=1, column=2, padx=3, pady=(5, 0))
        ttk.Button(data_box, text="불러오기", command=self._load_preset).grid(row=1, column=3, padx=3, pady=(5, 0))
        data_box.columnconfigure(0, weight=1)

        advanced = ttk.LabelFrame(tab, text="고급: 전체 AppConfig JSON 편집", style="Section.TLabelframe", padding=7)
        advanced.pack(fill="both", pady=4)
        self.config_text = tk.Text(advanced, height=10, wrap="none")
        self.config_text.pack(fill="both", expand=True)
        buttons = ttk.Frame(advanced)
        buttons.pack(fill="x", pady=(5, 0))
        ttk.Button(buttons, text="현재 전체 값 불러오기", command=self._load_config_editor).pack(side="left")
        ttk.Button(buttons, text="JSON 전체 적용", command=self._apply_config_editor).pack(side="left", padx=4)
        ttk.Label(
            buttons,
            text="dry_run/namespace는 transport 전환으로 별도 처리되며, safety 승인값은 포함되지 않습니다.",
            foreground="#555",
        ).pack(side="left", padx=8)
        self._load_config_editor()

        events = ttk.LabelFrame(tab, text="이벤트·경고", style="Section.TLabelframe", padding=5)
        events.pack(fill="both", expand=True, pady=4)
        self.event_text = tk.Text(events, height=12, state="disabled", bg="#11151a", fg="#e8e8e8")
        self.event_text.pack(fill="both", expand=True)

    def _show_result(self, ok: bool, message: str) -> None:
        self._status_message.set(message)
        if not ok:
            messagebox.showwarning("요청 차단", message, parent=self.root)

    def _toggle_connection(self) -> None:
        runtime = self.core.snapshot()["runtime"]
        self.core.set_connected_requested(not runtime.connected_requested)

    def _toggle_tracking(self) -> None:
        self.core.set_tracking(self._tracking_var.get())

    def _toggle_auto(self) -> None:
        desired = self._auto_var.get()
        ok, message = self.core.set_auto_balance(desired)
        if not ok:
            self._auto_var.set(False)
        self._show_result(ok, message)

    def _toggle_auto_trim(self) -> None:
        self._show_result(*self.core.update_config({"auto_trim_enabled": self._auto_trim_var.get()}))

    def _toggle_dry(self) -> None:
        desired = self._dry_var.get()
        current = self.core.snapshot()["config"].dry_run
        if desired == current:
            return
        if not desired and not self.backend.supports_ros:
            self._dry_var.set(True)
            self._show_result(False, f"ROS 2 import 실패: {ROS_IMPORT_ERROR}")
            return
        if not desired and not messagebox.askokcancel(
            "실물 모드",
            "물리 E-STOP과 TP 안전 설정을 확인했습니까?\n전환해도 사전점검·Zero·feasibility 통과 전에는 모션이 차단됩니다.",
            parent=self.root,
        ):
            self._dry_var.set(current)
            return
        ok, message = self.core.set_dry_run(desired)
        if not ok:
            self._dry_var.set(current)
        self._show_result(ok, message)

    def _software_stop(self) -> None:
        self.core.software_stop()
        self._auto_var.set(False)
        self._status_message.set("소프트웨어 MoveStop 요청. 물리 E-STOP은 따로 사용하세요.")

    def _clear_fault(self) -> None:
        self._show_result(*self.core.clear_fault())

    def _request_zero(self) -> None:
        if not messagebox.askokcancel(
            "무부하 Zeroing",
            "플레이트에서 공을 완전히 제거했고 로봇이 정지했습니까?",
            parent=self.root,
        ):
            return
        self._show_result(*self.core.request_zero())

    def _capture_validation(self, label: str) -> None:
        self._show_result(*self.core.capture_validation(label))

    def _load_current_task(self) -> None:
        sample = self.core.snapshot()["sample"]
        if sample is None:
            self._show_result(False, "현재 Task 상태 없음")
            return
        for variable, value in zip(self.task_target_vars, sample.tcp_pose):
            variable.set(f"{value:.6g}")

    def _load_current_joint(self) -> None:
        sample = self.core.snapshot()["sample"]
        if sample is None:
            self._show_result(False, "현재 Joint 상태 없음")
            return
        for variable, value in zip(self.joint_target_vars, sample.joint_deg):
            variable.set(f"{value:.6g}")

    def _move_task(self) -> None:
        try:
            target = [float(variable.get()) for variable in self.task_target_vars]
        except ValueError as exc:
            self._show_result(False, f"Task 입력 오류: {exc}")
            return
        self._show_result(*self.core.request_task_move(target))

    def _move_joint(self) -> None:
        try:
            target = [float(variable.get()) for variable in self.joint_target_vars]
        except ValueError as exc:
            self._show_result(False, f"Joint 입력 오류: {exc}")
            return
        self._show_result(*self.core.request_joint_move(target))

    def _capture_home(self) -> None:
        self._show_result(*self.core.capture_home())

    def _go_home(self) -> None:
        self._show_result(*self.core.go_home())

    def _apply_namespace(self) -> None:
        value = self.namespace_var.get().strip().strip("/") or "dsr01"
        ok, message = self.core.update_config({"robot_namespace": value})
        if ok:
            self.backend.request_namespace(value)
        self._show_result(ok, message)

    def _sim_place(self) -> None:
        try:
            x_mm, y_mm = float(self.sim_x_var.get()), float(self.sim_y_var.get())
        except ValueError as exc:
            self._show_result(False, f"시뮬레이션 입력 오류: {exc}")
            return
        self.core.simulation_place_ball(x_mm, y_mm)

    def _browse_log(self) -> None:
        path = filedialog.asksaveasfilename(
            parent=self.root, defaultextension=".csv", filetypes=[("CSV", "*.csv"), ("All", "*")]
        )
        if path:
            self.log_path_var.set(path)

    def _start_logging(self) -> None:
        self._show_result(*self.core.start_logging(self.log_path_var.get()))

    def _browse_preset(self) -> None:
        path = filedialog.asksaveasfilename(
            parent=self.root, defaultextension=".json", filetypes=[("JSON", "*.json"), ("All", "*")]
        )
        if path:
            self.preset_path_var.set(path)

    def _save_preset(self) -> None:
        target = Path(self.preset_path_var.get()).expanduser()
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            with target.open("w", encoding="utf-8") as handle:
                json.dump(
                    {
                        "schema": PRESET_SCHEMA,
                        "app_version": APP_VERSION,
                        "axis_contract": "plate xyz = Tool +Y,+Z,+X; gravity +plate-z",
                        "config": asdict(self.core.snapshot()["config"]),
                    },
                    handle,
                    indent=2,
                    ensure_ascii=False,
                )
        except Exception as exc:
            self._show_result(False, f"프리셋 저장 실패: {exc}")
            return
        self._show_result(True, f"프리셋 저장: {target}")

    def _apply_config_mapping(self, mapping: Dict[str, Any], allow_transport: bool = False) -> Tuple[bool, str]:
        current = self.core.snapshot()["config"]
        desired_dry = bool(mapping.get("dry_run", current.dry_run)) if allow_transport else current.dry_run
        desired_namespace = (
            str(mapping.get("robot_namespace", current.robot_namespace)) if allow_transport else current.robot_namespace
        )
        ordinary = dict(mapping)
        ordinary.pop("dry_run", None)
        ordinary.pop("robot_namespace", None)
        if desired_dry != current.dry_run and not desired_dry:
            if not self.backend.supports_ros:
                return False, f"실물 모드를 적용할 수 없음: {ROS_IMPORT_ERROR}"
            if not messagebox.askokcancel(
                "고급 JSON 실물 전환",
                "JSON이 dry_run=false를 요청합니다. 물리 E-STOP·TP 안전설정을 확인했습니까?",
                parent=self.root,
            ):
                return False, "실물 모드 전환 취소"
        combined = dict(ordinary)
        combined["robot_namespace"] = desired_namespace
        # Validate the complete candidate before mutating live state.
        try:
            AppConfig.from_mapping({**asdict(current), **combined, "dry_run": current.dry_run})
        except Exception as exc:
            return False, f"파라미터 오류: {exc}"
        ok, message = self.core.update_config(combined)
        if not ok:
            return ok, message
        if desired_namespace != current.robot_namespace:
            self.backend.request_namespace(desired_namespace)
            self.namespace_var.set(desired_namespace)
        if desired_dry != current.dry_run:
            transport_ok, transport_message = self.core.set_dry_run(desired_dry)
            if not transport_ok:
                return False, "일반 파라미터는 적용됐지만 transport 전환 차단: " + transport_message
            self._dry_var.set(desired_dry)
        suffix = "" if allow_transport else "; dry_run/namespace는 현재값 유지"
        return True, "전체 파라미터 적용됨; safety 승인값은 자동 복원되지 않음" + suffix

    def _load_preset(self) -> None:
        target = Path(self.preset_path_var.get()).expanduser()
        try:
            with target.open("r", encoding="utf-8") as handle:
                payload = json.load(handle)
            if not isinstance(payload, dict):
                raise ValueError("JSON root는 object여야 함")
            schema = int(payload.get("schema", 0))
            if schema != PRESET_SCHEMA:
                raise ValueError(
                    f"preset schema {schema}은 현재 {PRESET_SCHEMA}와 호환되지 않습니다. "
                    "구형 X/Y 축 값을 자동 적용하지 말고 Tool Y/Z/+X 기준으로 검토하세요"
                )
            mapping = payload.get("config", payload)
            if not isinstance(mapping, dict):
                raise ValueError("config object 없음")
        except Exception as exc:
            self._show_result(False, f"프리셋 불러오기 실패: {exc}")
            return
        ok, message = self._apply_config_mapping(mapping, allow_transport=False)
        self._show_result(ok, message)
        self._sync_config_inputs()
        self._load_config_editor()

    def _load_config_editor(self) -> None:
        if not hasattr(self, "config_text"):
            return
        self.config_text.delete("1.0", "end")
        self.config_text.insert("1.0", json.dumps(asdict(self.core.snapshot()["config"]), indent=2, ensure_ascii=False))

    def _apply_config_editor(self) -> None:
        try:
            mapping = json.loads(self.config_text.get("1.0", "end"))
            if not isinstance(mapping, dict):
                raise ValueError("JSON root는 object여야 함")
        except Exception as exc:
            self._show_result(False, f"JSON 오류: {exc}")
            return
        ok, message = self._apply_config_mapping(mapping, allow_transport=True)
        self._show_result(ok, message)
        self._sync_config_inputs()

    def _sync_config_inputs(self) -> None:
        cfg = self.core.snapshot()["config"]
        for field_name, variable in self.entry_vars.items():
            variable.set(str(getattr(cfg, field_name)))
        for field_name, variable in self.param_vars.items():
            value = getattr(cfg, field_name)
            variable.set(float(value))
            label = self.param_value_labels.get(field_name)
            if label is not None:
                label.configure(text=f"{value:d}" if isinstance(value, int) else f"{value:.4g}")
        self.namespace_var.set(cfg.robot_namespace)
        self._auto_trim_var.set(cfg.auto_trim_enabled)
        if hasattr(self, "workspace_vars"):
            for kind in ("min", "max"):
                for variable, value in zip(self.workspace_vars[kind], getattr(cfg, f"workspace_{kind}")):
                    variable.set(str(value))
        if hasattr(self, "joint_limit_vars"):
            for kind in ("min", "max"):
                for variable, value in zip(self.joint_limit_vars[kind], getattr(cfg, f"joint_{kind}")):
                    variable.set(str(value))

    @staticmethod
    def _fmt(value: float, digits: int = 2) -> str:
        return "--" if not math.isfinite(float(value)) else f"{float(value):.{digits}f}"

    def _draw_plate(self, canvas: Any, x_mm: float, y_mm: float, cfg: AppConfig, valid: bool) -> None:
        canvas.delete("all")
        width, height = max(100, canvas.winfo_width()), max(100, canvas.winfo_height())
        cx, cy = width / 2.0, height / 2.0
        radius_px = 0.42 * min(width, height)
        canvas.create_oval(cx - radius_px, cy - radius_px, cx + radius_px, cy + radius_px, fill="#f5f7fa", outline="#455a64", width=2)
        canvas.create_line(cx - radius_px, cy, cx + radius_px, cy, fill="#b0bec5")
        canvas.create_line(cx, cy - radius_px, cx, cy + radius_px, fill="#b0bec5")
        canvas.create_text(cx + radius_px - 18, cy - 10, text="Tool +Y", fill="#455a64")
        canvas.create_text(cx + 25, cy - radius_px + 10, text="Tool +Z", fill="#455a64")
        if finite([x_mm, y_mm]):
            scale = radius_px / max(cfg.plate_radius_mm, 1.0)
            px, py = cx + x_mm * scale, cy - y_mm * scale
            ball_radius = clamp(cfg.ball_radius_mm * scale, 4.0, 18.0)
            color = "#2e7d32" if valid else "#ef6c00"
            canvas.create_oval(px - ball_radius, py - ball_radius, px + ball_radius, py + ball_radius, fill=color, outline="white", width=2)

    def _draw_history(self, history: Sequence[PositionEstimate], cfg: AppConfig) -> None:
        canvas = self.history_canvas
        canvas.delete("all")
        width, height = max(100, canvas.winfo_width()), max(80, canvas.winfo_height())
        canvas.create_line(0, height / 2, width, height / 2, fill="#455a64")
        canvas.create_text(5, 5, anchor="nw", text=f"±{cfg.plate_radius_mm:.0f} mm", fill="#b0bec5")
        points = [item for item in history if finite([item.filtered_x_mm, item.filtered_y_mm])]
        if len(points) < 2:
            return
        points = points[-min(len(points), 300):]
        t0, t1 = points[0].timestamp, points[-1].timestamp
        span = max(1.0e-6, t1 - t0)
        scale_y = 0.45 * height / max(cfg.plate_radius_mm, 1.0)
        for attr, color in (("filtered_x_mm", "#ef5350"), ("filtered_y_mm", "#42a5f5")):
            coordinates: List[float] = []
            for item in points:
                coordinates.extend([
                    width * (item.timestamp - t0) / span,
                    height / 2.0 - clamp(getattr(item, attr), -cfg.plate_radius_mm, cfg.plate_radius_mm) * scale_y,
                ])
            if len(coordinates) >= 4:
                canvas.create_line(*coordinates, fill=color, width=2)

    def _refresh_events(self, events: Sequence[Tuple[float, str, str]]) -> None:
        signature = (len(events), events[-1][0] if events else -1.0)
        if signature == self._last_event_signature:
            return
        self._last_event_signature = signature
        self.event_text.configure(state="normal")
        self.event_text.delete("1.0", "end")
        for stamp, level, message in events[-200:]:
            self.event_text.insert("end", f"{stamp:12.3f} [{level:6}] {message}\n")
        self.event_text.see("end")
        self.event_text.configure(state="disabled")

    def _refresh(self) -> None:
        if self.closed:
            return
        self.backend.check_health()
        snapshot = self.core.snapshot()
        cfg, runtime = snapshot["config"], snapshot["runtime"]
        sample, estimate, output, metrics = (
            snapshot["sample"], snapshot["estimate"], snapshot["output"], snapshot["metrics"]
        )
        ros_state = "DRY" if cfg.dry_run else ("CONNECTED" if runtime.connected else "DISCONNECTED")
        self._top_status.set(
            f"ROS={ros_state} | topic={'OK' if runtime.topics_ready else 'NO'} | service={'OK' if runtime.services_ready else 'NO'} "
            f"| robot={runtime.robot_state_text} | RG2 graph={'seen' if runtime.gripper_discovered else 'unknown'} "
            f"| RG2 operator={'OK' if runtime.gripper_verified else 'NO'} "
            f"| stop={'PENDING' if runtime.stop_pending else 'settled'}({runtime.stop_settle_frames}/2) "
            f"| handoff={'WAIT' if runtime.handoff_pending else 'no'} "
            f"| E-STOP={'REQUIRED' if runtime.physical_estop_required else 'ready'} "
            f"| unresolved={runtime.unresolved_motion_requests} | source={runtime.state_source}"
        )
        self._top_rates.set(
            f"raw {runtime.raw_topic_hz:.1f} Hz / filter {runtime.effective_sample_hz:.1f} Hz / control {cfg.control_hz:.1f} Hz "
            f"| service prefix={runtime.service_prefix}"
        )
        self._confidence_text.set(f"신뢰도: {estimate.confidence_label} {estimate.confidence:.2f}")
        confidence_color = "#2e7d32" if estimate.confidence_label == "정상" else "#ef6c00" if estimate.confidence_label == "주의" else "#c62828"
        self.confidence_label.configure(bg=confidence_color)
        self.raw_value.set(
            f"Tool Y={self._fmt(estimate.raw_x_mm)} mm, Z={self._fmt(estimate.raw_y_mm)} mm"
        )
        self.filtered_value.set(
            f"Tool Y={self._fmt(estimate.filtered_x_mm)} mm, Z={self._fmt(estimate.filtered_y_mm)} mm, "
            f"v(Y,Z)=({self._fmt(estimate.velocity_x_mm_s)}, {self._fmt(estimate.velocity_y_mm_s)}) mm/s"
        )
        self._draw_plate(self.raw_canvas, estimate.raw_x_mm, estimate.raw_y_mm, cfg, estimate.valid)
        self._draw_plate(self.filtered_canvas, estimate.filtered_x_mm, estimate.filtered_y_mm, cfg, estimate.valid)
        self._draw_history(snapshot["history"], cfg)
        wrench = estimate.wrench_plate
        sample_pose = sample.tcp_pose if sample else [float("nan")] * 6
        sample_joint = sample.joint_deg if sample else [float("nan")] * 6
        self.transform_text.set(
            "Plate axes=(Tool +Y, +Z, +X normal), wrench after zero/origin shift\n"
            f"F [Tool Y, Tool Z, normal=Tool X] N = "
            f"({self._fmt(wrench[0], 3)}, {self._fmt(wrench[1], 3)}, {self._fmt(wrench[2], 3)})\n"
            f"M [about Tool Y, Tool Z, normal=Tool X] Nm = "
            f"({self._fmt(wrench[3], 5)}, {self._fmt(wrench[4], 5)}, {self._fmt(wrench[5], 5)})\n"
            f"normal/mg={estimate.normal_ratio:.3f}, residual={self._fmt(estimate.residual_nm, 5)} Nm, σ={self._fmt(estimate.sigma_mm)} mm\n"
            f"Jacobian σmin/σmax={self._fmt(sample.jacobian_ratio, 5) if sample and sample.jacobian_ratio is not None else '--'}, "
            f"vendor singularity={self._fmt(sample.singularity, 3) if sample and sample.singularity is not None else '--'}\n"
            f"valid={estimate.valid}, ball={estimate.ball_present}, reason={estimate.reason}\n"
            f"TCP BASE [mm, ZYZ deg] = {[round(value, 3) for value in sample_pose]}\n"
            f"Joint [deg] = {[round(value, 3) for value in sample_joint]}"
        )
        self.control_text.set(
            f"mode={output.mode}, auto={runtime.auto_balance}, baseline={runtime.baseline_motion_kind or '--'}, "
            f"stop_pending={runtime.stop_pending}, stop_ack={runtime.stop_acknowledged}, "
            f"alter_disable_pending={runtime.alter_disable_pending}\n"
            f"d(Tool Y,Z)=({output.translation_x_mm:.3f}, {output.translation_y_mm:.3f}) mm, "
            f"v(Y,Z)=({output.translation_vx_mm_s:.3f}, {output.translation_vy_mm_s:.3f}) mm/s\n"
            f"a(Y,Z)=({output.translation_ax_mm_s2:.3f}, {output.translation_ay_mm_s2:.3f}) mm/s², "
            f"tilt about Tool Y/Z=({output.tilt_rx_deg:.4f}, {output.tilt_ry_deg:.4f}) deg\n"
            f"error={self._fmt(metrics.current_error_mm)} mm, RMSE={self._fmt(metrics.rmse_mm)} mm, "
            f"peak error={metrics.overshoot_mm:.2f} mm\n"
            f"settled={metrics.settled}, settling={self._fmt(metrics.settling_time_s)} s, "
            f"best trim=({metrics.best_trim[0]:.4f}, {metrics.best_trim[1]:.4f}) deg"
        )
        if hasattr(self, "live_output_text"):
            self.live_output_text.set(self.control_text.get())
        self.task_current.set("current: " + ", ".join(self._fmt(value, 3) for value in sample_pose))
        self.joint_current.set("current: " + ", ".join(self._fmt(value, 3) for value in sample_joint))
        self.zero_status.set(
            f"Zero={'DONE' if runtime.zeroed else 'NO'} | collecting={runtime.zeroing} {100.0 * runtime.zeroing_progress:.1f}%"
        )
        self.validation_status.set(f"real auto feasibility: {runtime.validation_status}")
        details = "\n".join(f"{key}: {value}" for key, value in snapshot["graph_details"].items())
        self.graph_status.set(details or "ROS graph 대기")
        self._refresh_events(snapshot["events"])
        self._dry_var.set(cfg.dry_run)
        self._tracking_var.set(runtime.tracking_enabled)
        self._auto_var.set(runtime.auto_balance)
        self._auto_trim_var.set(cfg.auto_trim_enabled)
        for name, variable in self.approval_vars.items():
            if hasattr(runtime, name):
                variable.set(bool(getattr(runtime, name)))
        if runtime.physical_estop_required:
            self._status_message.set("CRITICAL: 물리 E-stop으로 로봇 정지를 확인하세요")
        elif runtime.stop_pending:
            self._status_message.set(
                "MoveStop/STANDBY/DisableAlter 정착 대기"
                f" (unresolved={runtime.unresolved_motion_requests})"
            )
        elif runtime.fault_latched:
            self._status_message.set("FAULT LATCHED: " + runtime.fault_message)
        elif runtime.software_stop_latched:
            self._status_message.set("소프트웨어 정지 latch; 원인 확인 후 수동 해제")
        else:
            self._status_message.set(runtime.last_event)
        self._after_id = self.root.after(100, self._refresh)

    def close(self) -> None:
        if self.closed or self._closing:
            return
        self._closing = True
        cfg = self.core.snapshot()["config"]
        self._close_deadline = time.monotonic() + max(
            3.0, min(10.0, 2.0 * cfg.service_timeout_s + cfg.comm_timeout_s + 1.0)
        )
        self.backend.request_shutdown_stop()
        self._status_message.set("종료 대기: MoveStop 응답·신규 STANDBY·DisableAlter 확인 중")
        self.root.after(50, self._poll_close_stop)

    def _poll_close_stop(self) -> None:
        if self.closed or not self._closing:
            return
        if self.backend.shutdown_stop_confirmed():
            self._finish_close()
            return
        if time.monotonic() < self._close_deadline:
            self.root.after(50, self._poll_close_stop)
            return
        force = messagebox.askyesno(
            "정지 확인 실패",
            "MoveStop 응답, 신규 STANDBY, DisableAlterMotion 완료를 확인하지 못했습니다.\n\n"
            "물리 E-STOP을 누르고 로봇이 완전히 정지했는지 확인하십시오.\n"
            "'예'는 안전 정지를 보장하지 못한 채 모니터링을 강제 종료합니다.\n"
            "'아니오'는 GUI와 ROS 모니터링을 계속 유지합니다.",
            parent=self.root,
        )
        if force:
            self._finish_close()
        else:
            self._closing = False
            self._status_message.set("종료 보류: 물리 E-STOP/컨트롤러 상태를 확인하세요")

    def _finish_close(self) -> None:
        self.closed = True
        if self._after_id is not None:
            try:
                self.root.after_cancel(self._after_id)
            except Exception:
                pass
        self._status_message.set("종료 중: ROS executor·CSV writer 정리")
        self.root.update_idletasks()
        self.backend.finalize_shutdown()
        self.root.destroy()


def _matrix_error(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> float:
    return max(abs(float(a[row][column]) - float(b[row][column])) for row in range(3) for column in range(3))


def run_self_test() -> int:
    """Deterministic, ROS/display-free checks for the safety-critical math."""
    checks: List[Tuple[str, Callable[[], None]]] = []

    def check(name: str) -> Callable[[Callable[[], None]], Callable[[], None]]:
        def register(function: Callable[[], None]) -> Callable[[], None]:
            checks.append((name, function))
            return function
        return register

    @check("Doosan ZYZ round-trip, including singular representations")
    def _test_zyz() -> None:
        cases = ([12.0, 35.0, -48.0], [175.0, 0.0, -130.0], [42.0, 180.0, 15.0], [-170.0, 1.0, 169.0])
        for angles in cases:
            matrix = zyz_matrix(*angles)
            recovered = matrix_to_zyz_near(matrix, angles)
            assert _matrix_error(matrix, zyz_matrix(*recovered)) < 1.0e-8, (angles, recovered)
        for angles in ([2.0, -1.5, 0.7], [35.0, 89.0, -20.0], [-8.0, -42.0, 175.0]):
            matrix = fixed_rpy_matrix(*angles)
            recovered = matrix_to_fixed_rpy_near(matrix, angles)
            assert _matrix_error(matrix, fixed_rpy_matrix(*recovered)) < 1.0e-8, (angles, recovered)

    @check("Jacobian singular-value ratio detects rank loss")
    def _test_jacobian_ratio() -> None:
        identity = [1.0 if row == column else 0.0 for row in range(6) for column in range(6)]
        # First three rows are translational and converted mm→m; express an
        # identity in consistent source units for a ratio of one.
        for row in range(3):
            identity[6 * row + row] = 1000.0
        ratio = jacobian_singular_ratio(identity)
        assert ratio is not None and abs(ratio - 1.0) < 1.0e-8, ratio
        singular = list(identity)
        singular[35] = 0.0
        assert jacobian_singular_ratio(singular) == 0.0

    @check("installed Tool Y/Z/+X plate frame and gravity tilt signs")
    def _test_installed_plate_axes() -> None:
        cfg = AppConfig()
        r_tcp_plate = fixed_rpy_matrix(
            cfg.plate_roll_deg, cfg.plate_pitch_deg, cfg.plate_yaw_deg
        )
        expected = [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]
        assert _matrix_error(r_tcp_plate, expected) < 1.0e-12, r_tcp_plate

        # Tool force +X at (Tool Y, Tool Z)=(+60,-35) mm.
        force_tool = [2.0, 0.0, 0.0]
        moment_tool = cross([0.0, 0.060, -0.035], force_tool)
        sample = RobotSample(
            timestamp=time.monotonic(),
            joint_deg=[0.0] * 6,
            joint_vel_deg_s=[0.0] * 6,
            tcp_pose=[0.0] * 6,
            tcp_vel=[0.0] * 6,
            wrench=force_tool + moment_tool,
            rotation_base_tcp=identity3(),
            robot_state=1,
            singularity=0.2,
            source="simulation",
        )
        wrench_plate = WrenchPositionEstimator().transform_wrench(sample, cfg)
        fx, fy, f_normal, m_about_y, m_about_z, m_normal = wrench_plate
        tool_y_m = (cfg.surface_z_mm / 1000.0 * fx - m_about_z) / f_normal
        tool_z_m = (m_about_y + cfg.surface_z_mm / 1000.0 * fy) / f_normal
        assert abs(1000.0 * tool_y_m - 60.0) < 1.0e-9
        assert abs(1000.0 * tool_z_m + 35.0) < 1.0e-9
        assert abs(m_normal - (tool_y_m * fy - tool_z_m * fx)) < 1.0e-12
        assert effective_slope_to_plate_tilt(1.0, -2.0) == [-2.0, -1.0]
        assert plate_tilt_to_effective_slope(-2.0, -1.0) == [1.0, -2.0]

        # Keep gravity fixed in BASE while changing TCP attitude.  Rotating
        # both r and M back through the live attitude must preserve Tool Y/Z.
        for r_base_tcp in (
            rot_y(math.radians(-90.0)),
            mat_mul(rot_z(math.radians(37.0)), rot_y(math.radians(-78.0))),
        ):
            r_base_plate = mat_mul(r_base_tcp, r_tcp_plate)
            contact_base = mat_vec(r_base_plate, [0.060, -0.035, 0.0])
            force_base = [0.0, 0.0, 2.0]
            pose_sample = copy.deepcopy(sample)
            pose_sample.rotation_base_tcp = r_base_tcp
            pose_sample.wrench = force_base + cross(contact_base, force_base)
            transformed = WrenchPositionEstimator().transform_wrench(pose_sample, cfg)
            pfx, pfy, pfn, pmy, pmz, _pmn = transformed
            recovered_y = -pmz / pfn
            recovered_z = pmy / pfn
            assert abs(recovered_y - 0.060) < 1.0e-10, transformed
            assert abs(recovered_z + 0.035) < 1.0e-10, transformed

        validation = ValidationManager()

        def capture(y: float, z: float) -> Dict[str, float]:
            return {"y": y, "z": z, "sy": 0.5, "sz": 0.5, "normal": 1.0}

        validation.captures = {
            "center": capture(0.0, 0.0),
            "plus_y": capture(60.0, 0.0),
            "minus_y": capture(-60.0, 0.0),
            "plus_z": capture(0.0, 60.0),
            "minus_z": capture(0.0, -60.0),
        }
        assert validation._evaluate(cfg)[0]
        validation.captures["minus_z"] = capture(0.0, 60.0)
        assert not validation._evaluate(cfg)[0]

    @check("wrench contact-point sign, TCP offset, zero, and pose invariance")
    def _test_estimator() -> None:
        cfg = AppConfig(
            dry_run=True,
            sample_hz=50.0,
            zero_samples=20,
            tcp_to_plate_x_mm=28.0,
            tcp_to_plate_y_mm=-16.0,
            tcp_to_plate_z_mm=72.0,
            deadzone_mm=0.0,
            median_window=3,
            lpf_cutoff_hz=15.0,
        )
        cfg.normalize()
        simulator, estimator = DryRunSimulator(), WrenchPositionEstimator()
        output = ControlOutput()
        estimator.begin_zero()
        start = time.monotonic()
        for index in range(30):
            sample = simulator.make_sample(start + 0.02 * index, output, cfg)
            estimator.process(sample, cfg, False)
        assert estimator.zeroed
        simulator.place_ball(43.0, -27.0, cfg)
        estimate = PositionEstimate()
        for index in range(80):
            sample = simulator.make_sample(start + 1.0 + 0.02 * index, output, cfg)
            estimate = estimator.process(sample, cfg, False)
        assert estimate.valid, estimate.reason
        assert abs(estimate.filtered_x_mm - 43.0) < 1.5, estimate.filtered_x_mm
        assert abs(estimate.filtered_y_mm + 27.0) < 1.5, estimate.filtered_y_mm
        simulator.nominal_pose = [310.0, -220.0, 610.0, 127.0, 63.0, -81.0]
        for index in range(80):
            sample = simulator.make_sample(start + 3.0 + 0.02 * index, output, cfg)
            estimate = estimator.process(sample, cfg, False)
        assert estimate.valid, estimate.reason
        assert abs(estimate.filtered_x_mm - 43.0) < 1.8, estimate.filtered_x_mm
        assert abs(estimate.filtered_y_mm + 27.0) < 1.8, estimate.filtered_y_mm
        simulator.place_ball(-52.0, 31.0, cfg)
        for index in range(80):
            sample = simulator.make_sample(start + 5.0 + 0.02 * index, output, cfg)
            estimate = estimator.process(sample, cfg, False)
        assert estimate.valid, "deliberate reacquisition stayed outlier-locked"
        assert abs(estimate.filtered_x_mm + 52.0) < 1.8, estimate.filtered_x_mm
        assert abs(estimate.filtered_y_mm - 31.0) < 1.8, estimate.filtered_y_mm

    @check("Tool Y/Z motion composes into BASE MoveL and Alter axes")
    def _test_plate_local_motion_composition() -> None:
        cfg = AppConfig()
        r_tcp_plate = WrenchPositionEstimator.plate_rotation(cfg)
        identity_output = ControlOutput(
            translation_x_mm=12.0,
            translation_y_mm=-8.0,
            tilt_rx_deg=0.7,
        )
        identity_pose = [0.0] * 6
        composed = compose_corrected_pose(identity_pose, identity_output, cfg)
        assert norm(vsub(composed[:3], [0.0, 12.0, -8.0])) < 1.0e-10, composed
        assert _matrix_error(
            zyz_matrix(*composed[3:6]), rot_y(math.radians(0.7))
        ) < 1.0e-10

        arbitrary_pose = [310.0, -220.0, 610.0, 127.0, 63.0, -81.0]
        output = ControlOutput(
            translation_x_mm=17.0,
            translation_y_mm=-11.0,
            tilt_rx_deg=0.6,
            tilt_ry_deg=-0.4,
        )
        r_base_tcp = zyz_matrix(*arbitrary_pose[3:6])
        r_base_plate = mat_mul(r_base_tcp, r_tcp_plate)
        expected_translation = mat_vec(r_base_plate, [17.0, -11.0, 0.0])
        expected_delta_plate = fixed_rpy_matrix(0.6, -0.4, 0.0)
        expected_pose_rotation = mat_mul(
            mat_mul(r_base_plate, expected_delta_plate), transpose(r_tcp_plate)
        )
        composed = compose_corrected_pose(arbitrary_pose, output, cfg)
        assert norm(vsub(composed[:3], vadd(arbitrary_pose[:3], expected_translation))) < 1.0e-9
        assert _matrix_error(zyz_matrix(*composed[3:6]), expected_pose_rotation) < 1.0e-10

        sample = RobotSample(
            timestamp=time.monotonic(),
            joint_deg=[0.0] * 6,
            joint_vel_deg_s=[0.0] * 6,
            tcp_pose=list(arbitrary_pose),
            tcp_vel=[0.0] * 6,
            wrench=[0.0] * 6,
            rotation_base_tcp=r_base_tcp,
            robot_state=1,
            singularity=0.2,
            source="simulation",
        )
        alter = control_to_base_alter(sample, output, cfg)
        expected_alter_rotation = mat_mul(
            mat_mul(r_base_plate, expected_delta_plate), transpose(r_base_plate)
        )
        assert norm(vsub(alter[:3], expected_translation)) < 1.0e-9
        assert _matrix_error(
            fixed_rpy_matrix(*alter[3:6]), expected_alter_rotation
        ) < 1.0e-10

    @check("translation-first controller signs and all output bounds")
    def _test_controller() -> None:
        cfg = AppConfig()
        cfg.normalize()
        controller = TranslationTiltController()
        estimate = PositionEstimate(
            timestamp=time.monotonic(),
            filtered_x_mm=50.0,
            filtered_y_mm=-35.0,
            velocity_x_mm_s=0.0,
            velocity_y_mm_s=0.0,
            confidence=1.0,
            valid=True,
        )
        output = ControlOutput()
        dt = 1.0 / cfg.control_hz
        previous_velocity = [0.0, 0.0]
        previous_acceleration = [0.0, 0.0]
        previous_tilt = [0.0, 0.0]
        previous_tilt_velocity = [0.0, 0.0]
        for index in range(300):
            estimate.timestamp += 1.0 / cfg.control_hz
            output = controller.compute(estimate, cfg, dt)
            position = [output.translation_x_mm, output.translation_y_mm]
            velocity = [output.translation_vx_mm_s, output.translation_vy_mm_s]
            acceleration = vscale(vsub(velocity, previous_velocity), 1.0 / dt)
            tilt = [output.tilt_rx_deg, output.tilt_ry_deg]
            tilt_velocity = vscale(vsub(tilt, previous_tilt), 1.0 / dt)
            tilt_acceleration = vscale(vsub(tilt_velocity, previous_tilt_velocity), 1.0 / dt)
            assert norm(position) <= cfg.max_translation_mm + 1.0e-8
            assert norm(velocity) <= cfg.max_translation_speed_mm_s + 1.0e-8
            assert norm(acceleration) <= cfg.max_translation_acc_mm_s2 + 1.0e-7
            assert norm([output.translation_ax_mm_s2, output.translation_ay_mm_s2]) <= (
                cfg.max_translation_acc_mm_s2 + 1.0e-7
            )
            assert norm(tilt) <= cfg.max_tilt_deg + 1.0e-8
            assert norm(tilt_velocity) <= cfg.max_tilt_rate_deg_s + 1.0e-7
            assert norm(tilt_acceleration) <= cfg.max_tilt_acc_deg_s2 + 1.0e-6
            if index > 0:
                jerk = norm(vsub(acceleration, previous_acceleration)) / dt
                assert jerk <= cfg.max_translation_jerk_mm_s3 + 1.0e-5
            previous_velocity = velocity
            previous_acceleration = acceleration
            previous_tilt = tilt
            previous_tilt_velocity = tilt_velocity
        assert output.translation_x_mm > 0.0  # plate Tool +Y motion drives relative ball toward -Y
        assert output.translation_y_mm < 0.0
        assert output.tilt_ry_deg > 0.0  # +R about Tool Z gives ball acceleration toward Tool -Y
        assert output.tilt_rx_deg > 0.0  # +R about Tool Y gives ball acceleration toward Tool +Z

        # Regression for diagonal speed saturation: post-integration speed
        # projection used to preserve acceleration but snap jerk.  Exercise a
        # valid low-speed GUI configuration with rapidly rotating error input.
        stress_cfg = AppConfig(
            control_hz=5.0,
            max_translation_mm=24.2345,
            max_translation_speed_mm_s=9.8431,
            max_translation_acc_mm_s2=51.4961,
            max_translation_jerk_mm_s3=177.0542,
        )
        stress_cfg.normalize()
        stress_controller = TranslationTiltController()
        stress_estimate = PositionEstimate(timestamp=time.monotonic(), confidence=1.0, valid=True)
        stress_dt = 1.0 / stress_cfg.control_hz
        stress_velocity = [0.0, 0.0]
        stress_acceleration = [0.0, 0.0]
        random_source = random.Random(2307)
        for _index in range(800):
            stress_estimate.timestamp += stress_dt
            stress_estimate.filtered_x_mm = random_source.uniform(-500.0, 500.0)
            stress_estimate.filtered_y_mm = random_source.uniform(-500.0, 500.0)
            stress_estimate.velocity_x_mm_s = random_source.uniform(-300.0, 300.0)
            stress_estimate.velocity_y_mm_s = random_source.uniform(-300.0, 300.0)
            stress_output = stress_controller.compute(stress_estimate, stress_cfg, stress_dt)
            next_velocity = [
                stress_output.translation_vx_mm_s,
                stress_output.translation_vy_mm_s,
            ]
            next_acceleration = vscale(vsub(next_velocity, stress_velocity), 1.0 / stress_dt)
            assert norm(next_velocity) <= stress_cfg.max_translation_speed_mm_s + 1.0e-8
            assert norm(next_acceleration) <= stress_cfg.max_translation_acc_mm_s2 + 1.0e-7
            assert norm(vsub(next_acceleration, stress_acceleration)) / stress_dt <= (
                stress_cfg.max_translation_jerk_mm_s3 + 1.0e-5
            )
            stress_velocity, stress_acceleration = next_velocity, next_acceleration

        # Timer jitter is not a trajectory-time input: AlterMotion executes at
        # its configured n*100 ms path period, while BalancerCore faults on a
        # materially missed real cycle.  Vary the caller argument to guard the
        # fixed-discrete-period contract and its jerk invariant.
        jitter_controller = TranslationTiltController()
        jitter_estimate = PositionEstimate(timestamp=time.monotonic(), confidence=1.0, valid=True)
        jitter_velocity = [0.0, 0.0]
        jitter_acceleration = [0.0, 0.0]
        for _index in range(500):
            jitter_estimate.timestamp += stress_dt
            jitter_estimate.filtered_x_mm = random_source.uniform(-500.0, 500.0)
            jitter_estimate.filtered_y_mm = random_source.uniform(-500.0, 500.0)
            jitter_estimate.velocity_x_mm_s = random_source.uniform(-300.0, 300.0)
            jitter_estimate.velocity_y_mm_s = random_source.uniform(-300.0, 300.0)
            caller_dt = random_source.uniform(0.25 * stress_dt, 1.75 * stress_dt)
            jitter_output = jitter_controller.compute(jitter_estimate, stress_cfg, caller_dt)
            next_velocity = [
                jitter_output.translation_vx_mm_s,
                jitter_output.translation_vy_mm_s,
            ]
            next_acceleration = vscale(vsub(next_velocity, jitter_velocity), 1.0 / stress_dt)
            assert norm(next_velocity) <= stress_cfg.max_translation_speed_mm_s + 1.0e-8
            assert norm(next_acceleration) <= stress_cfg.max_translation_acc_mm_s2 + 1.0e-7
            assert norm(vsub(next_acceleration, jitter_acceleration)) / stress_dt <= (
                stress_cfg.max_translation_jerk_mm_s3 + 1.0e-5
            )
            jitter_velocity, jitter_acceleration = next_velocity, next_acceleration

    @check("preprocessing downsampling is independent of raw callback rate")
    def _test_downsampling() -> None:
        cfg = AppConfig(dry_run=False, sample_hz=10.0)
        core = BalancerCore(cfg)
        simulator = DryRunSimulator()
        start = time.monotonic()
        for index in range(101):
            sample = simulator.make_sample(start + 0.01 * index, ControlOutput(), cfg)
            sample.trusted_rt = True
            core.ingest_sample(sample)
        processed = len(core._processed_times)
        assert 10 <= processed <= 12, processed
        assert core.runtime.raw_topic_hz > 90.0
        assert 9.0 <= core.runtime.effective_sample_hz <= 11.0

    @check("AlterMotion control rate is quantized to n times 100 ms")
    def _test_control_rate_quantization() -> None:
        cfg = AppConfig(control_hz=7.0)
        cfg.normalize()
        assert cfg.control_hz == 5.0
        cfg = AppConfig(control_hz=4.2)
        cfg.normalize()
        assert abs(cfg.control_hz - (10.0 / 3.0)) < 1.0e-12
        cfg = AppConfig(control_hz=3.0)
        cfg.normalize()
        assert cfg.control_hz == 2.5
        cfg = AppConfig(control_hz=2.0)
        cfg.normalize()
        assert cfg.control_hz == 2.0

    @check("full-rate raw ball and total-motion gates bypass filter downsampling")
    def _test_full_rate_safety_gates() -> None:
        cfg = AppConfig(dry_run=False, sample_hz=10.0, raw_safety_grace_s=0.10)
        core = BalancerCore(cfg)
        simulator = DryRunSimulator()
        core.estimator.zeroed = True
        core.estimator.baseline = [0.0] * 6
        core.runtime.auto_balance = True
        start = time.monotonic()
        for index in range(15):
            sample = simulator.make_sample(start + 0.01 * index, ControlOutput(), cfg)
            core.ingest_sample(sample)
        assert core.runtime.fault_latched
        assert not core.runtime.auto_balance

        motion_core = BalancerCore(cfg)
        motion_core.runtime.manual_motion_active = True
        sample = simulator.make_sample(start + 1.0, ControlOutput(), cfg)
        sample.tcp_vel[:3] = [0.8 * cfg.max_tcp_linear_speed_mm_s] * 3
        motion_core.ingest_sample(sample)
        assert motion_core.runtime.fault_latched
        assert not motion_core.runtime.manual_motion_active

        joint_core = BalancerCore(cfg)
        joint_core.runtime.manual_motion_active = True
        first = simulator.make_sample(start + 2.0, ControlOutput(), cfg)
        second = simulator.make_sample(start + 2.01, ControlOutput(), cfg)
        second.joint_vel_deg_s[0] = 2.0 * cfg.max_observed_joint_acc_deg_s2 * 0.01
        joint_core.ingest_sample(first)
        joint_core.ingest_sample(second)
        assert joint_core.runtime.fault_latched

        cadence_core = BalancerCore(cfg)
        cadence_core.runtime.manual_motion_active = True
        cadence_core.ingest_sample(simulator.make_sample(start + 3.0, ControlOutput(), cfg))
        cadence_core.ingest_sample(simulator.make_sample(start + 3.21, ControlOutput(), cfg))
        assert cadence_core.runtime.fault_latched

    @check("transport loss invalidates physical assumptions exactly once")
    def _test_transport_loss_invalidation() -> None:
        core = BalancerCore(AppConfig(dry_run=False))
        core.runtime.connected_requested = True
        core.runtime.topics_ready = True
        core.estimator.zeroed = True
        core.runtime.zeroed = True
        core.runtime.validation_passed = True
        core.runtime.home_confirmed = True
        for approval in (
            "physical_estop_verified", "controller_safety_verified", "geometry_verified", "gripper_verified"
        ):
            setattr(core.runtime, approval, True)
        core.handle_transport_loss("test disconnect")
        command_count = len(core.outgoing)
        core.handle_transport_loss("same stale epoch")
        assert len(core.outgoing) == command_count
        assert not core.runtime.zeroed and not core.runtime.validation_passed
        assert not core.runtime.home_confirmed and not core.runtime.geometry_verified
        legacy = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), core.config)
        legacy.source = "legacy monitor"
        legacy.trusted_rt = False
        core.ingest_sample(legacy)
        assert not core.runtime.connected and core._transport_loss_handled
        core.runtime.topics_ready = True
        core.runtime.rt_publishers_unique = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        legacy.timestamp = time.monotonic()
        core.ingest_sample(legacy)
        assert not core.runtime.connected and core._transport_loss_handled
        core.runtime.rt_publishers_unique = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        resumed = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), core.config)
        resumed.trusted_rt = True
        core.ingest_sample(resumed)
        assert core.runtime.connected and not core._transport_loss_handled

    @check("absolute RT graph is bound to one controller endpoint fingerprint")
    def _test_rt_endpoint_fingerprint() -> None:
        class Endpoint:
            def __init__(self, key_index: int, node_name: str = "dsr_controller2") -> None:
                self.node_name = node_name
                self.node_namespace = "/dsr01"
                self.topic_type = "std_msgs/msg/Float32MultiArray"
                self.endpoint_gid = [key_index + 1] + [0] * 23

        endpoints = {
            key: [Endpoint(index)]
            for index, key in enumerate(DoosanBallBalancerNode.RT_KEYS)
        }
        valid, fingerprint, identity = DoosanBallBalancerNode._verified_rt_endpoint_fingerprint(
            endpoints, "std_msgs/msg/Float32MultiArray", "/dsr01"
        )
        assert valid and len(fingerprint) == len(DoosanBallBalancerNode.RT_KEYS)
        assert identity == "/dsr01/dsr_controller2"
        duplicate = dict(endpoints)
        duplicate[DoosanBallBalancerNode.RT_KEYS[0]] = [Endpoint(0), Endpoint(99)]
        assert not DoosanBallBalancerNode._verified_rt_endpoint_fingerprint(
            duplicate, "std_msgs/msg/Float32MultiArray", "/dsr01"
        )[0]
        mixed = dict(endpoints)
        mixed[DoosanBallBalancerNode.RT_KEYS[-1]] = [Endpoint(7, "other_controller")]
        assert not DoosanBallBalancerNode._verified_rt_endpoint_fingerprint(
            mixed, "std_msgs/msg/Float32MultiArray", "/dsr01"
        )[0]
        wrong_namespace = {
            key: [Endpoint(index)]
            for index, key in enumerate(DoosanBallBalancerNode.RT_KEYS)
        }
        for endpoint_group in wrong_namespace.values():
            endpoint_group[0].node_namespace = "/dsr02"
        assert not DoosanBallBalancerNode._verified_rt_endpoint_fingerprint(
            wrong_namespace, "std_msgs/msg/Float32MultiArray", "/dsr01"
        )[0]

    @check("legacy RobotState is monitor-only for zero, validation, and Home")
    def _test_legacy_authority_boundary() -> None:
        cfg = AppConfig(dry_run=False, zero_samples=20)
        core = BalancerCore(cfg)
        legacy = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), cfg)
        legacy.robot_state = 1
        legacy.source = "legacy RobotState"
        legacy.trusted_rt = False
        core.sample = legacy
        core.runtime.topics_ready = True
        core.runtime.rt_publishers_unique = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        assert not core.request_zero()[0]
        assert not core.capture_home()[0]
        assert not core.capture_validation("center")[0]
        core.estimator.begin_zero()
        for _index in range(30):
            legacy.timestamp = time.monotonic()
            core.ingest_sample(copy.deepcopy(legacy))
        assert not core.estimator.zeroed
        assert not core.position_history
        trusted = copy.deepcopy(legacy)
        trusted.timestamp = time.monotonic()
        trusted.trusted_rt = True
        trusted.source = "RT selected topics"
        core.sample = trusted
        core.runtime.connected = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        assert core.request_zero()[0]

    @check("CSV logging uses a background writer and closes cleanly")
    def _test_csv_writer() -> None:
        cfg = AppConfig()
        sample = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), cfg)
        logger = CsvDataLogger()
        with tempfile.TemporaryDirectory(prefix="ball-balancer-test-") as directory:
            path = Path(directory) / "sample.csv"
            logger.start(str(path))
            logger.write(sample, PositionEstimate(), ControlOutput(), "test")
            logger.stop()
            assert not logger.pop_error()
            rows = path.read_text(encoding="utf-8").splitlines()
            assert len(rows) == 2 and rows[0].startswith("monotonic_s,")

    @check("ROS executor callback failure latches Stop and keeps supervision alive")
    def _test_executor_supervision() -> None:
        core = BalancerCore(AppConfig(dry_run=False))
        backend = object.__new__(ApplicationBackend)
        backend.core = core
        backend._stop_event = threading.Event()
        backend._ros_failure_lock = threading.Lock()
        backend._ros_failure_reason = ""
        backend._ros_spin_heartbeat = time.monotonic()
        backend._ros_context_is_ok = lambda: True
        backend.supports_ros = True
        backend.thread = None

        class FakeNode:
            def __init__(self) -> None:
                self.dispatches = 0

            def _handle_commands(self) -> None:
                self.dispatches += 1

        class FakeExecutor:
            def __init__(self) -> None:
                self.calls = 0

            def spin_once(self, timeout_sec: float) -> None:
                assert timeout_sec == 0.10
                self.calls += 1
                if self.calls == 1:
                    raise RuntimeError("callback exploded")
                backend._stop_event.set()

        backend.node = FakeNode()
        backend.executor = FakeExecutor()
        backend._ros_spin_supervised()
        assert "callback exploded" in backend._ros_failure_reason
        assert core.runtime.stop_pending and core.runtime.physical_estop_required
        assert core.runtime.executor_failure_latched
        assert backend.node.dispatches == 1
        assert backend.executor.calls == 2
        core.runtime.stop_pending = False
        core.runtime.alter_disable_pending = False
        core.runtime.physical_estop_verified = True
        ok, message = core.clear_fault()
        assert not ok and "재시작" in message

        dry_core = BalancerCore(AppConfig(dry_run=True))
        dry_backend = object.__new__(ApplicationBackend)
        dry_backend.core = dry_core
        dry_backend._ros_failure_lock = threading.Lock()
        dry_backend._ros_failure_reason = ""
        dry_backend.node = FakeNode()
        dry_backend._latch_ros_executor_failure(RuntimeError("dry callback exploded"))
        assert dry_core.runtime.executor_failure_latched
        assert not dry_core.runtime.physical_estop_required
        assert not dry_core.runtime.stop_pending
        assert not dry_core.drain_commands()
        assert dry_backend.node.dispatches == 0

    @check("dry-run zero, ball-loss fault latch, and stop command")
    def _test_failsafe() -> None:
        cfg = AppConfig(dry_run=True, sample_hz=50.0, control_hz=10.0, zero_samples=20, invalid_grace_samples=3)
        core = BalancerCore(cfg)
        start = time.monotonic()
        core.tick(start)
        ok, reason = core.request_zero()
        assert ok, reason
        for index in range(1, 35):
            core.tick(start + index * 0.02)
        assert core.estimator.zeroed
        core.simulation_place_ball(35.0, -20.0)
        for index in range(35, 100):
            core.tick(start + index * 0.02)
        assert core.estimate.valid, core.estimate.reason
        ok, reason = core.set_auto_balance(True)
        assert ok, reason
        core.simulation_remove_ball()
        for index in range(100, 120):
            core.tick(start + index * 0.02)
        assert core.runtime.fault_latched
        assert not core.runtime.auto_balance
        assert any(command.get("type") == "stop" for command in core.drain_commands())

    @check("Home cannot race a queued stop")
    def _test_home_ordering() -> None:
        core = BalancerCore(AppConfig(dry_run=True))
        core.tick(time.monotonic())
        core.runtime.home_confirmed = True
        core.runtime.auto_balance = True
        ok, _message = core.go_home()
        commands = core.drain_commands()
        assert not ok
        assert any(command.get("type") == "stop" for command in commands)
        assert not any(command.get("type", "").startswith("move_joint") for command in commands)

    @check("real manual motion lifecycle and namespace invalidation")
    def _test_manual_lifecycle() -> None:
        cfg = AppConfig(dry_run=False)
        core = BalancerCore(cfg)
        sample = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), cfg)
        sample.robot_state = 1
        sample.jacobian_ratio = 0.2
        sample.trusted_rt = True
        core.sample = sample
        core.runtime.connected_requested = True
        core.runtime.connected = True
        core.runtime.topics_ready = True
        core.runtime.rt_publishers_unique = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        core.runtime.services_ready = True
        for approval in (
            "physical_estop_verified", "controller_safety_verified", "geometry_verified", "gripper_verified"
        ):
            setattr(core.runtime, approval, True)
        ok, reason = core.request_task_move([455.0, 0.0, 500.0, 0.0, 0.0, 0.0])
        assert ok, reason
        assert core.runtime.manual_motion_active
        assert any(command.get("type") == "move_line" for command in core.drain_commands())
        core.manual_motion_complete()
        assert not core.runtime.manual_motion_active
        core._last_kinematic_sample = (
            time.monotonic() - 1.0,
            [0.0] * 3,
            [0.0] * 3,
            [0.0] * 6,
        )
        ok, reason = core.request_joint_move([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
        assert ok, reason
        assert core._last_kinematic_sample is None
        moving = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), cfg)
        moving.robot_state = 2
        moving.jacobian_ratio = 0.2
        moving.trusted_rt = True
        core.ingest_sample(moving)
        assert not core.runtime.fault_latched
        core.manual_motion_complete()
        core.drain_commands()
        standby = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), cfg)
        standby.robot_state = 1
        standby.jacobian_ratio = 0.2
        standby.trusted_rt = True
        core.sample = standby
        core.estimator.zeroed = True
        core.runtime.zeroed = True
        core.runtime.validation_passed = True
        ok, reason = core.update_config({"robot_namespace": "second_robot"})
        assert ok, reason
        assert core.sample is None and not core.runtime.zeroed and not core.runtime.validation_passed
        assert not core.runtime.physical_estop_verified and not core.runtime.geometry_verified

    @check("real MoveStop blocks new motion until response and fresh STANDBY")
    def _test_stop_settlement() -> None:
        cfg = AppConfig(dry_run=False)
        core = BalancerCore(cfg)
        simulator = DryRunSimulator()
        sample = simulator.make_sample(time.monotonic(), ControlOutput(), cfg)
        sample.robot_state = 1
        sample.jacobian_ratio = 0.2
        sample.trusted_rt = True
        core.sample = sample
        core.runtime.connected_requested = True
        core.runtime.connected = True
        core.runtime.topics_ready = True
        core.runtime.rt_publishers_unique = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        core.runtime.services_ready = True
        for approval in (
            "physical_estop_verified", "controller_safety_verified", "geometry_verified", "gripper_verified"
        ):
            setattr(core.runtime, approval, True)
        core.software_stop()
        assert core.runtime.stop_pending
        assert not core.request_zero()[0]
        assert not core.capture_home()[0]
        assert not core.capture_validation("center")[0]
        assert not core.clear_fault()[0]
        assert not core.request_joint_move([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])[0]
        stop_request_id = core.runtime.stop_request_id
        core.mark_stop_acknowledged(stop_request_id - 1)
        assert not core.runtime.stop_acknowledged
        core.mark_stop_acknowledged(stop_request_id)
        disable_request_id = core.runtime.alter_disable_request_id
        core.mark_alter_disabled(disable_request_id - 1)
        assert core.runtime.alter_disable_pending
        core.mark_alter_disabled(disable_request_id)
        # The STANDBY frame captured before the stop acknowledgement cannot
        # settle the token even though its state value is 1.
        assert not core.settle_stop_if_standby()
        fresh = simulator.make_sample(time.monotonic(), ControlOutput(), cfg)
        fresh.robot_state = 1
        fresh.jacobian_ratio = 0.2
        fresh.trusted_rt = True
        core.sample = fresh
        core.mark_motion_request_timed_out()
        assert not core.settle_stop_if_standby()
        core.resolve_timed_out_motion_request()
        # A publisher-count result from before the Stop acknowledgement is not
        # sufficient.  Verify the graph after this first evidence frame.
        core.update_transport(
            topics_ready=True,
            rt_publishers_unique=True,
            services_ready=True,
            gripper_discovered=True,
            service_prefix="/dsr01/motion",
        )
        assert core.runtime.rt_graph_verified_at > core.runtime.stop_acknowledged_at
        assert not core.settle_stop_if_standby()  # first post-ack low-speed frame
        second_fresh = simulator.make_sample(time.monotonic(), ControlOutput(), cfg)
        second_fresh.robot_state = 1
        second_fresh.jacobian_ratio = 0.2
        second_fresh.trusted_rt = True
        core.sample = second_fresh
        core.update_transport(
            topics_ready=True,
            rt_publishers_unique=True,
            services_ready=True,
            gripper_discovered=True,
            service_prefix="/dsr01/motion",
        )
        assert core.settle_stop_if_standby()
        assert core.clear_fault()[0]
        assert core.request_joint_move([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])[0]
        assert DoosanBallBalancerNode._restart_sensitive_service("move_stop")

    @check("auto-to-manual Alter handoff stops and settles old MoveL first")
    def _test_manual_alter_handoff() -> None:
        cfg = AppConfig(dry_run=False)
        core = BalancerCore(cfg)
        simulator = DryRunSimulator()
        sample = simulator.make_sample(time.monotonic(), ControlOutput(), cfg)
        sample.robot_state = 2  # feedback MoveL can already be physically moving
        sample.jacobian_ratio = 0.2
        sample.trusted_rt = True
        core.sample = sample
        core.runtime.connected_requested = True
        core.runtime.connected = True
        core.runtime.topics_ready = True
        core.runtime.rt_publishers_unique = True
        core.runtime.rt_graph_verified_at = time.monotonic()
        core.runtime.services_ready = True
        core.runtime.auto_balance = True
        core.estimator.zeroed = True
        core.runtime.zeroed = True
        core.validation.passed = True
        core.runtime.validation_passed = True
        core.estimate = PositionEstimate(
            timestamp=sample.timestamp,
            filtered_x_mm=5.0,
            filtered_y_mm=-3.0,
            confidence=1.0,
            valid=True,
            ball_present=True,
            reason="test",
        )
        for approval in (
            "physical_estop_verified", "controller_safety_verified", "geometry_verified", "gripper_verified"
        ):
            setattr(core.runtime, approval, True)
        ok, reason = core.request_task_move([455.0, 0.0, 500.0, 0.0, 0.0, 0.0])
        assert ok, reason
        commands = core.drain_commands()
        assert core.runtime.handoff_pending and core.runtime.stop_pending
        assert any(command.get("type") == "stop" for command in commands)
        assert not any(command.get("type") == "move_line_alter" for command in commands)
        handoff_stop_id = core.runtime.stop_request_id
        core.mark_alter_disabled(core.runtime.alter_disable_request_id)
        core._last_control = time.monotonic() - 5.0
        core.tick(time.monotonic())
        assert core.runtime.handoff_pending and core.runtime.stop_request_id == handoff_stop_id
        assert not core.runtime.fault_latched
        assert core._last_control == 0.0
        core.mark_stop_acknowledged(handoff_stop_id)
        for index in range(2):
            settled = simulator.make_sample(time.monotonic(), ControlOutput(), cfg)
            settled.robot_state = 1
            settled.jacobian_ratio = 0.2
            settled.trusted_rt = True
            core.sample = settled
            core.estimate.timestamp = settled.timestamp
            core.update_transport(
                topics_ready=True,
                rt_publishers_unique=True,
                services_ready=True,
                gripper_discovered=True,
                service_prefix="/dsr01/motion",
            )
            result = core.settle_stop_if_standby()
            assert result is (index == 1)
        commands = core.drain_commands()
        assert not core.runtime.handoff_pending and core.runtime.baseline_motion_active
        assert any(command.get("type") == "move_line_alter" for command in commands)
        assert core.mark_alter_enabled(True)
        core.tick(time.monotonic())
        commands = core.drain_commands()
        assert not core.runtime.fault_latched
        assert any(command.get("type") == "alter" for command in commands)

    @check("normal AlterMotion completion drains before DisableAlterMotion")
    def _test_ordered_alter_disable() -> None:
        node = object.__new__(DoosanBallBalancerNode)
        node._latest_alter = {"type": "alter"}
        node._alter_baseline = None
        node._deferred_baseline = None
        node._deferred_disable = None
        node._pending_lock = threading.RLock()
        node._pending = {
            "alter_motion": PendingServiceCall(
                future=object(),
                started=time.monotonic(),
                tag="test AlterMotion",
                key="alter_motion",
                generation=0,
                failure_requests_stop=True,
            )
        }
        sent: List[Dict[str, Any]] = []
        node._send_disable_alter = lambda command: sent.append(dict(command)) or True
        command = {"type": "disable_alter", "disable_request_id": 7}
        node._request_ordered_disable(command)
        assert not sent and node._deferred_disable == command
        with node._pending_lock:
            node._pending.clear()
        node._try_deferred_disable()
        assert sent == [command] and node._deferred_disable is None

    @check("late pre-stop services remain quarantined behind Stop and Disable")
    def _test_late_service_quarantine() -> None:
        core = BalancerCore(AppConfig(dry_run=False))
        now = time.monotonic()
        core.runtime.stop_pending = True
        core.runtime.stop_acknowledged = True
        core.runtime.stop_requested_at = now
        core.runtime.stop_request_id = 11
        core.runtime.alter_disable_request_id = 17
        core.runtime.alter_disable_pending = False
        core.runtime.unresolved_motion_requests = 1
        node = object.__new__(DoosanBallBalancerNode)
        node.core = core
        node._pending_lock = threading.RLock()
        node._timed_out_slots = set()
        node._pending = {
            "old-enable": PendingServiceCall(
                future=object(),
                started=now,
                tag="old EnableAlterMotion",
                key="enable_alter_motion",
                generation=0,
                failure_requests_stop=True,
                restart_guarded=True,
            )
        }
        node._stop_retry_request_id = 11
        node._disable_retry_request_id = 17
        node._stop_retry_attempts = 1
        node._disable_retry_attempts = 1
        node._last_move_stop_attempt = now - 1.0
        node._last_disable_attempt = now - 1.0
        sent: List[str] = []

        def fake_stop(_command: Dict[str, Any]) -> bool:
            node._last_move_stop_attempt = time.monotonic()
            sent.append("stop")
            return True

        def fake_disable(
            _command: Optional[Dict[str, Any]] = None,
            **_kwargs: Any,
        ) -> bool:
            node._last_disable_attempt = time.monotonic()
            sent.append("disable")
            return True

        node._send_stop = fake_stop
        node._send_disable_alter = fake_disable
        node._retry_pending_stop_services()
        assert sent == ["stop", "disable"]
        node._retry_pending_stop_services()
        assert sent == ["stop", "disable"]  # fixed 0.5 s quarantine gate

        # Old Stop/Disable calls cannot restart motion and must not recursively
        # manufacture another retry generation after a newer ack.
        node._pending = {
            "old-stop": PendingServiceCall(
                future=object(),
                started=now,
                tag="old MoveStop",
                key="move_stop",
                generation=0,
                failure_requests_stop=False,
                restart_guarded=True,
            ),
            "old-disable": PendingServiceCall(
                future=object(),
                started=now,
                tag="old DisableAlterMotion",
                key="disable_alter_motion",
                generation=0,
                failure_requests_stop=False,
                restart_guarded=True,
            ),
        }
        node._last_move_stop_attempt = now - 1.0
        node._last_disable_attempt = now - 1.0
        node._retry_pending_stop_services()
        assert sent == ["stop", "disable"]

        class FailedFuture:
            def __init__(self, response: Any = None, error: Optional[Exception] = None) -> None:
                self.response, self.error = response, error
                self.callback: Optional[Callable[[Any], None]] = None

            def add_done_callback(self, callback: Callable[[Any], None]) -> None:
                self.callback = callback

            def result(self) -> Any:
                if self.error is not None:
                    raise self.error
                return self.response

        class FakeClient:
            def __init__(self, future: FailedFuture) -> None:
                self.future = future

            def call_async(self, _request: Any) -> FailedFuture:
                return self.future

        # A response exception cannot establish whether the old MoveL ran.
        # The unresolved barrier must remain held while compensating Stop is
        # tokenized, then be released exactly once.
        callback_core = BalancerCore(AppConfig(dry_run=False))
        callback_node = object.__new__(DoosanBallBalancerNode)
        callback_node.core = callback_core
        callback_node._pending_lock = threading.RLock()
        callback_node._pending = {}
        callback_node._timed_out_slots = set()
        callback_node._motion_generation = 3
        failed = FailedFuture(error=RuntimeError("lost response"))
        callback_node._client = lambda _key: FakeClient(failed)
        observed_barriers: List[int] = []
        original_compensating_stop = callback_core.compensating_stop

        def observed_stop(reason: str) -> None:
            observed_barriers.append(callback_core.runtime.unresolved_motion_requests)
            original_compensating_stop(reason)

        callback_core.compensating_stop = observed_stop
        assert callback_node._send_service("move_line", object(), "old MoveL")
        pending = callback_node._pending["move_line"]
        pending.restart_guarded = True
        callback_core.mark_motion_request_timed_out()
        callback_node._motion_generation += 1
        callback_node._timed_out_slots.add("move_line")
        assert failed.callback is not None
        failed.callback(failed)
        assert observed_barriers == [1]
        assert callback_core.runtime.unresolved_motion_requests == 0
        assert callback_core.runtime.stop_pending
        assert {item.get("type") for item in callback_core.drain_commands()} >= {"stop", "disable_alter"}

        # An explicit late success=false is a conclusive server rejection: it
        # only releases the barrier and does not create a compensating stop.
        rejected_core = BalancerCore(AppConfig(dry_run=False))
        rejected_node = object.__new__(DoosanBallBalancerNode)
        rejected_node.core = rejected_core
        rejected_node._pending_lock = threading.RLock()
        rejected_node._pending = {}
        rejected_node._timed_out_slots = set()
        rejected_node._motion_generation = 8
        rejection = type("Response", (), {"success": False})()
        rejected = FailedFuture(response=rejection)
        rejected_node._client = lambda _key: FakeClient(rejected)
        assert rejected_node._send_service("alter_motion", object(), "old AlterMotion")
        rejected_node._pending["alter_motion"].restart_guarded = True
        rejected_core.mark_motion_request_timed_out()
        rejected_node._motion_generation += 1
        rejected_node._timed_out_slots.add("alter_motion")
        assert rejected.callback is not None
        rejected.callback(rejected)
        assert rejected_core.runtime.unresolved_motion_requests == 0
        assert not rejected_core.runtime.stop_pending
        assert not rejected_core.drain_commands()

    @check("dry-run isolation and two-phase real-to-dry settlement")
    def _test_dry_stop_tag() -> None:
        dry_core = BalancerCore(AppConfig(dry_run=True))
        dry_core.software_stop()
        commands = dry_core.drain_commands()
        assert commands and not any(command.get("allow_in_dry", False) for command in commands)
        real_core = BalancerCore(AppConfig(dry_run=False))
        ok, _message = real_core.set_dry_run(True)
        commands = real_core.drain_commands()
        assert not ok and not real_core.config.dry_run
        assert any(command.get("type") == "stop" for command in commands)
        assert not any(command.get("allow_in_dry", False) for command in commands)

        settled_core = BalancerCore(AppConfig(dry_run=False))
        sample = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), settled_core.config)
        sample.robot_state = 1
        sample.trusted_rt = False
        settled_core.sample = sample
        settled_core.runtime.last_stop_settled_at = time.monotonic()
        ok, reason = settled_core.set_dry_run(True)
        assert not ok and not settled_core.config.dry_run
        assert settled_core.runtime.stop_pending

        proven_core = BalancerCore(AppConfig(dry_run=False))
        proven = DryRunSimulator().make_sample(time.monotonic(), ControlOutput(), proven_core.config)
        proven.robot_state = 1
        proven.trusted_rt = True
        proven_core.sample = proven
        proven_core.runtime.topics_ready = True
        proven_core.runtime.rt_publishers_unique = True
        proven_core.runtime.last_stop_settled_at = time.monotonic()
        ok, reason = proven_core.set_dry_run(True)
        assert ok, reason
        assert proven_core.config.dry_run and not proven_core.drain_commands()

        external_core = BalancerCore(AppConfig(dry_run=False))
        external_core.runtime.connected_requested = True
        external_core.runtime.topics_ready = True
        external_core.runtime.rt_publishers_unique = True
        external_core.runtime.rt_graph_verified_at = time.monotonic()
        external_core.runtime.last_stop_settled_at = time.monotonic()
        external_motion = DryRunSimulator().make_sample(
            time.monotonic(), ControlOutput(), external_core.config
        )
        external_motion.trusted_rt = True
        external_motion.robot_state = 2
        external_core.ingest_sample(external_motion)
        assert external_core.runtime.last_stop_settled_at == 0.0
        external_standby = DryRunSimulator().make_sample(
            time.monotonic(), ControlOutput(), external_core.config
        )
        external_standby.trusted_rt = True
        external_standby.robot_state = 1
        external_core.sample = external_standby
        ok, _reason = external_core.set_dry_run(True)
        assert not ok and external_core.runtime.stop_pending

    @check("transport-mode transitions invalidate real approvals and Home")
    def _test_transport_transition_invalidation() -> None:
        core = BalancerCore(AppConfig(dry_run=True))
        for approval in (
            "physical_estop_verified", "controller_safety_verified", "geometry_verified", "gripper_verified"
        ):
            setattr(core.runtime, approval, True)
        core.runtime.home_confirmed = True
        core.runtime.joint_alter_experimental_ack = True
        ok, reason = core.set_dry_run(False)
        assert ok, reason
        assert not any(
            getattr(core.runtime, approval)
            for approval in (
                "physical_estop_verified", "controller_safety_verified", "geometry_verified", "gripper_verified"
            )
        )
        assert not core.runtime.home_confirmed
        assert not core.runtime.joint_alter_experimental_ack

    @check("unsafe NaN and invalid limit configuration are rejected")
    def _test_validation() -> None:
        try:
            AppConfig.from_mapping({"kp": float("nan")})
            raise AssertionError("NaN was accepted")
        except ValueError:
            pass
        try:
            AppConfig.from_mapping({"workspace_min": [0, 0, 0], "workspace_max": [1, 1, 1]})
            raise AssertionError("invalid workspace was accepted")
        except ValueError:
            pass
        try:
            AppConfig.from_mapping({"plate_roll_deg": 0.0})
            raise AssertionError("non-Tool-Y/Z plate frame was accepted")
        except ValueError:
            pass
        core = BalancerCore(AppConfig(dry_run=False))
        simulator = DryRunSimulator()
        sample = simulator.make_sample(time.monotonic(), ControlOutput(), core.config)
        sample.tcp_vel[0] = float("nan")
        core.sample = sample
        assert any("NaN" in reason for reason in core._sample_safety_reasons_locked())

    failures: List[str] = []
    for name, function in checks:
        try:
            function()
            print(f"[PASS] {name}")
        except Exception as exc:
            failures.append(f"{name}: {type(exc).__name__}: {exc}")
            print(f"[FAIL] {failures[-1]}")
    if failures:
        print(f"SELF-TEST FAILED: {len(failures)}/{len(checks)}")
        return 1
    print(f"SELF-TEST PASSED: {len(checks)}/{len(checks)}")
    return 0


def main(args: Optional[List[str]] = None) -> int:
    argv = list(sys.argv[1:] if args is None else args)
    parser = argparse.ArgumentParser(
        description="Doosan M0609 RT TCP-wrench, Tool Y-Z plate ball balancer GUI"
    )
    parser.add_argument("--self-test", action="store_true", help="run deterministic headless tests and exit")
    parser.add_argument("--version", action="store_true", help="print version and exit")
    options, ros_arguments = parser.parse_known_args(argv)
    if options.version:
        print(APP_VERSION)
        return 0
    if options.self_test:
        return run_self_test()
    if not TK_AVAILABLE:
        print(f"Tkinter를 사용할 수 없습니다: {TK_IMPORT_ERROR}", file=sys.stderr)
        return 2

    try:
        root = tk.Tk()
    except Exception as exc:
        print(f"Tk 화면을 열 수 없습니다(DISPLAY 확인): {exc}", file=sys.stderr)
        return 2

    core = BalancerCore(AppConfig(dry_run=True))
    ros_init_args = [sys.argv[0], *ros_arguments] if ROS_AVAILABLE else None
    backend: Optional[ApplicationBackend] = None
    gui: Optional[BallBalancerGUI] = None
    previous_sigint = signal.getsignal(signal.SIGINT)
    previous_sigterm = signal.getsignal(signal.SIGTERM)
    app_signals_installed = False

    def finish_through_gui() -> None:
        if gui is None or gui.closed:
            return
        gui.close()
        while not gui.closed:
            try:
                root.mainloop()
            except KeyboardInterrupt:
                print(
                    "정지 확인 전 Ctrl-C 종료를 차단했습니다. "
                    "GUI에서 물리 E-stop 확인 후 강제 종료를 명시적으로 선택하세요.",
                    file=sys.stderr,
                )

    def finish_without_gui(initial_interrupts: int = 0) -> None:
        """Keep ROS alive; only an explicit second interrupt may force exit."""
        if backend is None:
            return
        if backend.shutdown(wait_timeout_s=0.0, force=False):
            return
        interrupts = max(0, int(initial_interrupts))
        print(
            "CRITICAL: 자동 강제 종료를 차단했습니다. 물리 E-stop을 누르고 "
            "로봇 정지를 확인하세요. 강제로 감시를 끊으려면 Ctrl-C를 두 번 "
            "명시적으로 입력해야 합니다.",
            file=sys.stderr,
        )
        while not backend.shutdown_stop_confirmed():
            try:
                time.sleep(0.25)
            except KeyboardInterrupt:
                interrupts += 1
                if interrupts >= 2:
                    print(
                        "경고: 2차 Ctrl-C로 정지 미확인 강제 종료를 선택했습니다. "
                        "물리 E-stop 상태를 유지하세요.",
                        file=sys.stderr,
                    )
                    backend.finalize_shutdown()
                    return
                print(
                    "1차 강제 종료 확인: 물리 E-stop/완전 정지를 확인했다면 "
                    "Ctrl-C를 한 번 더 누르세요.",
                    file=sys.stderr,
                )
        backend.finalize_shutdown()

    try:
        backend = ApplicationBackend(core, ros_args=ros_init_args)

        def staged_signal_handler(_signum: int, _frame: Any) -> None:
            # rclpy handlers are deliberately disabled: destroying its context
            # first would make the staged MoveStop impossible.  Reuse the
            # existing KeyboardInterrupt path while ROS is still alive.
            raise KeyboardInterrupt

        signal.signal(signal.SIGINT, staged_signal_handler)
        signal.signal(signal.SIGTERM, staged_signal_handler)
        app_signals_installed = True
        gui = BallBalancerGUI(root, backend)
        root.mainloop()
        finish_through_gui()
    except KeyboardInterrupt:
        if gui is not None:
            finish_through_gui()
        else:
            finish_without_gui(initial_interrupts=1)
    except Exception as exc:
        print(f"실행 실패: {type(exc).__name__}: {exc}", file=sys.stderr)
        if backend is not None:
            try:
                finish_without_gui()
            except Exception as shutdown_exc:
                print(f"정지 감시 예외: {shutdown_exc}", file=sys.stderr)
        return 2
    finally:
        if app_signals_installed:
            signal.signal(signal.SIGINT, previous_sigint)
            signal.signal(signal.SIGTERM, previous_sigterm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
