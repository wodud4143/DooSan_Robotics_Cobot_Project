#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
kettle_j6_spout_fixed.py

Doosan M0609 + OnRobot RG2 주전자 주둥이 고정 회전 시험.

목표
====
- 활성 TCP: 티치펜던트에 등록된 ``pot``
- 실제 주둥이 끝: pot TCP의 Tool +X 방향 70 mm
- 현재 자세를 시작점으로 사용
- Joint6을 지정 각도만큼 회전한 것과 같은 주전자 자세를 만든다.
- 회전 중 실제 주둥이 끝의 Base XYZ는 시작 위치에 고정한다.

핵심 계산
=========
    fixed_spout_base = start_tcp_base + R_start @ spout_offset_tool
    target_tcp_base  = fixed_spout_base - R_target @ spout_offset_tool

즉, Joint6 등가 자세 변화로 주둥이가 움직일 양만큼 pot TCP를 반대 방향으로
병진 보상한다. 주둥이 고정을 만족시키려면 실제 로봇에서는 Joint6뿐 아니라
Joint1~5도 함께 움직일 수 있다.

실행
====
터미널 1:
    ros2 launch m0609_rg2_bringup bringup.launch.py \
        mode:=real host:=192.168.1.100 model:=m0609

터미널 2:
    source ~/ws_cobot_pjt/ws_dsr/install/setup.bash

직접 실행:
    python3 kettle_j6_spout_fixed.py --j6-delta -60 --duration 8 --points 80

ROS2 패키지 console_scripts 등록 후:
    ros2 run rokey kettle_j6_spout_fixed -- \
        --j6-delta -60 --duration 8 --points 80

회전 후 시작 자세로 복귀:
    ros2 run rokey kettle_j6_spout_fixed -- \
        --j6-delta -60 --duration 8 --points 80 --return-home

주둥이 오프셋 조정 예:
    ros2 run rokey kettle_j6_spout_fixed -- \
        --spout-x 70 --spout-y 0 --spout-z 0
"""

from __future__ import annotations

import argparse
import importlib
import math
import sys
import time
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np
import rclpy
from rclpy.node import Node

import DR_init
from dsr_msgs2.srv import MoveJoint, MoveStop


# =============================================================================
# 기본 설정
# =============================================================================

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
NODE_NAME = "kettle_j6_spout_fixed"

TOOL_NAME = "Tool Weight_gripper"
POT_TCP_NAME = "mug"

# DEFAULT_SPOUT_OFFSET_TOOL_MM = [-160.0, 25.0, 20.0]
DEFAULT_SPOUT_OFFSET_TOOL_MM = [1.0, 1.0, 1.0]
DEFAULT_J6_DELTA_DEG = 45.0
DEFAULT_DURATION_SEC = 8.0
DEFAULT_PATH_POINTS = 100

# MoveSX 경로 안전 검증값
MAX_LINEAR_STEP_MM = 5.0
MAX_ANGULAR_STEP_DEG = 3.0

# fallback 속도/가속도
MOVESX_LINEAR_VEL_MM_S = 40.0
MOVESX_ANGULAR_VEL_DEG_S = 15.0
MOVESX_LINEAR_ACC_MM_S2 = 120.0
MOVESX_ANGULAR_ACC_DEG_S2 = 40.0

START_COUNTDOWN_SEC = 3


# =============================================================================
# 수학 유틸리티: Doosan posx A/B/C = Z-Y-Z Euler
# =============================================================================


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, float(value)))


def smoothstep5(progress: float) -> float:
    """양 끝의 속도와 가속도가 0인 5차 보간."""
    u = clamp(progress, 0.0, 1.0)
    return 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5


def rot_y_deg(angle_deg: float) -> np.ndarray:
    angle = math.radians(float(angle_deg))
    c = math.cos(angle)
    s = math.sin(angle)
    return np.array(
        [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
        dtype=float,
    )


def rot_z_deg(angle_deg: float) -> np.ndarray:
    angle = math.radians(float(angle_deg))
    c = math.cos(angle)
    s = math.sin(angle)
    return np.array(
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        dtype=float,
    )


def zyz_to_rotm(abc_deg: Sequence[float]) -> np.ndarray:
    a_deg, b_deg, c_deg = [float(value) for value in abc_deg[:3]]
    return rot_z_deg(a_deg) @ rot_y_deg(b_deg) @ rot_z_deg(c_deg)


def project_rotation(rotation: np.ndarray) -> np.ndarray:
    """수치 오차가 있는 행렬을 가장 가까운 SO(3) 회전행렬로 투영."""
    u_matrix, _, vt_matrix = np.linalg.svd(
        np.asarray(rotation, dtype=float).reshape(3, 3)
    )
    output = u_matrix @ vt_matrix
    if np.linalg.det(output) < 0.0:
        u_matrix[:, -1] *= -1.0
        output = u_matrix @ vt_matrix
    return output


def rotvec_to_rotm(rotvec_rad: Sequence[float]) -> np.ndarray:
    vector = np.asarray(rotvec_rad, dtype=float).reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1.0e-12:
        return np.eye(3, dtype=float)

    axis = vector / angle
    x_axis, y_axis, z_axis = axis
    skew = np.array(
        [
            [0.0, -z_axis, y_axis],
            [z_axis, 0.0, -x_axis],
            [-y_axis, x_axis, 0.0],
        ],
        dtype=float,
    )
    return (
        np.eye(3, dtype=float)
        + math.sin(angle) * skew
        + (1.0 - math.cos(angle)) * (skew @ skew)
    )


def rotm_to_rotvec(rotation: np.ndarray) -> np.ndarray:
    matrix = project_rotation(rotation)
    cosine_angle = clamp((float(np.trace(matrix)) - 1.0) * 0.5, -1.0, 1.0)
    angle = math.acos(cosine_angle)

    if angle < 1.0e-10:
        return np.zeros(3, dtype=float)

    if abs(math.pi - angle) < 1.0e-6:
        diagonal = np.maximum((np.diag(matrix) + 1.0) * 0.5, 0.0)
        axis = np.sqrt(diagonal)
        if matrix[2, 1] - matrix[1, 2] < 0.0:
            axis[0] *= -1.0
        if matrix[0, 2] - matrix[2, 0] < 0.0:
            axis[1] *= -1.0
        if matrix[1, 0] - matrix[0, 1] < 0.0:
            axis[2] *= -1.0
        axis_norm = float(np.linalg.norm(axis))
        if axis_norm < 1.0e-9:
            axis = np.array([1.0, 0.0, 0.0], dtype=float)
        else:
            axis = axis / axis_norm
        return axis * angle

    factor = angle / (2.0 * math.sin(angle))
    return factor * np.array(
        [
            matrix[2, 1] - matrix[1, 2],
            matrix[0, 2] - matrix[2, 0],
            matrix[1, 0] - matrix[0, 1],
        ],
        dtype=float,
    )


def wrapped_delta_deg(value: float, reference: float) -> float:
    return (float(value) - float(reference) + 180.0) % 360.0 - 180.0


def rotm_to_zyz_candidates(rotation: np.ndarray) -> list[np.ndarray]:
    matrix = project_rotation(rotation)
    b_angle = math.acos(clamp(float(matrix[2, 2]), -1.0, 1.0))
    sine_b = math.sin(b_angle)

    if abs(sine_b) > 1.0e-8:
        a_angle = math.atan2(float(matrix[1, 2]), float(matrix[0, 2]))
        c_angle = math.atan2(float(matrix[2, 1]), -float(matrix[2, 0]))
        first = np.degrees(np.array([a_angle, b_angle, c_angle], dtype=float))
        second = np.array(
            [first[0] + 180.0, -first[1], first[2] + 180.0],
            dtype=float,
        )
        return [first, second]

    combined = math.degrees(
        math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))
    )
    b_deg = math.degrees(b_angle)
    return [
        np.array([combined, b_deg, 0.0], dtype=float),
        np.array([0.0, b_deg, combined], dtype=float),
    ]


def rotm_to_zyz_near(
    rotation: np.ndarray,
    reference_abc_deg: Sequence[float],
) -> np.ndarray:
    """직전 자세와 가장 가까운 동등 Z-Y-Z Euler 표현 선택."""
    reference = np.asarray(reference_abc_deg, dtype=float).reshape(3)
    best: Optional[np.ndarray] = None
    best_cost = math.inf

    for candidate in rotm_to_zyz_candidates(rotation):
        adjusted = candidate.copy()
        for index in (0, 2):
            adjusted[index] = reference[index] + wrapped_delta_deg(
                adjusted[index], reference[index]
            )

        cost = float(
            np.linalg.norm(
                np.array(
                    [
                        wrapped_delta_deg(adjusted[0], reference[0]),
                        adjusted[1] - reference[1],
                        wrapped_delta_deg(adjusted[2], reference[2]),
                    ],
                    dtype=float,
                )
            )
        )
        if cost < best_cost:
            best = adjusted
            best_cost = cost

    if best is None:
        raise RuntimeError("회전행렬을 Z-Y-Z Euler로 변환하지 못했습니다.")
    return best


# =============================================================================
# DSR 반환형 호환 처리
# =============================================================================


def numeric6(value: Any, *, label: str) -> np.ndarray:
    candidate = value

    if isinstance(candidate, tuple) and len(candidate) >= 1:
        first = candidate[0]
        if hasattr(first, "__iter__") and not isinstance(first, (str, bytes)):
            candidate = first
    elif isinstance(candidate, list) and len(candidate) == 2:
        first = candidate[0]
        if hasattr(first, "__iter__") and not isinstance(first, (str, bytes)):
            first_values = list(first)
            if len(first_values) >= 6:
                candidate = first_values

    try:
        values = np.asarray([float(item) for item in candidate], dtype=float)
    except Exception as exc:
        raise RuntimeError(f"{label} 변환 실패: {value!r}") from exc

    if values.size < 6:
        raise RuntimeError(f"{label} 길이 오류: {values.tolist()!r}")

    result = values[:6].copy()
    if not np.all(np.isfinite(result)):
        raise RuntimeError(f"{label}에 유효하지 않은 값이 있습니다: {result!r}")
    return result


def active_symbol(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, str):
        return value.strip()
    if isinstance(value, (list, tuple)) and value:
        return str(value[0]).strip()
    return str(value).strip()


@dataclass(frozen=True)
class Config:
    j6_delta_deg: float
    duration_sec: float
    path_points: int
    spout_offset_tool_mm: np.ndarray
    return_home: bool
    tool_name: str
    tcp_name: str


# =============================================================================
# 제어기
# =============================================================================


class FixedSpoutJ6Controller:
    def __init__(self, config: Config) -> None:
        self.config = config

        setattr(DR_init, "__dsr__id", ROBOT_ID)
        setattr(DR_init, "__dsr__model", ROBOT_MODEL)

        self.node: Node = rclpy.create_node(NODE_NAME, namespace=ROBOT_ID)
        setattr(DR_init, "__dsr__node", self.node)
        self.logger = self.node.get_logger()

        try:
            self.dsr = importlib.import_module("DSR_ROBOT2")
        except ImportError as exc:
            raise RuntimeError(
                "DSR_ROBOT2 import 실패. ws_dsr/install/setup.bash를 source했는지 확인하십시오."
            ) from exc

        try:
            self.common = importlib.import_module("DR_common2")
        except ImportError:
            self.common = None

        self._bind_api()
        self._wait_for_controller_services()

        self._motion_started = False
        self._stop_client = self.node.create_client(MoveStop, "motion/move_stop")

    def _required(self, name: str):
        function = getattr(self.dsr, name, None)
        if function is None:
            raise RuntimeError(f"DSR_ROBOT2 필수 함수 누락: {name}")
        return function

    def _optional(self, *names: str):
        for name in names:
            function = getattr(self.dsr, name, None)
            if function is not None:
                return function
        return None

    def _constant(self, name: str, default: Any = None) -> Any:
        if hasattr(self.dsr, name):
            return getattr(self.dsr, name)
        if self.common is not None and hasattr(self.common, name):
            return getattr(self.common, name)
        return default

    def _bind_api(self) -> None:
        self.movesx = self._required("movesx")
        self.get_current_posx = self._required("get_current_posx")
        self.get_current_posj = self._required("get_current_posj")
        self.fkin = self._required("fkin")

        self.set_tool = self._required("set_tool")
        self.set_tcp = self._required("set_tcp")
        self.get_tool = self._optional("get_tool", "get_current_tool")
        self.get_tcp = self._optional("get_tcp", "get_current_tcp")

        self.set_singularity_handling = self._optional(
            "set_singularity_handling",
            "set_singular_handling",
        )
        self.stop_motion = self._optional("stop")

        self.drl_script_run = self._optional("drl_script_run")
        self.get_drl_state = self._optional("get_drl_state")
        self.get_robot_system = self._optional("get_robot_system")

        self.posj = getattr(self.dsr, "posj", None)
        self.posx = getattr(self.dsr, "posx", None)
        if self.posj is None and self.common is not None:
            self.posj = getattr(self.common, "posj", None)
        if self.posx is None and self.common is not None:
            self.posx = getattr(self.common, "posx", None)
        if self.posj is None or self.posx is None:
            raise RuntimeError("posj/posx 생성 함수를 불러오지 못했습니다.")

        self.DR_BASE = self._constant("DR_BASE", 0)
        self.DR_MV_MOD_ABS = self._constant("DR_MV_MOD_ABS", 0)
        self.DR_MVS_VEL_NONE = self._constant("DR_MVS_VEL_NONE", 0)
        self.DR_AVOID = self._constant("DR_AVOID", None)
        self.DR_SSTOP = self._constant("DR_SSTOP", None)
        self.DR_QSTOP = self._constant("DR_QSTOP", 1)

    def _wait_for_controller_services(self) -> None:
        probe = self.node.create_client(MoveJoint, "motion/move_joint")
        while rclpy.ok() and not probe.wait_for_service(timeout_sec=1.0):
            self.logger.info("컨트롤러 MoveJoint 서비스 연결 대기 중...")
        self.node.destroy_client(probe)

        if not rclpy.ok():
            raise KeyboardInterrupt
        time.sleep(0.20)

    def make_posj(self, values: Sequence[float]):
        data = [float(value) for value in values[:6]]
        try:
            return self.posj(data)
        except TypeError:
            return self.posj(*data)

    def make_posx(self, values: Sequence[float]):
        data = [float(value) for value in values[:6]]
        try:
            return self.posx(data)
        except TypeError:
            return self.posx(*data)

    # -------------------------------------------------------------------------
    # Tool/TCP 적용
    # -------------------------------------------------------------------------

    def apply_tool(self, name: str) -> None:
        requested = name.strip()
        if not requested:
            raise ValueError("Tool 이름이 비어 있습니다.")

        result = self.set_tool(requested)
        current = ""
        if self.get_tool is not None:
            current = active_symbol(self.get_tool())

        self.logger.info(
            f"Tool 적용: request={requested}, ret={result}, active={current or '<확인 불가>'}"
        )

        if current and current != requested:
            raise RuntimeError(
                f"Tool '{requested}' 적용 실패. 실제 활성 Tool={current!r}"
            )
        if isinstance(result, (int, float)) and result < 0 and not current:
            raise RuntimeError(f"set_tool('{requested}') 실패 반환값={result}")

    def apply_tcp(
        self,
        name: str,
        timeout_sec: float = 6.0,
        poll_interval_sec: float = 0.10,
    ) -> None:
        requested = name.strip()
        if not requested:
            raise ValueError("TCP 이름이 비어 있습니다.")

        if self.get_tcp is not None:
            try:
                if active_symbol(self.get_tcp()) == requested:
                    self.logger.info(f"TCP 이미 활성화됨: {requested}")
                    return
            except Exception:
                pass

        script_available = all(
            function is not None
            for function in (
                self.drl_script_run,
                self.get_drl_state,
                self.get_robot_system,
            )
        )

        if script_available:
            code = f'set_tcp("{requested}")'
            self.logger.info(f"DRL script로 TCP 적용: {requested}")
            start_result = self.drl_script_run(self.get_robot_system(), code)
            if isinstance(start_result, (int, float)) and start_result != 0:
                raise RuntimeError(
                    f"drl_script_run 시작 실패: code={code!r}, ret={start_result}"
                )

            deadline = time.monotonic() + timeout_sec
            while rclpy.ok():
                state = int(self.get_drl_state())
                if state != 0:
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError(
                        f"TCP 적용 DRL script가 {timeout_sec:.1f}초 내 종료되지 않았습니다."
                    )
                time.sleep(poll_interval_sec)
        else:
            result = self.set_tcp(requested)
            if isinstance(result, (int, float)) and result < 0:
                raise RuntimeError(f"set_tcp('{requested}') 실패 반환값={result}")

        if self.get_tcp is None:
            time.sleep(0.20)
            return

        deadline = time.monotonic() + timeout_sec
        last_active = ""
        while rclpy.ok() and time.monotonic() < deadline:
            last_active = active_symbol(self.get_tcp())
            if last_active == requested:
                self.logger.info(f"TCP 적용 확인: {requested}")
                return
            time.sleep(poll_interval_sec)

        raise RuntimeError(
            f"TCP '{requested}'가 적용되지 않았습니다. 실제 활성 TCP={last_active!r}"
        )

    # -------------------------------------------------------------------------
    # 상태/기구학
    # -------------------------------------------------------------------------

    def current_pose_base(self) -> np.ndarray:
        try:
            value = self.get_current_posx(ref=self.DR_BASE)
        except TypeError:
            value = self.get_current_posx(self.DR_BASE)
        return numeric6(value, label="현재 pot TCP Base pose")

    def current_joint(self) -> np.ndarray:
        return numeric6(self.get_current_posj(), label="현재 joint pose")

    def forward_kinematics_base(self, joint_deg: Sequence[float]) -> np.ndarray:
        joint = self.make_posj(joint_deg)
        try:
            value = self.fkin(joint, ref=self.DR_BASE)
        except TypeError:
            value = self.fkin(joint, self.DR_BASE)
        return numeric6(value, label="fkin 결과")

    @staticmethod
    def rotation_distance_deg(
        first_abc: Sequence[float],
        second_abc: Sequence[float],
    ) -> float:
        first_rotation = zyz_to_rotm(first_abc)
        second_rotation = zyz_to_rotm(second_abc)
        relative = rotm_to_rotvec(first_rotation.T @ second_rotation)
        return math.degrees(float(np.linalg.norm(relative)))

    @staticmethod
    def spout_base_from_tcp_pose(
        tcp_pose: Sequence[float],
        offset_tool_mm: Sequence[float],
    ) -> np.ndarray:
        pose = np.asarray(tcp_pose, dtype=float).reshape(6)
        rotation = zyz_to_rotm(pose[3:])
        return pose[:3] + rotation @ np.asarray(offset_tool_mm, dtype=float).reshape(3)

    # -------------------------------------------------------------------------
    # 경로 생성/검증
    # -------------------------------------------------------------------------

    def build_fixed_spout_path(
        self,
        start_pose: np.ndarray,
        start_joint: np.ndarray,
        j6_delta_deg: float,
        points: int,
    ) -> tuple[list[Any], list[np.ndarray], np.ndarray]:
        offset_tool = self.config.spout_offset_tool_mm
        start_rotation = zyz_to_rotm(start_pose[3:])
        fixed_spout_base = start_pose[:3] + start_rotation @ offset_tool

        # J6만 가상으로 변경했을 때의 최종 자세를 fkin으로 얻는다.
        virtual_final_joint = start_joint.copy()
        virtual_final_joint[5] += float(j6_delta_deg)
        virtual_final_pose = self.forward_kinematics_base(virtual_final_joint)
        final_rotation = zyz_to_rotm(virtual_final_pose[3:])

        relative_rotvec = rotm_to_rotvec(start_rotation.T @ final_rotation)
        orientation_change_deg = math.degrees(float(np.linalg.norm(relative_rotvec)))

        # 보상하지 않은 경우의 실제 주둥이 이동량도 계산해 로그로 출력한다.
        virtual_uncompensated_spout = (
            virtual_final_pose[:3] + final_rotation @ offset_tool
        )
        uncompensated_drift = virtual_uncompensated_spout - fixed_spout_base

        self.logger.info(
            "가상 J6 단독 회전 시 주둥이 변위 [mm]: "
            f"dX={uncompensated_drift[0]:+.3f}, "
            f"dY={uncompensated_drift[1]:+.3f}, "
            f"dZ={uncompensated_drift[2]:+.3f}"
        )
        self.logger.info(
            "보상 경로: 각 시점에서 pot TCP 위치 = 고정 주둥이 위치 - R(t)·오프셋"
        )
        self.logger.info(
            f"J6 명령 변화={j6_delta_deg:+.3f} deg, "
            f"등가 Tool 자세 변화={orientation_change_deg:.3f} deg"
        )

        numeric_path: list[np.ndarray] = []
        path: list[Any] = []
        previous_abc = start_pose[3:].copy()

        for index in range(1, points + 1):
            progress = smoothstep5(index / float(points))

            target_rotation = start_rotation @ rotvec_to_rotm(
                relative_rotvec * progress
            )
            target_abc = rotm_to_zyz_near(target_rotation, previous_abc)
            previous_abc = target_abc

            # 핵심 보상식: 주둥이 Base XYZ를 고정하도록 pot TCP를 역산한다.
            target_tcp_xyz = fixed_spout_base - target_rotation @ offset_tool

            target = np.array(
                [
                    target_tcp_xyz[0],
                    target_tcp_xyz[1],
                    target_tcp_xyz[2],
                    target_abc[0],
                    target_abc[1],
                    target_abc[2],
                ],
                dtype=float,
            )

            predicted_spout = target_tcp_xyz + target_rotation @ offset_tool
            residual = predicted_spout - fixed_spout_base
            if float(np.linalg.norm(residual)) > 1.0e-6:
                raise RuntimeError(
                    f"경유점 {index} 주둥이 보상 계산 오류: residual={residual.tolist()}"
                )

            numeric_path.append(target)
            path.append(self.make_posx(target))

        self.validate_path(start_pose, numeric_path)
        return path, numeric_path, fixed_spout_base

    def validate_path(
        self,
        start_pose: np.ndarray,
        numeric_path: list[np.ndarray],
    ) -> None:
        if not numeric_path:
            raise RuntimeError("MoveSX 경로가 비어 있습니다.")

        previous = start_pose
        max_linear_step = 0.0
        max_angular_step = 0.0

        for index, point in enumerate(numeric_path, start=1):
            if point.shape != (6,) or not np.all(np.isfinite(point)):
                raise RuntimeError(f"경유점 {index}가 올바르지 않습니다: {point!r}")

            linear_step = float(np.linalg.norm(point[:3] - previous[:3]))
            angular_step = self.rotation_distance_deg(previous[3:], point[3:])
            max_linear_step = max(max_linear_step, linear_step)
            max_angular_step = max(max_angular_step, angular_step)
            previous = point

        self.logger.info(
            "MoveSX 경로 검증: "
            f"points={len(numeric_path)}, "
            f"max linear step={max_linear_step:.3f} mm, "
            f"max angular step={max_angular_step:.3f} deg"
        )

        if max_linear_step > MAX_LINEAR_STEP_MM:
            raise RuntimeError(
                f"경유점 병진 간격이 {max_linear_step:.3f} mm로 큽니다. "
                "--points 값을 늘리십시오."
            )
        if max_angular_step > MAX_ANGULAR_STEP_DEG:
            raise RuntimeError(
                f"경유점 회전 간격이 {max_angular_step:.3f} deg로 큽니다. "
                "--points 값을 늘리십시오."
            )

    def call_movesx(
        self,
        path: list[Any],
        duration_sec: float,
    ) -> Any:
        kwargs = {
            "ref": self.DR_BASE,
            "mod": self.DR_MV_MOD_ABS,
            "vel_opt": self.DR_MVS_VEL_NONE,
        }

        attempts = (
            lambda: self.movesx(path, time=duration_sec, **kwargs),
            lambda: self.movesx(path, t=duration_sec, **kwargs),
            lambda: self.movesx(
                path,
                vel=[MOVESX_LINEAR_VEL_MM_S, MOVESX_ANGULAR_VEL_DEG_S],
                acc=[MOVESX_LINEAR_ACC_MM_S2, MOVESX_ANGULAR_ACC_DEG_S2],
                time=duration_sec,
                **kwargs,
            ),
            lambda: self.movesx(
                path,
                [MOVESX_LINEAR_VEL_MM_S, MOVESX_ANGULAR_VEL_DEG_S],
                [MOVESX_LINEAR_ACC_MM_S2, MOVESX_ANGULAR_ACC_DEG_S2],
                duration_sec,
                self.DR_BASE,
                self.DR_MV_MOD_ABS,
                self.DR_MVS_VEL_NONE,
            ),
        )

        last_type_error: Optional[TypeError] = None
        for attempt in attempts:
            try:
                return attempt()
            except TypeError as exc:
                last_type_error = exc

        raise RuntimeError(
            f"현재 DSR_ROBOT2 movesx() 시그니처와 맞지 않습니다: {last_type_error}"
        )

    # -------------------------------------------------------------------------
    # 동작 실행
    # -------------------------------------------------------------------------

    def configure_robot(self) -> None:
        self.apply_tool(self.config.tool_name)
        self.apply_tcp(self.config.tcp_name)

        if self.set_singularity_handling is not None and self.DR_AVOID is not None:
            self.set_singularity_handling(self.DR_AVOID)

    def execute_segment(
        self,
        j6_delta_deg: float,
        duration_sec: float,
        points: int,
        label: str,
    ) -> tuple[np.ndarray, np.ndarray]:
        start_pose = self.current_pose_base()
        start_joint = self.current_joint()

        path, numeric_path, fixed_spout_base = self.build_fixed_spout_path(
            start_pose=start_pose,
            start_joint=start_joint,
            j6_delta_deg=j6_delta_deg,
            points=points,
        )

        self.logger.warning(
            f"{label} 시작: 주둥이 고정 Base XYZ="
            f"[{fixed_spout_base[0]:.3f}, {fixed_spout_base[1]:.3f}, "
            f"{fixed_spout_base[2]:.3f}] mm"
        )

        self._motion_started = True
        start_time = time.monotonic()
        try:
            result = self.call_movesx(path, duration_sec)
        finally:
            self._motion_started = False
        elapsed = time.monotonic() - start_time

        if isinstance(result, (int, float)) and result < 0:
            raise RuntimeError(f"{label} movesx 실패 반환값={result}")

        end_pose = self.current_pose_base()
        end_joint = self.current_joint()
        measured_spout_base = self.spout_base_from_tcp_pose(
            end_pose,
            self.config.spout_offset_tool_mm,
        )
        spout_error = measured_spout_base - fixed_spout_base
        joint_delta = end_joint - start_joint
        final_pose_error = numeric_path[-1][:3] - end_pose[:3]

        self.logger.info(
            f"{label} 완료: ret={result}, elapsed={elapsed:.3f}s"
        )
        self.logger.info(
            "주둥이 고정 오차 [mm]: "
            f"X={spout_error[0]:+.3f}, "
            f"Y={spout_error[1]:+.3f}, "
            f"Z={spout_error[2]:+.3f}, "
            f"norm={float(np.linalg.norm(spout_error)):.3f}"
        )
        self.logger.info(
            "실제 관절 변화 [deg]: ["
            + ", ".join(f"{value:+.3f}" for value in joint_delta)
            + "]"
        )
        self.logger.info(
            "최종 pot TCP 목표 오차 [mm]: "
            f"X={final_pose_error[0]:+.3f}, "
            f"Y={final_pose_error[1]:+.3f}, "
            f"Z={final_pose_error[2]:+.3f}"
        )

        requested_j6 = float(j6_delta_deg)
        actual_j6 = float(joint_delta[5])
        if abs(actual_j6 - requested_j6) > 5.0:
            self.logger.warning(
                "실제 J6 변화가 요청값과 5 deg 이상 다릅니다. "
                f"requested={requested_j6:+.3f}, actual={actual_j6:+.3f}. "
                "MoveSX는 주둥이 고정과 Tool 자세를 우선하며 IK가 다른 관절에 "
                "회전을 분배할 수 있습니다."
            )

        if float(np.linalg.norm(spout_error)) > 3.0:
            self.logger.warning(
                "주둥이 위치 오차가 3 mm를 초과했습니다. "
                "Tool +X 70 mm 방향, pot TCP 방향, 실제 주둥이 길이를 확인하십시오."
            )

        return end_pose, end_joint

    def countdown(self) -> None:
        self.logger.warning(
            "실제 로봇이 움직입니다. 첫 시험은 물 없이 수행하고 비상정지 버튼을 준비하십시오."
        )
        self.logger.warning(
            "주둥이 정의: pot TCP 기준 Tool +X 방향 "
            f"{self.config.spout_offset_tool_mm[0]:.1f} mm, "
            f"+Y {self.config.spout_offset_tool_mm[1]:.1f} mm, "
            f"+Z {self.config.spout_offset_tool_mm[2]:.1f} mm"
        )
        for remaining in range(START_COUNTDOWN_SEC, 0, -1):
            self.logger.info(f"{remaining}초 후 시작")
            time.sleep(1.0)

    def run(self) -> None:
        self.configure_robot()
        self.countdown()

        self.execute_segment(
            j6_delta_deg=self.config.j6_delta_deg,
            duration_sec=self.config.duration_sec,
            points=self.config.path_points,
            label="주둥이 고정 J6 등가 회전",
        )

        if self.config.return_home:
            time.sleep(0.5)
            self.execute_segment(
                j6_delta_deg=-self.config.j6_delta_deg,
                duration_sec=self.config.duration_sec,
                points=self.config.path_points,
                label="주둥이 고정 시작 자세 복귀",
            )

        self.logger.info("프로그램 정상 종료")

    # -------------------------------------------------------------------------
    # 정지/정리
    # -------------------------------------------------------------------------

    def safe_stop(self) -> None:
        if not self._motion_started:
            return

        if self.stop_motion is not None:
            stop_mode = self.DR_SSTOP
            if stop_mode is None:
                stop_mode = self.DR_QSTOP
            try:
                self.stop_motion(stop_mode)
                self.logger.warning("DSR stop() 정지 명령 전송")
                return
            except Exception as exc:
                self.logger.warning(f"DSR stop() 실패, MoveStop으로 대체: {exc}")

        try:
            if not self._stop_client.wait_for_service(timeout_sec=1.0):
                self.logger.error("MoveStop 서비스가 연결되지 않았습니다.")
                return
            request = MoveStop.Request()
            request.stop_mode = int(self.DR_QSTOP)
            future = self._stop_client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
            response = future.result()
            if response is not None and bool(getattr(response, "success", True)):
                self.logger.warning("MoveStop Quick Stop 전송 완료")
            else:
                self.logger.error("MoveStop 응답 실패")
        except Exception as exc:
            self.logger.error(f"MoveStop 호출 실패: {exc}")

    def close(self) -> None:
        try:
            if self.get_tcp is not None:
                try:
                    self.logger.info(
                        f"종료 시 활성 TCP={active_symbol(self.get_tcp())}"
                    )
                except Exception:
                    pass
        finally:
            self.node.destroy_node()


# =============================================================================
# CLI / main
# =============================================================================


def parse_args(argv: Sequence[str]) -> Config:
    parser = argparse.ArgumentParser(
        description=(
            "pot TCP의 Tool +X 70 mm 주둥이를 Base 공간에 고정한 채 "
            "Joint6 등가 회전을 수행"
        )
    )
    parser.add_argument(
        "--j6-delta",
        type=float,
        default=DEFAULT_J6_DELTA_DEG,
        help=f"Joint6 등가 상대 회전 deg (기본 {DEFAULT_J6_DELTA_DEG})",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=DEFAULT_DURATION_SEC,
        help=f"한 방향 동작 시간 sec (기본 {DEFAULT_DURATION_SEC})",
    )
    parser.add_argument(
        "--points",
        type=int,
        default=DEFAULT_PATH_POINTS,
        help=f"MoveSX 경유점 수 20~100 (기본 {DEFAULT_PATH_POINTS})",
    )
    parser.add_argument(
        "--spout-x",
        type=float,
        default=DEFAULT_SPOUT_OFFSET_TOOL_MM[0],
        help="pot TCP 기준 주둥이 Tool X 오프셋 mm (기본 +70)",
    )
    parser.add_argument(
        "--spout-y",
        type=float,
        default=DEFAULT_SPOUT_OFFSET_TOOL_MM[1],
        help="pot TCP 기준 주둥이 Tool Y 오프셋 mm (기본 0)",
    )
    parser.add_argument(
        "--spout-z",
        type=float,
        default=DEFAULT_SPOUT_OFFSET_TOOL_MM[2],
        help="pot TCP 기준 주둥이 Tool Z 오프셋 mm (기본 0)",
    )
    parser.add_argument(
        "--return-home",
        action="store_true",
        help="목표 자세 도달 후 주둥이를 고정한 채 시작 자세로 복귀",
    )
    parser.add_argument(
        "--tool-name",
        type=str,
        default=TOOL_NAME,
        help=f"활성 Tool Weight 심볼 (기본 {TOOL_NAME})",
    )
    parser.add_argument(
        "--tcp-name",
        type=str,
        default=POT_TCP_NAME,
        help=f"주전자 기준 TCP 심볼 (기본 {POT_TCP_NAME})",
    )

    namespace = parser.parse_args(list(argv))

    if not -120.0 <= namespace.j6_delta <= 120.0:
        parser.error("--j6-delta는 -120~120 deg 범위여야 합니다.")
    if abs(namespace.j6_delta) < 0.1:
        parser.error("--j6-delta 절댓값은 0.1 deg 이상이어야 합니다.")
    if not 1.0 <= namespace.duration <= 120.0:
        parser.error("--duration은 1~120 sec 범위여야 합니다.")
    if not 20 <= namespace.points <= 100:
        parser.error("--points는 20~100 범위여야 합니다.")

    offset = np.array(
        [namespace.spout_x, namespace.spout_y, namespace.spout_z],
        dtype=float,
    )
    offset_norm = float(np.linalg.norm(offset))
    if not 1.0 <= offset_norm <= 300.0:
        parser.error("주둥이 오프셋 길이는 1~300 mm 범위여야 합니다.")

    return Config(
        j6_delta_deg=float(namespace.j6_delta),
        duration_sec=float(namespace.duration),
        path_points=int(namespace.points),
        spout_offset_tool_mm=offset,
        return_home=bool(namespace.return_home),
        tool_name=str(namespace.tool_name),
        tcp_name=str(namespace.tcp_name),
    )


def main(args: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=args)

    cli_args = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    config = parse_args(cli_args)

    controller: Optional[FixedSpoutJ6Controller] = None
    exit_code = 0

    try:
        controller = FixedSpoutJ6Controller(config)
        controller.run()
    except KeyboardInterrupt:
        exit_code = 130
        if controller is not None:
            controller.logger.warning("사용자 중단 감지")
            controller.safe_stop()
    except Exception as exc:
        exit_code = 1
        if controller is not None:
            controller.logger.error(
                f"실행 실패: {type(exc).__name__}: {exc}"
            )
            controller.safe_stop()
        else:
            print(f"[ERROR] {type(exc).__name__}: {exc}", file=sys.stderr)
    finally:
        if controller is not None:
            controller.close()
        if rclpy.ok():
            rclpy.shutdown()

    if exit_code:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()