"""
outline.py

Doosan M0609 + OnRobot RG2 주전자 내향 스파이럴 동시 보상 시험.

핵심 동작
=========
1. 기존 m0609_spiral.drl의 주전자 접근/파지 좌표와 순서를 사용한다.
2. 티치펜던트에 등록된 ``pot`` TCP를 실제 주둥이 출구 끝점으로 활성화한다.
3. Joint6을 -60 deg 회전한 것과 같은 최종 자세를 fkin()으로 계산한다.
4. 내향 스파이럴의 각 MoveSX 경유점에 다음을 동시에 넣는다.
   - 주둥이 Base X/Y: 내향 스파이럴 좌표
   - 주둥이 Base Z: 시작 높이 고정
   - 주전자 자세: 시작 자세에서 Joint6 -60 deg 등가 자세까지 연속 변화
5. Joint6만 회전하면 주둥이가 Base -Y/-Z로 이동하지만, 활성 TCP가 주둥이인
   상태에서 주둥이 목표 Y/Z를 직접 지정하므로 로봇 플랜지와 다른 관절이
   Base +Y/+Z 방향으로 보상한다.

중요한 의미
===========
- 주둥이 Y는 스파이럴 때문에 계획된 범위에서는 움직인다.
- 제거되는 것은 Joint6 회전에 의해 추가로 발생하는 Base -Y 변위다.
- 주둥이 Z는 전체 스파이럴 동안 시작 높이로 유지한다.
- 이 코드는 Python에서 동일 호길이 스파이럴 경로를 만들고 컨트롤러가 movesx()로 실행한다.
- 스파이럴 완료 후에는 중심 XYZ가 모두 같은 별도 MoveSX 자세 경로로 주전자만 세운다.

실행
====
터미널 1:
    ros2 launch m0609_rg2_bringup bringup.launch.py \
        mode:=real host:=192.168.1.100 model:=m0609

터미널 2:
    source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
    ros2 run rokey outline

현재 자세에서 주전자 파지 동작을 생략하고 스파이럴만 시험:
    ros2 run rokey outline -- --skip-pickup

첫 저속 시험:
    ros2 run rokey outline -- --skip-pickup --duration 18 --points 90

전제
====
- Tool Weight 이름은 ``Tool Weight_gripper``이다.
- 기본 TCP는 ``GripperDA_v1``이다.
- ``pot`` TCP가 실제 주둥이 출구 끝점으로 정확히 등록되어 있어야 한다.
- 스파이럴 종료 후 중심에서 주둥이 pot TCP의 Base XYZ를 고정한 채 주전자 자세만 시작 자세로 복원한다.
- 이때 Joint6만 독립적으로 움직이는 것이 아니라 다른 관절이 함께 보상하여 실제 주둥이 끝점은 중심에 고정된다.
- 이후 기본 TCP로 복원하고, 원래 주전자 파지 MoveL 좌표의 Base +Z 10 mm 위치에서 주전자를 놓는다.
- 기존 교시 좌표를 사용하므로 설비 위치가 교시 당시와 같아야 한다.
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
# 로봇/워크셀 설정
# =============================================================================

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
NODE_NAME = "m0609_spiral_realtime"

# 이전 커피 시스템에서 사용한 툴/TCP 이름.
# 실제 티치펜던트 등록 이름과 다르면 여기만 수정한다.
TOOL_NAME = "Tool Weight_gripper"
DEFAULT_TCP_NAME = "GripperDA_v1"
SPOUT_TCP_NAME = "pot"

# 원본 DRL 전역 모션 설정값
JOINT_VEL_DEG_S = 60.0
JOINT_ACC_DEG_S2 = 100.0
LINEAR_VEL_MM_S = 250.0
ANGULAR_VEL_DEG_S = 80.625
LINEAR_ACC_MM_S2 = 1000.0
ANGULAR_ACC_DEG_S2 = 322.5

# 실시간 붓기 기본값
DEFAULT_RADIUS_MM = 44.0
DEFAULT_REVOLUTIONS = 5.0
DEFAULT_DURATION_SEC = 9.0
DEFAULT_J6_DELTA_DEG = -60.0
DEFAULT_PATH_POINTS = 90

# 스파이럴 중심 고정 자세복원/배치 설정
# 주둥이 pot TCP의 Base XYZ는 고정하고, 주전자 자세만 시작 자세로 부드럽게 복원한다.
CENTER_PIVOT_RETURN_DURATION_SEC = 3.0
CENTER_PIVOT_RETURN_POINTS = 30


# 원래 주전자를 그립했던 Base pose에서 +Z 10 mm 위치에 놓는다.
POT_RELEASE_BASE_Z_OFFSET_MM = 10.0
POT_RELEASE_SETTLE_SEC = 0.8

# MoveSX 경로 안전 제한
MOVESX_MAX_LINEAR_STEP_MM = 15.0
MOVESX_MAX_ANGULAR_STEP_DEG = 5.0
MOVESX_LINEAR_VEL_MM_S = 120.0
MOVESX_ANGULAR_VEL_DEG_S = 25.0
MOVESX_LINEAR_ACC_MM_S2 = 300.0
MOVESX_ANGULAR_ACC_DEG_S2 = 80.0

# 원본 move_spiral(axis=Base Z, inward)의 시작점/중심 관계.
# 현재 주둥이 시작점이 최종 중심의 Base +X 방향 최대반경 지점이므로
# 최종 중심은 시작점에서 Base -X로 radius 만큼 이동한 위치다.
SPIRAL_CENTER_OFFSET_SIGN_X = -1.0
SPIRAL_ROTATION_SIGN = +1.0  # DR_ROT_FORWARD 대응

# 파지 IO: 원본 DRL 그대로 유지
ON = 1
OFF = 0

# 시작 전 대기
START_COUNTDOWN_SEC = 3


# =============================================================================
# 기존 System(2).drvar / m0609_spiral.drl 교시 좌표
# =============================================================================

SYSTEM_BOTTLE_J_2 = [-43.18, 55.32, 88.81, 53.44, 114.38, -60.57]
SYSTEM_POT_GRIP = [831.36, -177.93, 108.26, 3.26, 90.23, 86.66]
SYSTEM_POT_GRIP_JOINT = [-28.73, 38.17, 112.55, 146.06, 65.17, -73.99]
POUR_START_JOINT = [-13.00, 23.41, 100.08, 144.04, 35.00, -122.57]

PICKUP_APPROACH_REL = [0.0, -80.0, 100.0, 0.0, 0.0, 0.0]
PICKUP_LIFT_REL = [-150.0, 0.0, 200.0, 0.0, 0.0, 0.0]


# =============================================================================
# 수학 유틸리티: Doosan posx A/B/C = Z-Y-Z Euler
# =============================================================================


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, float(value)))


def smoothstep5(progress: float) -> float:
    """위치/속도/가속도가 양 끝에서 연속인 5차 smoothstep."""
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
    """수치오차가 포함된 행렬을 가장 가까운 SO(3) 회전행렬로 투영."""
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
    """직전 명령과 가장 가까운 동등 Z-Y-Z Euler 표현을 선택한다."""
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
        raise RuntimeError("회전행렬을 Doosan Z-Y-Z Euler로 변환하지 못했습니다.")
    return best


# =============================================================================
# DSR 반환형 호환 처리
# =============================================================================


def numeric6(value: Any, *, label: str) -> np.ndarray:
    """posj/posx 또는 (posx, solution_space) 반환형을 float[6]으로 변환."""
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
    """get_tcp()/get_tool() 반환값을 비교 가능한 문자열로 정규화."""
    if value is None:
        return ""
    if isinstance(value, str):
        return value.strip()
    if isinstance(value, (list, tuple)) and value:
        return str(value[0]).strip()
    return str(value).strip()


# =============================================================================
# 설정 데이터
# =============================================================================


@dataclass(frozen=True)
class PourConfig:
    radius_mm: float
    revolutions: float
    duration_sec: float
    j6_delta_deg: float
    path_points: int
    skip_pickup: bool
    tool_name: str


# =============================================================================
# 로봇 제어기
# =============================================================================


class RealtimeSpiralPourController:
    def __init__(self, config: PourConfig) -> None:
        self.config = config

        # 반드시 DSR_ROBOT2 import 전에 설정한다.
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
        self._define_positions()

        self._closing = False
        self._motion_started = False

        # 정방향 스파이럴 시작 자세를 저장해 중심 고정 자세복원에 사용한다.
        self._spiral_start_pose: Optional[np.ndarray] = None
        self._forward_numeric_path: list[np.ndarray] = []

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
        self.movej = self._required("movej")
        self.movel = self._required("movel")
        self.movesx = self._required("movesx")
        self.get_current_posx = self._required("get_current_posx")
        self.get_current_posj = self._required("get_current_posj")
        self.fkin = self._required("fkin")

        self.set_tool = self._required("set_tool")
        self.set_tcp = self._required("set_tcp")
        self.get_tool = self._optional("get_tool", "get_current_tool")
        self.get_tcp = self._optional("get_tcp", "get_current_tcp")

        self.set_digital_output = self._required("set_digital_output")
        self.set_velj = self._required("set_velj")
        self.set_accj = self._required("set_accj")
        self.set_velx = self._required("set_velx")
        self.set_accx = self._required("set_accx")
        self.set_singularity_handling = self._optional(
            "set_singularity_handling",
            "set_singular_handling",
        )

        self.mwait = self._optional("mwait")
        self.stop_motion = self._optional("stop")

        # TCP 전환 보조: 이전 커피 시스템에서 실제로 사용한 DRL script 경로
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
        self.DR_MV_MOD_REL = self._constant("DR_MV_MOD_REL", 1)
        self.DR_MV_RA_DUPLICATE = self._constant("DR_MV_RA_DUPLICATE", 0)
        self.DR_MVS_VEL_NONE = self._constant("DR_MVS_VEL_NONE", 0)
        self.DR_AVOID = self._constant("DR_AVOID", None)
        self.DR_SSTOP = self._constant("DR_SSTOP", None)
        self.DR_QSTOP = self._constant("DR_QSTOP", 1)

        self.ON = self._constant("ON", ON)
        self.OFF = self._constant("OFF", OFF)

    def _wait_for_controller_services(self) -> None:
        # 기존 정상 동작 코드와 동일하게 대표 MoveJoint 서비스가 DDS discovery될 때까지 대기.
        probe = self.node.create_client(MoveJoint, "motion/move_joint")
        while rclpy.ok() and not probe.wait_for_service(timeout_sec=1.0):
            self.logger.info("컨트롤러 MoveJoint 서비스 연결 대기 중...")
        self.node.destroy_client(probe)

        if not rclpy.ok():
            raise KeyboardInterrupt

        # DSR_ROBOT2 import 직후 다른 서비스 클라이언트들의 discovery 여유.
        time.sleep(0.20)

    def _define_positions(self) -> None:
        self.system_bottle_j_2 = self.make_posj(SYSTEM_BOTTLE_J_2)
        self.system_pot_grip = self.make_posx(SYSTEM_POT_GRIP)
        self.system_pot_grip_joint = self.make_posj(SYSTEM_POT_GRIP_JOINT)
        self.pour_start_joint = self.make_posj(POUR_START_JOINT)
        self.pickup_approach_rel = self.make_posx(PICKUP_APPROACH_REL)
        self.pickup_lift_rel = self.make_posx(PICKUP_LIFT_REL)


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
    # 로봇 설정/TCP 적용
    # -------------------------------------------------------------------------

    def configure_robot(self) -> None:
        # bringup 또는 티치펜던트에서 이미 활성화된 Tool을 기본적으로 유지한다.
        # 존재하지 않는 Tool 심볼을 set_tool()에 전달하면 DSR_ROBOT2가 -1을 반환한다.
        active_tool = ""
        if self.get_tool is not None:
            try:
                active_tool = active_symbol(self.get_tool())
                self.logger.info(f"현재 활성 Tool={active_tool or '<확인 불가>'}")
            except Exception as exc:
                self.logger.warning(f"활성 Tool 확인 실패: {exc}")

        requested_tool = self.config.tool_name.strip()
        if not requested_tool:
            raise RuntimeError("Tool Weight 이름이 비어 있습니다.")
        self.apply_tool(requested_tool)

        self.apply_tcp(DEFAULT_TCP_NAME)

        if self.set_singularity_handling is not None and self.DR_AVOID is not None:
            self.set_singularity_handling(self.DR_AVOID)

        self.set_velj(JOINT_VEL_DEG_S)
        self.set_accj(JOINT_ACC_DEG_S2)

        # 실제 Python wrapper는 clamp 인수가 없는 버전이 있으므로 두 형식을 처리한다.
        try:
            self.set_velx(LINEAR_VEL_MM_S, ANGULAR_VEL_DEG_S)
        except TypeError:
            self.set_velx([LINEAR_VEL_MM_S, ANGULAR_VEL_DEG_S])

        try:
            self.set_accx(LINEAR_ACC_MM_S2, ANGULAR_ACC_DEG_S2)
        except TypeError:
            self.set_accx([LINEAR_ACC_MM_S2, ANGULAR_ACC_DEG_S2])

    def apply_tool(
        self,
        name: str,
        timeout_sec: float = 6.0,
        poll_interval_sec: float = 0.10,
    ) -> None:
        """Tool Weight를 적용하고 실제 활성 심볼로 성공 여부를 판단한다.

        현재 환경에서는 set_tool()이 -1을 반환해도 이미 요청한 Tool이 활성화되어
        있는 사례가 있으므로 반환값만으로 중단하지 않는다.
        """
        requested = name.strip()
        if not requested:
            raise ValueError("Tool Weight 이름이 비어 있습니다.")

        self.logger.info(f"툴 적용 요청: {requested}")
        direct_result = self.set_tool(requested)

        current = ""
        if self.get_tool is not None:
            try:
                current = active_symbol(self.get_tool())
            except Exception as exc:
                self.logger.warning(f"활성 Tool 확인 실패: {exc}")

        self.logger.info(
            f"set_tool ret={direct_result}, 요청={requested}, "
            f"실제 활성={current or '<확인 불가>'}"
        )

        # 반환값과 무관하게 실제 활성 Tool이 맞으면 성공이다.
        if current == requested:
            return

        script_available = all(
            function is not None
            for function in (
                self.drl_script_run,
                self.get_drl_state,
                self.get_robot_system,
            )
        )
        if script_available:
            code = f'set_tool("{requested}")'
            self.logger.warning(
                f"직접 set_tool() 후 활성 심볼 불일치; DRL script로 재시도: {requested}"
            )
            start_result = self.drl_script_run(self.get_robot_system(), code)
            if not (isinstance(start_result, (int, float)) and start_result != 0):
                deadline = time.monotonic() + timeout_sec
                while rclpy.ok():
                    state = int(self.get_drl_state())
                    if state != 0:
                        break
                    if time.monotonic() >= deadline:
                        raise TimeoutError(
                            f"Tool 적용 DRL script가 {timeout_sec:.1f}초 내 종료되지 않았습니다."
                        )
                    time.sleep(poll_interval_sec)

                verify_deadline = time.monotonic() + timeout_sec
                while rclpy.ok() and time.monotonic() < verify_deadline:
                    if self.get_tool is None:
                        time.sleep(0.20)
                        return
                    current = active_symbol(self.get_tool())
                    if current == requested:
                        self.logger.info(f"Tool 적용 확인: {requested}")
                        return
                    time.sleep(poll_interval_sec)

        raise RuntimeError(
            f"Tool '{requested}' 적용 실패. 현재 활성 Tool={current!r}."
        )

    def apply_tcp(
        self,
        name: str,
        timeout_sec: float = 6.0,
        poll_interval_sec: float = 0.10,
    ) -> None:
        """TCP를 적용하고 실제 활성 이름까지 검증한다.

        기존 커피 시스템에서 direct set_tcp()가 실행 컨텍스트 문제로 거부된 사례가
        있었기 때문에, drl_script_run() 경로를 우선 사용한다. 해당 API가 없는 배포본은
        direct set_tcp()로 대체한다.
        """
        if self.get_tcp is not None:
            try:
                current = active_symbol(self.get_tcp())
                if current == name:
                    self.logger.info(f"TCP 이미 활성화됨: {name}")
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
            code = f'set_tcp("{name}")'
            self.logger.info(f"DRL script로 TCP 적용: {name}")
            start_result = self.drl_script_run(self.get_robot_system(), code)
            if isinstance(start_result, (int, float)) and start_result != 0:
                raise RuntimeError(
                    f"drl_script_run 시작 실패: code={code!r}, ret={start_result}"
                )

            deadline = time.monotonic() + timeout_sec
            while rclpy.ok():
                state = int(self.get_drl_state())
                # 이전 정상 코드 기준: 0=PLAY, 1=STOP, 2=HOLD, 3=LAST
                if state != 0:
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError(
                        f"TCP 적용 DRL script가 {timeout_sec:.1f}초 내 종료되지 않았습니다."
                    )
                time.sleep(poll_interval_sec)
        else:
            self.logger.info(f"set_tcp() 직접 적용: {name}")
            result = self.set_tcp(name)
            if isinstance(result, (int, float)) and result < 0:
                raise RuntimeError(f"set_tcp('{name}') 실패 반환값={result}")

        if self.get_tcp is None:
            self.logger.warning("get_tcp()가 없어 TCP 활성 이름 검증을 생략합니다.")
            time.sleep(0.20)
            return

        deadline = time.monotonic() + timeout_sec
        last_active = ""
        while rclpy.ok() and time.monotonic() < deadline:
            last_active = active_symbol(self.get_tcp())
            if last_active == name:
                self.logger.info(f"TCP 적용 확인: {name}")
                return
            time.sleep(poll_interval_sec)

        raise RuntimeError(
            f"TCP '{name}'가 적용되지 않았습니다. 실제 활성 TCP={last_active!r}"
        )

    # -------------------------------------------------------------------------
    # 그리퍼/접근
    # -------------------------------------------------------------------------

    def handle_grip_open(self) -> None:
        # 원본 m0609_spiral.drl의 handle_grip_open() 그대로
        self.set_digital_output(1, self.ON)
        self.set_digital_output(2, self.ON)

    def grip_close(self) -> None:
        self.set_digital_output(1, self.ON)
        self.set_digital_output(2, self.OFF)

    def move_to_pour_start(self) -> None:
        self.logger.info("주전자 접근/파지 시퀀스 시작")
        self.apply_tcp(DEFAULT_TCP_NAME)

        self.movej(
            self.system_bottle_j_2,
            radius=0.0,
            ra=self.DR_MV_RA_DUPLICATE,
        )
        self.movel(
            self.pickup_approach_rel,
            radius=0.0,
            ref=self.DR_BASE,
            mod=self.DR_MV_MOD_REL,
            ra=self.DR_MV_RA_DUPLICATE,
        )
        self.movej(
            self.system_pot_grip_joint,
            radius=0.0,
            ra=self.DR_MV_RA_DUPLICATE,
        )

        self.handle_grip_open()
        time.sleep(0.30)

        self.movel(
            self.system_pot_grip,
            radius=0.0,
            ref=self.DR_BASE,
            mod=self.DR_MV_MOD_ABS,
            ra=self.DR_MV_RA_DUPLICATE,
        )

        self.grip_close()
        time.sleep(0.50)

        self.movel(
            self.pickup_lift_rel,
            radius=0.0,
            ref=self.DR_BASE,
            mod=self.DR_MV_MOD_REL,
            ra=self.DR_MV_RA_DUPLICATE,
        )
        self.movej(
            self.pour_start_joint,
            radius=0.0,
            ra=self.DR_MV_RA_DUPLICATE,
        )
        self.logger.info("주전자 스파이럴 시작 자세 도착")

    # -------------------------------------------------------------------------
    # 상태/기구학
    # -------------------------------------------------------------------------

    def current_pose_base(self) -> np.ndarray:
        try:
            value = self.get_current_posx(ref=self.DR_BASE)
        except TypeError:
            value = self.get_current_posx(self.DR_BASE)
        return numeric6(value, label="현재 TCP Base pose")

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
    def rotation_distance_deg(first_abc: Sequence[float], second_abc: Sequence[float]) -> float:
        first_rotation = zyz_to_rotm(first_abc)
        second_rotation = zyz_to_rotm(second_abc)
        relative = rotm_to_rotvec(first_rotation.T @ second_rotation)
        return math.degrees(float(np.linalg.norm(relative)))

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

        if max_linear_step > MOVESX_MAX_LINEAR_STEP_MM:
            raise RuntimeError(
                f"경유점 병진 간격이 너무 큽니다: {max_linear_step:.3f} mm. "
                "--points 값을 늘리십시오."
            )
        if max_angular_step > MOVESX_MAX_ANGULAR_STEP_DEG:
            raise RuntimeError(
                f"경유점 회전 간격이 너무 큽니다: {max_angular_step:.3f} deg. "
                "--points 값을 늘리십시오."
            )

    def call_movesx(
        self,
        path: list[Any],
        *,
        duration_sec: Optional[float] = None,
    ) -> Any:
        """DSR_ROBOT2 배포본별 키워드 차이를 처리한다."""
        motion_duration = (
            self.config.duration_sec
            if duration_sec is None
            else float(duration_sec)
        )
        kwargs = {
            "ref": self.DR_BASE,
            "mod": self.DR_MV_MOD_ABS,
            "vel_opt": self.DR_MVS_VEL_NONE,
        }

        attempts = (
            lambda: self.movesx(path, time=motion_duration, **kwargs),
            lambda: self.movesx(path, t=motion_duration, **kwargs),
            lambda: self.movesx(
                path,
                vel=[MOVESX_LINEAR_VEL_MM_S, MOVESX_ANGULAR_VEL_DEG_S],
                acc=[MOVESX_LINEAR_ACC_MM_S2, MOVESX_ANGULAR_ACC_DEG_S2],
                time=motion_duration,
                **kwargs,
            ),
            lambda: self.movesx(
                path,
                [MOVESX_LINEAR_VEL_MM_S, MOVESX_ANGULAR_VEL_DEG_S],
                [MOVESX_LINEAR_ACC_MM_S2, MOVESX_ANGULAR_ACC_DEG_S2],
                motion_duration,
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
    # 내향 스파이럴 + Joint6 등가 기울임 + Base -Y/-Z 변위 보상
    # -------------------------------------------------------------------------

    def run_compensated_spiral(self) -> None:
        # 활성 TCP를 실제 주둥이로 바꾼다. 이후 모든 XYZ 목표는 주둥이 끝점이다.
        self.apply_tcp(SPOUT_TCP_NAME)

        start_pose = self.current_pose_base()
        start_joint = self.current_joint()

        # 다른 관절은 그대로 둔 채 J6만 회전했을 때의 가상 주둥이 pose.
        final_joint = start_joint.copy()
        final_joint[5] += self.config.j6_delta_deg
        final_virtual_pose = self.forward_kinematics_base(final_joint)

        virtual_drift = final_virtual_pose[:3] - start_pose[:3]
        required_compensation = -virtual_drift

        # 기존 Doosan inward spiral 구성: 현재점은 최대반경 +Base X측이며,
        # 최종 중심은 현재점에서 Base -X로 radius만큼 이동한 점이다.
        center_x = start_pose[0] + SPIRAL_CENTER_OFFSET_SIGN_X * self.config.radius_mm
        center_y = start_pose[1]
        hold_z = start_pose[2]

        start_rotation = zyz_to_rotm(start_pose[3:])
        final_rotation = zyz_to_rotm(final_virtual_pose[3:])
        relative_rotvec = rotm_to_rotvec(start_rotation.T @ final_rotation)
        relative_angle_deg = math.degrees(float(np.linalg.norm(relative_rotvec)))

        self.logger.info(
            "Joint6 단독 가상 회전 시 주둥이 Base 변위 [mm]: "
            f"dX={virtual_drift[0]:+.3f}, "
            f"dY={virtual_drift[1]:+.3f}, "
            f"dZ={virtual_drift[2]:+.3f}"
        )
        self.logger.info(
            "이를 상쇄하기 위해 로봇 본체가 제공해야 하는 반대 보상 [mm]: "
            f"X={required_compensation[0]:+.3f}, "
            f"Y={required_compensation[1]:+.3f}, "
            f"Z={required_compensation[2]:+.3f}"
        )
        if virtual_drift[1] >= 0.0 or virtual_drift[2] >= 0.0:
            self.logger.warning(
                "현재 fkin 결과는 예상한 Base -Y/-Z 변위와 부호가 다릅니다. "
                "pot TCP 등록 방향과 J6 회전 부호를 확인하십시오."
            )

        numeric_path: list[np.ndarray] = []
        path: list[Any] = []
        previous_abc = start_pose[3:].copy()

        # ------------------------------------------------------------------
        # 동일 호길이 재샘플링
        # ------------------------------------------------------------------
        # 기존 코드는 smoothstep 값을 곧바로 스파이럴의 반경/각도에 사용했다.
        # 회전 수가 증가하면 중간 구간에 경유점이 성기게 배치되어, 5회전·90점에서
        # 최대 경유점 간격이 18 mm 이상으로 커졌다.
        #
        # 여기서는 먼저 매우 촘촘한 내향 스파이럴을 만든 뒤 누적 호길이를 계산하고,
        # 전체 경로를 동일한 거리 간격으로 다시 90개 경유점에 배치한다.
        # 따라서 회전 수를 늘려도 특정 구간만 경유점 간격이 커지지 않는다.
        dense_count = max(4000, self.config.path_points * 80)
        dense_s = np.linspace(0.0, 1.0, dense_count + 1, dtype=float)
        dense_radius = self.config.radius_mm * (1.0 - dense_s)
        dense_theta = (
            SPIRAL_ROTATION_SIGN
            * 2.0
            * math.pi
            * self.config.revolutions
            * dense_s
        )
        dense_x = center_x + dense_radius * np.cos(dense_theta)
        dense_y = center_y + dense_radius * np.sin(dense_theta)
        dense_xyz = np.column_stack(
            (
                dense_x,
                dense_y,
                np.full_like(dense_x, hold_z),
            )
        )

        dense_segment_length = np.linalg.norm(
            np.diff(dense_xyz, axis=0),
            axis=1,
        )
        cumulative_length = np.concatenate(
            (
                np.array([0.0], dtype=float),
                np.cumsum(dense_segment_length),
            )
        )
        total_path_length = float(cumulative_length[-1])
        if not math.isfinite(total_path_length) or total_path_length <= 0.0:
            raise RuntimeError(
                f"스파이럴 호길이를 계산하지 못했습니다: {total_path_length}"
            )

        target_lengths = np.linspace(
            total_path_length / float(self.config.path_points),
            total_path_length,
            self.config.path_points,
            dtype=float,
        )
        spiral_s_samples = np.interp(
            target_lengths,
            cumulative_length,
            dense_s,
        )

        self.logger.info(
            "스파이럴 동일 호길이 재샘플링: "
            f"estimated length={total_path_length:.3f} mm, "
            f"target spacing={total_path_length / self.config.path_points:.3f} mm"
        )

        for index, spiral_s in enumerate(spiral_s_samples, start=1):
            # 위치는 동일 호길이로 재샘플링한 스파이럴 진행률을 사용한다.
            radius = self.config.radius_mm * (1.0 - float(spiral_s))
            theta = (
                SPIRAL_ROTATION_SIGN
                * 2.0
                * math.pi
                * self.config.revolutions
                * float(spiral_s)
            )

            # 이 XYZ는 active pot TCP, 즉 실제 주둥이의 목표 위치다.
            # J6 단독 회전의 -Y/-Z 드리프트를 더하지 않는다. 주둥이 목표를
            # 그대로 유지하면 역기구학이 플랜지/다른 관절을 +Y/+Z로 이동시켜
            # 해당 드리프트를 자동 상쇄한다.
            target_x = center_x + radius * math.cos(theta)
            target_y = center_y + radius * math.sin(theta)
            target_z = hold_z

            # 기울임 자세는 경유점 인덱스 기준 5차 smoothstep을 사용한다.
            # 위치 재샘플링과 분리해 시작/끝에서 기울임 변화가 부드럽게 유지된다.
            orientation_progress = smoothstep5(
                index / float(self.config.path_points)
            )
            target_rotation = start_rotation @ rotvec_to_rotm(
                relative_rotvec * orientation_progress
            )
            target_abc = rotm_to_zyz_near(target_rotation, previous_abc)
            previous_abc = target_abc

            target = np.array(
                [
                    target_x,
                    target_y,
                    target_z,
                    target_abc[0],
                    target_abc[1],
                    target_abc[2],
                ],
                dtype=float,
            )
            numeric_path.append(target)
            path.append(self.make_posx(target))

        self.validate_path(start_pose, numeric_path)

        # 스파이럴 종료 후 중심에서 자세만 원복하기 위해 시작 pose를 저장한다.
        self._spiral_start_pose = start_pose.copy()
        self._forward_numeric_path = [point.copy() for point in numeric_path]

        self.logger.info(
            "동시 보상 MoveSX 시작: "
            f"duration={self.config.duration_sec:.2f}s, "
            f"radius={self.config.radius_mm:.2f}mm, "
            f"rev={self.config.revolutions:.2f}, "
            f"J6 equivalent={self.config.j6_delta_deg:.2f}deg, "
            f"points={len(path)}, orientation path={relative_angle_deg:.3f}deg"
        )
        self.logger.info(
            "주둥이 시작 Base XYZ="
            f"[{start_pose[0]:.3f}, {start_pose[1]:.3f}, {start_pose[2]:.3f}]"
        )
        self.logger.info(
            "스파이럴 최종 중심 Base XYZ="
            f"[{center_x:.3f}, {center_y:.3f}, {hold_z:.3f}]"
        )

        start_time = time.monotonic()
        self._motion_started = True
        result = self.call_movesx(path)
        elapsed = time.monotonic() - start_time
        self._motion_started = False

        if isinstance(result, (int, float)) and result < 0:
            raise RuntimeError(f"movesx 실패 반환값={result}")

        end_pose = self.current_pose_base()
        end_joint = self.current_joint()
        final_target = numeric_path[-1]
        xyz_error = final_target[:3] - end_pose[:3]
        joint_delta = end_joint - start_joint
        actual_tcp_move = float(np.linalg.norm(end_pose[:3] - start_pose[:3]))
        actual_joint_move = float(np.linalg.norm(joint_delta))

        self.logger.info(
            f"동시 보상 MoveSX 완료: ret={result}, elapsed={elapsed:.3f}s"
        )
        self.logger.info(
            "최종 주둥이 Base 오차 [mm]: "
            f"X={xyz_error[0]:+.3f}, Y={xyz_error[1]:+.3f}, Z={xyz_error[2]:+.3f}"
        )
        self.logger.info(
            "실제 관절 변화 [deg]: ["
            + ", ".join(f"{value:+.3f}" for value in joint_delta)
            + "]"
        )

        if actual_tcp_move < 1.0 and actual_joint_move < 1.0:
            raise RuntimeError(
                "movesx가 반환됐지만 실제 TCP/관절 변화가 거의 없습니다. "
                "motion/move_spline_task 서비스와 DSR_ROBOT2 movesx 연결을 확인하십시오."
            )

        if abs(xyz_error[2]) > 2.0:
            self.logger.warning(
                "최종 주둥이 Z 오차가 2 mm를 초과했습니다. pot TCP 위치와 경로 실행을 확인하십시오."
            )

    # -------------------------------------------------------------------------
    # 스파이럴 역복귀 + 주전자 원위치 배치
    # -------------------------------------------------------------------------

    def rotate_pot_back_at_spiral_center(self) -> None:
        """스파이럴 중심에서 주둥이 XYZ를 고정하고 주전자 자세만 복원한다.

        활성 TCP가 실제 주둥이 끝점인 ``pot``인 상태에서 모든 경유점의
        Base X/Y/Z를 스파이럴 종료 중심점으로 동일하게 유지한다. 자세만
        스파이럴 종료 자세에서 시작 직전 자세까지 회전 보간한다.

        따라서 물리적으로는 주둥이 끝점이 중심에 고정되고 주전자 몸체가
        그 주둥이를 회전 중심으로 세워진다. 이를 만족하기 위해 실제 관절은
        Joint6뿐 아니라 다른 관절도 함께 보상 이동할 수 있다.
        """
        if self._spiral_start_pose is None:
            raise RuntimeError(
                "중심 고정 자세복원에 필요한 스파이럴 시작 pose가 없습니다."
            )

        current_pose = self.current_pose_base()
        fixed_center_xyz = current_pose[:3].copy()

        current_rotation = zyz_to_rotm(current_pose[3:])
        target_rotation = zyz_to_rotm(self._spiral_start_pose[3:])
        relative_rotvec = rotm_to_rotvec(
            current_rotation.T @ target_rotation
        )
        total_rotation_deg = math.degrees(
            float(np.linalg.norm(relative_rotvec))
        )

        if total_rotation_deg < 0.05:
            self.logger.info(
                "스파이럴 중심 자세가 이미 시작 자세와 거의 같습니다. "
                "중심 고정 회전을 생략합니다."
            )
            return

        numeric_path: list[np.ndarray] = []
        path: list[Any] = []
        previous_abc = current_pose[3:].copy()

        for index in range(1, CENTER_PIVOT_RETURN_POINTS + 1):
            progress = smoothstep5(
                index / float(CENTER_PIVOT_RETURN_POINTS)
            )
            interpolated_rotation = current_rotation @ rotvec_to_rotm(
                relative_rotvec * progress
            )
            target_abc = rotm_to_zyz_near(
                interpolated_rotation,
                previous_abc,
            )
            previous_abc = target_abc

            target = np.array(
                [
                    fixed_center_xyz[0],
                    fixed_center_xyz[1],
                    fixed_center_xyz[2],
                    target_abc[0],
                    target_abc[1],
                    target_abc[2],
                ],
                dtype=float,
            )
            numeric_path.append(target)
            path.append(self.make_posx(target))

        self.validate_path(current_pose, numeric_path)

        self.logger.info(
            "스파이럴 중심 고정 주전자 자세복원 시작: "
            f"fixed spout Base XYZ=[{fixed_center_xyz[0]:.3f}, "
            f"{fixed_center_xyz[1]:.3f}, {fixed_center_xyz[2]:.3f}], "
            f"rotation={total_rotation_deg:.3f} deg, "
            f"duration={CENTER_PIVOT_RETURN_DURATION_SEC:.2f}s, "
            f"points={len(path)}"
        )

        start_time = time.monotonic()
        self._motion_started = True
        try:
            result = self.call_movesx(
                path,
                duration_sec=CENTER_PIVOT_RETURN_DURATION_SEC,
            )
        finally:
            self._motion_started = False
        elapsed = time.monotonic() - start_time

        if isinstance(result, (int, float)) and result < 0:
            raise RuntimeError(
                f"중심 고정 자세복원 movesx 실패 반환값={result}"
            )

        end_pose = self.current_pose_base()
        xyz_drift = end_pose[:3] - fixed_center_xyz
        orientation_error = self.rotation_distance_deg(
            end_pose[3:],
            self._spiral_start_pose[3:],
        )

        self.logger.info(
            f"스파이럴 중심 고정 주전자 자세복원 완료: "
            f"ret={result}, elapsed={elapsed:.3f}s"
        )
        self.logger.info(
            "중심 고정 결과: "
            f"spout XYZ drift=[{xyz_drift[0]:+.3f}, "
            f"{xyz_drift[1]:+.3f}, {xyz_drift[2]:+.3f}] mm, "
            f"orientation error={orientation_error:.3f} deg"
        )

        if float(np.linalg.norm(xyz_drift)) > 3.0:
            self.logger.warning(
                "중심 고정 회전 중 주둥이 위치 편차가 3 mm를 초과했습니다. "
                "pot TCP 위치와 MoveSX 경로 실행 상태를 확인하십시오."
            )

    def return_pot_and_release(self) -> None:
        """원래 파지 MoveL 좌표의 Base +Z 10 mm로 이동한 뒤 주전자를 놓는다."""
        # SYSTEM_POT_GRIP은 GripperDA_v1 TCP 기준이므로 먼저 기본 TCP로 복원한다.
        self.apply_tcp(DEFAULT_TCP_NAME)

        self.logger.info(
            "주전자 반환 시작: 원래 파지 접근 관절 자세로 이동"
        )
        self._motion_started = True
        try:
            result = self.movej(
                self.system_pot_grip_joint,
                radius=0.0,
                ra=self.DR_MV_RA_DUPLICATE,
            )
        finally:
            self._motion_started = False

        if isinstance(result, (int, float)) and result < 0:
            raise RuntimeError(
                f"주전자 파지 접근 관절 자세 이동 실패: ret={result}"
            )

        # 사용자가 교시한 원래 MoveL 파지 pose에서 Base Z만 +10 mm 적용한다.
        release_target_values = [float(value) for value in SYSTEM_POT_GRIP]
        release_target_values[2] += POT_RELEASE_BASE_Z_OFFSET_MM
        release_target = self.make_posx(release_target_values)

        self.logger.info(
            "주전자 배치 위치로 이동: 원래 파지 MoveL pose + Base Z 10 mm, "
            f"Base pose=[{', '.join(f'{value:.3f}' for value in release_target_values)}]"
        )

        self._motion_started = True
        try:
            result = self.movel(
                release_target,
                radius=0.0,
                ref=self.DR_BASE,
                mod=self.DR_MV_MOD_ABS,
                ra=self.DR_MV_RA_DUPLICATE,
            )
        finally:
            self._motion_started = False

        if isinstance(result, (int, float)) and result < 0:
            raise RuntimeError(f"주전자 배치 위치 MoveL 실패: ret={result}")

        release_pose = self.current_pose_base()
        release_error = np.array(release_target_values[:3]) - release_pose[:3]
        self.logger.info(
            "주전자 놓기 직전 TCP Base pose: "
            f"X={release_pose[0]:.3f}, Y={release_pose[1]:.3f}, "
            f"Z={release_pose[2]:.3f}, "
            f"XYZ 오차=[{release_error[0]:+.3f}, "
            f"{release_error[1]:+.3f}, {release_error[2]:+.3f}] mm"
        )

        self.handle_grip_open()
        time.sleep(POT_RELEASE_SETTLE_SEC)
        self.logger.info("주전자 놓기 완료: 그리퍼 열림")

    # -------------------------------------------------------------------------
    # 실행/정리
    # -------------------------------------------------------------------------

    def countdown(self) -> None:
        self.logger.warning(
            "실제 로봇이 움직입니다. 비상정지 버튼과 주전자 파지 상태를 확인하십시오."
        )
        for remaining in range(START_COUNTDOWN_SEC, 0, -1):
            self.logger.info(f"{remaining}초 후 시작")
            time.sleep(1.0)

    def run(self) -> None:
        self.configure_robot()
        self.countdown()

        if self.config.skip_pickup:
            self.logger.warning(
                "--skip-pickup: 현재 자세에서 바로 pot TCP 동시 보상 스파이럴을 시작합니다."
            )
        else:
            self.move_to_pour_start()

        self.run_compensated_spiral()

        # 사용자의 지정 순서:
        # 1) 내향 스파이럴 종료
        # 2) 종료 중심에서 pot TCP의 Base XYZ를 고정하고 주전자 자세만 시작 자세로 복원
        # 3) 원래 주전자 파지 MoveL 좌표의 Base +Z 10 mm로 이동
        # 4) 그리퍼를 열어 주전자를 놓음
        self.rotate_pot_back_at_spiral_center()
        self.return_pot_and_release()

        self.logger.info("프로그램 정상 종료")

    def safe_stop(self) -> None:
        self._closing = True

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
                    self.logger.info(f"종료 시 활성 TCP={active_symbol(self.get_tcp())}")
                except Exception:
                    pass
        finally:
            self.node.destroy_node()


# =============================================================================
# CLI / main
# =============================================================================


def parse_args(argv: Sequence[str]) -> PourConfig:
    parser = argparse.ArgumentParser(
        description="M0609 주전자 내향 스파이럴 + J6 등가 자세 + 주둥이 Base -Y/-Z 보상"
    )
    parser.add_argument(
        "--skip-pickup",
        action="store_true",
        help="기존 주전자 접근/파지를 생략하고 현재 자세에서 바로 실행",
    )
    parser.add_argument(
        "--radius",
        type=float,
        default=DEFAULT_RADIUS_MM,
        help=f"스파이럴 최대반경 mm (기본 {DEFAULT_RADIUS_MM})",
    )
    parser.add_argument(
        "--revolutions",
        type=float,
        default=DEFAULT_REVOLUTIONS,
        help=f"스파이럴 회전수 (기본 {DEFAULT_REVOLUTIONS})",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=DEFAULT_DURATION_SEC,
        help=f"스파이럴/기울임 시간 sec (기본 {DEFAULT_DURATION_SEC})",
    )
    parser.add_argument(
        "--j6-delta",
        type=float,
        default=DEFAULT_J6_DELTA_DEG,
        help=f"기울임에 사용할 Joint6 등가 회전 deg (기본 {DEFAULT_J6_DELTA_DEG})",
    )
    parser.add_argument(
        "--points",
        type=int,
        default=DEFAULT_PATH_POINTS,
        help=f"MoveSX 경유점 수 (기본 {DEFAULT_PATH_POINTS}, 최대 100)",
    )
    parser.add_argument(
        "--tool-name",
        type=str,
        default=TOOL_NAME,
        help=(
            "활성화할 Tool Weight 심볼 (기본 Tool Weight_gripper)"
        ),
    )

    namespace = parser.parse_args(list(argv))

    if not 0.0 < namespace.radius <= 100.0:
        parser.error("--radius는 0 초과 100 mm 이하여야 합니다.")
    if not 0.0 < namespace.revolutions <= 20.0:
        parser.error("--revolutions는 0 초과 20 이하여야 합니다.")
    if not 1.0 <= namespace.duration <= 120.0:
        parser.error("--duration은 1~120초 범위여야 합니다.")
    if not -120.0 <= namespace.j6_delta <= 120.0:
        parser.error("--j6-delta는 -120~120 deg 범위여야 합니다.")
    if not 20 <= namespace.points <= 100:
        parser.error("--points는 20~100 범위여야 합니다.")

    return PourConfig(
        radius_mm=float(namespace.radius),
        revolutions=float(namespace.revolutions),
        duration_sec=float(namespace.duration),
        j6_delta_deg=float(namespace.j6_delta),
        path_points=int(namespace.points),
        skip_pickup=bool(namespace.skip_pickup),
        tool_name=str(namespace.tool_name),
    )


def main(args: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=args)

    # ros2 run ... --ros-args 파라미터를 argparse가 읽지 않도록 제거한다.
    cli_args = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    config = parse_args(cli_args)

    controller: Optional[RealtimeSpiralPourController] = None
    exit_code = 0

    try:
        controller = RealtimeSpiralPourController(config)
        controller.run()
    except KeyboardInterrupt:
        exit_code = 130
        if controller is not None:
            controller.logger.warning("사용자 중단 감지")
            controller.safe_stop()
    except Exception as exc:
        exit_code = 1
        if controller is not None:
            controller.logger.error(f"실행 실패: {type(exc).__name__}: {exc}")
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