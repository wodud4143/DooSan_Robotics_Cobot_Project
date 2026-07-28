# #!/usr/bin/env python3
# # -*- coding: utf-8 -*-

# """
# grinder_handle_search_test.py

# Doosan M0609 + OnRobot RG2 그라인더 핸들 탐색/파지 테스트.

# 동작
# ====
# 1. 기존 System_handle_j 접근 자세로 이동
# 2. 그리퍼를 닫음
# 3. 기존 System_handle_l 좌표로 저속 접근하며 외력 감시
# 4. 고정 좌표에서 핸들을 찾지 못하면 사용자 좌표계 101의 원을 1회 탐색
# 5. 핸들 접촉 시 Quick Stop
# 6. System_handle_j 자세의 TCP 높이까지 수직 상승
# 7. 기존 그라인더 진행 방향의 접선으로 1.75 mm 이동
# 8. 그리퍼를 열고 상승한 거리만큼 다시 하강
# 9. 그리퍼를 닫아 핸들 파지
# 10. 터미널 확인 후 기존 분쇄 준비 자세 및 movec 1회전 테스트
# 11. 그리퍼를 열고 종료

# 주의
# ====
# - 실제 로봇이 움직입니다.
# - USER_COORD=101은 기존 그라인더 중심 사용자 좌표계여야 합니다.
# - System_handle_j는 관절 좌표이므로 fkin()으로 해당 자세의 TCP Base Z를 계산합니다.
# - 첫 실행은 저속으로 수행하고 비상정지 버튼을 확보하십시오.
# - app_type, ori 등 현재 DSR_ROBOT2에서 지원하지 않는 인수는 사용하지 않습니다.
# """

# from __future__ import annotations

# import math
# import sys
# import time
# from typing import Callable

# import rclpy
# import DR_init
# from dsr_msgs2.srv import MoveJoint, MoveStop


# # =============================================================================
# # 로봇 설정
# # =============================================================================

# ROBOT_ID = "dsr01"
# ROBOT_MODEL = "m0609"
# NODE_NAME = "grinder_handle_search_test"

# TOOL_NAME = "Tool Weight_gripper"
# TCP_NAME = "GripperDA_v1"
# USER_COORD = 101

# setattr(DR_init, "__dsr__id", ROBOT_ID)
# setattr(DR_init, "__dsr__model", ROBOT_MODEL)


# # =============================================================================
# # 테스트 파라미터
# # =============================================================================

# APPROACH_JOINT_VEL = 30.0
# APPROACH_JOINT_ACC = 50.0
# APPROACH_LINEAR_VEL = 20.0
# APPROACH_LINEAR_ACC = 40.0

# SEARCH_LINEAR_VEL = 25.0
# SEARCH_LINEAR_ACC = 35.0
# SEARCH_MAX_TIME_SEC = 25.0

# GRINDER_RADIUS_MM = 105.5
# RADIUS_TOLERANCE_MM = 25.0

# # 기존 원호 방향:
# # 시작점 → (0, -124.5) → (-124.5, 0)이므로 시계 방향
# SEARCH_DIRECTION = -1  # -1: CW, +1: CCW

# CONTACT_FORCE_N = 5.0
# EMERGENCY_FORCE_N = 15.0
# FORCE_BASELINE_SAMPLES = 25
# FORCE_SAMPLE_SEC = 0.02
# FORCE_CONFIRM_SAMPLES = 2
# FORCE_FILTER_ALPHA = 0.35
# CONTACT_IGNORE_SEC = 0.20

# # 탐지 후 기존 그라인더 회전 방향의 접선으로 이동할 거리
# TANGENTIAL_GRIP_OFFSET_MM = 18.5

# # 상승/하강 및 접선 보정 속도
# GRIP_REPOSITION_VEL = 4.0
# GRIP_REPOSITION_ACC = 8.0
# GRIP_SETTLE_SEC = 0.7

# SEARCH_STIFFNESS = [800.0, 800.0, 1200.0, 80.0, 80.0, 100.0]
# GRIND_STIFFNESS = [1500.0, 1500.0, 2500.0, 150.0, 150.0, 200.0]

# # MoveStop.srv의 DR_QSTOP
# QUICK_STOP_MODE = 1

# # check_motion()의 DR_STATE_IDLE
# MOTION_IDLE = 0


# class GrinderHandleSearchTest:
#     def __init__(self) -> None:
#         self.node = rclpy.create_node(
#             NODE_NAME,
#             namespace=ROBOT_ID,
#         )
#         # 클래스 메서드 안에서 DR_init.__dsr__node로 쓰면 Python의
#         # name mangling 때문에 _GrinderHandleSearchTest__dsr__node라는
#         # 잘못된 속성이 생성됩니다. 반드시 setattr()로 정확한 이름을 설정합니다.
#         setattr(DR_init, "__dsr__node", self.node)
#         self.logger = self.node.get_logger()

#         try:
#             import DSR_ROBOT2 as dsr
#         except ImportError as error:
#             raise RuntimeError(f"DSR_ROBOT2 import 실패: {error}") from error

#         self.dsr = dsr

#         # DSR API
#         self.movej = dsr.movej
#         self.movel = dsr.movel
#         self.movec = dsr.movec
#         self.amovel = dsr.amovel
#         self.amovec = dsr.amovec

#         self.task_compliance_ctrl = dsr.task_compliance_ctrl
#         self.release_compliance_ctrl = dsr.release_compliance_ctrl
#         self.set_stiffnessx = dsr.set_stiffnessx

#         self.set_digital_output = dsr.set_digital_output
#         self.set_tool = dsr.set_tool
#         self.set_tcp = dsr.set_tcp
#         self.get_tool = dsr.get_tool
#         self.get_tcp = dsr.get_tcp

#         self.get_tool_force = dsr.get_tool_force
#         self.get_current_posx = dsr.get_current_posx
#         self.fkin = dsr.fkin
#         self.check_motion = dsr.check_motion

#         self.set_singularity_handling = dsr.set_singularity_handling
#         self.set_velj = dsr.set_velj
#         self.set_accj = dsr.set_accj
#         self.set_velx = dsr.set_velx
#         self.set_accx = dsr.set_accx

#         self.wait = dsr.wait
#         self.posj = dsr.posj
#         self.posx = dsr.posx

#         self.DR_BASE = dsr.DR_BASE
#         self.DR_TOOL = dsr.DR_TOOL
#         self.DR_MV_MOD_ABS = dsr.DR_MV_MOD_ABS
#         self.DR_MV_RA_DUPLICATE = dsr.DR_MV_RA_DUPLICATE
#         self.DR_MV_RA_OVERRIDE = dsr.DR_MV_RA_OVERRIDE
#         self.DR_AVOID = dsr.DR_AVOID

#         self.ON = getattr(dsr, "ON", 1)
#         self.OFF = getattr(dsr, "OFF", 0)

#         self.compliance_active = False
#         self.motion_started = False

#         # 기존 커피 코드의 교시 좌표
#         self.System_handle_j = self.posj(
#             15.05, 35.75, 18.15, -1.7, 124.03, 13.38
#         )
#         self.System_handle_l = self.posx(
#             527.43, 129.24, 278.22, 121.84, -180.0, 120.1
#         )
#         self.System_grind_start_j = self.posj(
#             13.43, 31.67, 32.98, 0.19, 115.35, 11.45
#         )

#         self.Grind_via = self.posx(
#             0.0, -124.5, -5.0, 90.0, -179.99, 88.27
#         )
#         self.Grind_end = self.posx(
#             -124.5, 0.0, -5.0, 90.0, -179.99, 88.27
#         )

#         self._connect_services()

#     def _connect_services(self) -> None:
#         probe = self.node.create_client(MoveJoint, "motion/move_joint")
#         while not probe.wait_for_service(timeout_sec=1.0):
#             self.logger.info("MoveJoint 서비스 연결 대기 중...")
#         self.node.destroy_client(probe)

#         self.stop_client = self.node.create_client(
#             MoveStop,
#             "motion/move_stop",
#         )
#         while not self.stop_client.wait_for_service(timeout_sec=1.0):
#             self.logger.info("MoveStop 서비스 연결 대기 중...")

#     # -------------------------------------------------------------------------
#     # 그리퍼
#     # -------------------------------------------------------------------------

#     def grip_close(self) -> None:
#         self.set_digital_output(1, self.ON)
#         self.set_digital_output(2, self.OFF)

#     def jar_grip_open(self) -> None:
#         self.set_digital_output(1, self.OFF)
#         self.set_digital_output(2, self.ON)

#     # -------------------------------------------------------------------------
#     # 정지 / 상태
#     # -------------------------------------------------------------------------

#     def quick_stop(self) -> None:
#         request = MoveStop.Request()
#         request.stop_mode = QUICK_STOP_MODE

#         future = self.stop_client.call_async(request)
#         rclpy.spin_until_future_complete(self.node, future)

#         result = future.result()
#         if result is None or not result.success:
#             raise RuntimeError("MoveStop Quick Stop 호출 실패")

#         self.motion_started = False

#     def wait_until_idle(self, timeout_sec: float = 4.0) -> None:
#         deadline = time.monotonic() + timeout_sec

#         while rclpy.ok():
#             state = int(self.check_motion())

#             if state == MOTION_IDLE:
#                 return

#             if time.monotonic() >= deadline:
#                 raise TimeoutError(
#                     f"{timeout_sec:.1f}초 내 모션 IDLE 전환 실패"
#                 )

#             time.sleep(0.03)

#     # -------------------------------------------------------------------------
#     # 외력
#     # -------------------------------------------------------------------------

#     def read_force_xyz(self) -> tuple[float, float, float]:
#         value = self.get_tool_force(self.DR_TOOL)

#         if not isinstance(value, (list, tuple)) or len(value) < 3:
#             raise RuntimeError(
#                 f"get_tool_force() 반환값 오류: {value!r}"
#             )

#         result = tuple(float(value[index]) for index in range(3))

#         if not all(math.isfinite(component) for component in result):
#             raise RuntimeError(f"유효하지 않은 외력값: {result!r}")

#         return result

#     def measure_force_baseline(self) -> tuple[float, float, float]:
#         samples: list[tuple[float, float, float]] = []

#         for _ in range(FORCE_BASELINE_SAMPLES):
#             samples.append(self.read_force_xyz())
#             time.sleep(FORCE_SAMPLE_SEC)

#         baseline = tuple(
#             sum(sample[axis] for sample in samples) / len(samples)
#             for axis in range(3)
#         )

#         self.logger.info(
#             "외력 기준값: "
#             f"Fx={baseline[0]:.3f}, "
#             f"Fy={baseline[1]:.3f}, "
#             f"Fz={baseline[2]:.3f} N"
#         )
#         return baseline

#     @staticmethod
#     def force_delta_norm(
#         force: tuple[float, float, float],
#         baseline: tuple[float, float, float],
#     ) -> float:
#         return math.sqrt(
#             sum(
#                 (force[axis] - baseline[axis]) ** 2
#                 for axis in range(3)
#             )
#         )

#     def run_force_aware_motion(
#         self,
#         *,
#         name: str,
#         start_motion: Callable[[], int],
#         timeout_sec: float,
#     ) -> bool:
#         """비동기 모션 중 외력 접촉 감지.

#         True: 접촉 후 정지
#         False: 접촉 없이 모션 완료
#         """
#         baseline = self.measure_force_baseline()
#         filtered_delta = 0.0
#         consecutive = 0
#         started_at = time.monotonic()
#         last_log_at = 0.0
#         saw_active_motion = False

#         result = start_motion()
#         if result != 0:
#             raise RuntimeError(
#                 f"{name} 비동기 모션 시작 실패: ret={result}"
#             )

#         self.motion_started = True

#         self.logger.info(
#             f"{name} 시작 — 접촉 {CONTACT_FORCE_N:.1f} N, "
#             f"비상 {EMERGENCY_FORCE_N:.1f} N"
#         )

#         while rclpy.ok():
#             now = time.monotonic()
#             elapsed = now - started_at

#             force = self.read_force_xyz()
#             raw_delta = self.force_delta_norm(force, baseline)
#             filtered_delta = (
#                 FORCE_FILTER_ALPHA * raw_delta
#                 + (1.0 - FORCE_FILTER_ALPHA) * filtered_delta
#             )

#             if now - last_log_at >= 0.20:
#                 self.logger.info(
#                     f"{name}: ΔF={filtered_delta:.2f} N, "
#                     f"raw={raw_delta:.2f} N"
#                 )
#                 last_log_at = now

#             if elapsed >= CONTACT_IGNORE_SEC:
#                 if filtered_delta >= EMERGENCY_FORCE_N:
#                     self.quick_stop()
#                     self.wait_until_idle()
#                     raise RuntimeError(
#                         f"{name} 중 비상 외력 "
#                         f"{filtered_delta:.2f} N 감지"
#                     )

#                 if filtered_delta >= CONTACT_FORCE_N:
#                     consecutive += 1
#                 else:
#                     consecutive = 0

#                 if consecutive >= FORCE_CONFIRM_SAMPLES:
#                     self.logger.info(
#                         f"{name}: 핸들 접촉 감지 "
#                         f"ΔF={filtered_delta:.2f} N"
#                     )
#                     self.quick_stop()
#                     self.wait_until_idle()
#                     return True

#             motion_state = int(self.check_motion())

#             if motion_state != MOTION_IDLE:
#                 saw_active_motion = True

#             if saw_active_motion and motion_state == MOTION_IDLE:
#                 self.motion_started = False
#                 self.logger.info(f"{name}: 접촉 없이 모션 완료")
#                 return False

#             if elapsed >= timeout_sec:
#                 self.quick_stop()
#                 self.wait_until_idle()
#                 raise TimeoutError(
#                     f"{name} 제한시간 {timeout_sec:.1f}초 초과"
#                 )

#             time.sleep(FORCE_SAMPLE_SEC)

#         raise KeyboardInterrupt

#     # -------------------------------------------------------------------------
#     # 위치 / 원호 계산
#     # -------------------------------------------------------------------------

#     def get_pose(self, ref: int) -> list[float]:
#         pose, solution = self.get_current_posx(ref=ref)

#         if pose is None:
#             raise RuntimeError(
#                 f"좌표계 {ref}의 현재 pose 읽기 실패"
#             )

#         values = [float(value) for value in pose]

#         if len(values) != 6:
#             raise RuntimeError(
#                 f"현재 pose 길이 오류: {values!r}"
#             )

#         self.logger.info(
#             f"현재 pose(ref={ref}, sol={solution}): "
#             f"{[round(value, 3) for value in values]}"
#         )

#         return values

#     def get_pose_in_user_coord(self) -> list[float]:
#         return self.get_pose(USER_COORD)

#     def get_system_handle_j_tcp_base_z(self) -> float:
#         """System_handle_j 자세의 TCP Base Z를 순기구학으로 계산한다."""
#         pose = self.fkin(
#             self.System_handle_j,
#             ref=self.DR_BASE,
#         )

#         if pose is None:
#             raise RuntimeError(
#                 "System_handle_j의 순기구학 계산 결과가 없습니다."
#             )

#         values = [float(value) for value in pose]

#         if len(values) != 6:
#             raise RuntimeError(
#                 f"System_handle_j fkin 결과 길이 오류: {values!r}"
#             )

#         lift_z = values[2]
#         self.logger.info(
#             f"System_handle_j의 TCP Base Z={lift_z:.3f} mm"
#         )
#         return lift_z

#     def make_circle_point(
#         self,
#         theta: float,
#         *,
#         z: float,
#         orientation: tuple[float, float, float],
#     ):
#         return self.posx(
#             GRINDER_RADIUS_MM * math.cos(theta),
#             GRINDER_RADIUS_MM * math.sin(theta),
#             z,
#             orientation[0],
#             orientation[1],
#             orientation[2],
#         )

#     # -------------------------------------------------------------------------
#     # 컴플라이언스
#     # -------------------------------------------------------------------------

#     def enter_search_compliance(self) -> None:
#         self.task_compliance_ctrl()
#         self.compliance_active = True
#         time.sleep(0.30)

#         self.set_stiffnessx(
#             SEARCH_STIFFNESS,
#             time=0.5,
#         )
#         time.sleep(0.15)

#     def leave_compliance(self) -> None:
#         if not self.compliance_active:
#             return

#         self.release_compliance_ctrl()
#         self.compliance_active = False
#         time.sleep(0.20)

#     # -------------------------------------------------------------------------
#     # 핸들 탐색 / 파지
#     # -------------------------------------------------------------------------

#     def search_handle_on_circle(self) -> bool:
#         current = self.get_pose_in_user_coord()
#         x, y, z, a, b, c = current

#         measured_radius = math.hypot(x, y)
#         radius_error = abs(measured_radius - GRINDER_RADIUS_MM)

#         self.logger.info(
#             f"현재 반경={measured_radius:.3f} mm, "
#             f"기준={GRINDER_RADIUS_MM:.3f} mm, "
#             f"오차={radius_error:.3f} mm"
#         )

#         if radius_error > RADIUS_TOLERANCE_MM:
#             raise RuntimeError(
#                 "현재 TCP가 그라인더 탐색 원호에서 벗어났습니다. "
#                 f"반경 오차={radius_error:.2f} mm"
#             )

#         theta0 = math.atan2(y, x)
#         direction = float(SEARCH_DIRECTION)
#         orientation = (a, b, c)

#         via = self.make_circle_point(
#             theta0 + direction * math.pi / 2.0,
#             z=z,
#             orientation=orientation,
#         )
#         end = self.make_circle_point(
#             theta0 + direction * math.pi,
#             z=z,
#             orientation=orientation,
#         )

#         self.logger.info(
#             f"원호 탐색 시작각={math.degrees(theta0):.2f}°, "
#             f"방향={'CW' if SEARCH_DIRECTION < 0 else 'CCW'}"
#         )

#         return self.run_force_aware_motion(
#             name="원호 핸들 탐색",
#             start_motion=lambda: self.amovec(
#                 via,
#                 end,
#                 vel=SEARCH_LINEAR_VEL,
#                 acc=SEARCH_LINEAR_ACC,
#                 radius=0.0,
#                 ref=USER_COORD,
#                 angle=[360.0, 0.0],
#                 ra=self.DR_MV_RA_OVERRIDE,
#             ),
#             timeout_sec=SEARCH_MAX_TIME_SEC,
#         )

#     def move_from_contact_to_grip_center(self) -> None:
#         """탐지 후 상승 → 접선 1.75 mm → 열기 → 하강 → 파지."""
#         contact_user = self.get_pose(USER_COORD)
#         contact_base = self.get_pose(self.DR_BASE)

#         ux, uy, uz, ua, ub, uc = contact_user
#         bx, by, bz, ba, bb, bc = contact_base

#         theta = math.atan2(uy, ux)

#         # 기존 그라인더 탐색/회전 방향으로 고정된 접선 벡터
#         tangent_x = SEARCH_DIRECTION * (-math.sin(theta))
#         tangent_y = SEARCH_DIRECTION * math.cos(theta)

#         lift_base_z = self.get_system_handle_j_tcp_base_z()
#         lift_distance = lift_base_z - bz

#         if lift_distance <= 0.0:
#             raise RuntimeError(
#                 "System_handle_j의 TCP 높이가 현재 접촉 위치보다 높지 않습니다. "
#                 f"contact_z={bz:.3f}, target_z={lift_base_z:.3f}"
#             )

#         self.logger.info(
#             f"접촉 후 {lift_distance:.3f} mm 상승 후 "
#             f"진행 방향 접선으로 {TANGENTIAL_GRIP_OFFSET_MM:.3f} mm 이동"
#         )

#         # 1. 접촉 위치의 Base X/Y와 자세를 유지하고 목표 Z까지만 상승
#         lifted_base = self.posx(
#             bx,
#             by,
#             lift_base_z,
#             ba,
#             bb,
#             bc,
#         )

#         self.movel(
#             lifted_base,
#             vel=GRIP_REPOSITION_VEL,
#             acc=GRIP_REPOSITION_ACC,
#             radius=0.0,
#             ref=self.DR_BASE,
#             mod=self.DR_MV_MOD_ABS,
#             ra=self.DR_MV_RA_DUPLICATE,
#         )

#         # 2. 상승한 위치에서 기존 진행 방향 접선으로 1.75 mm 이동
#         lifted_user = self.get_pose(USER_COORD)
#         lx, ly, lz, la, lb, lc = lifted_user

#         shifted_lifted_user = self.posx(
#             lx + tangent_x * TANGENTIAL_GRIP_OFFSET_MM,
#             ly + tangent_y * TANGENTIAL_GRIP_OFFSET_MM,
#             lz,
#             la,
#             lb,
#             lc,
#         )

#         self.movel(
#             shifted_lifted_user,
#             vel=GRIP_REPOSITION_VEL,
#             acc=GRIP_REPOSITION_ACC,
#             radius=0.0,
#             ref=USER_COORD,
#             mod=self.DR_MV_MOD_ABS,
#             ra=self.DR_MV_RA_DUPLICATE,
#         )

#         # 3. 핸들 위쪽에서 그리퍼 열기
#         self.jar_grip_open()
#         self.wait(0.5)

#         # 4. 접촉 높이로 다시 하강
#         #    X/Y는 탐색 진행 방향으로 1.75 mm 이동한 위치를 유지
#         grip_target_user = self.posx(
#             ux + tangent_x * TANGENTIAL_GRIP_OFFSET_MM,
#             uy + tangent_y * TANGENTIAL_GRIP_OFFSET_MM,
#             uz,
#             ua,
#             ub,
#             uc,
#         )

#         self.movel(
#             grip_target_user,
#             vel=GRIP_REPOSITION_VEL,
#             acc=GRIP_REPOSITION_ACC,
#             radius=0.0,
#             ref=USER_COORD,
#             mod=self.DR_MV_MOD_ABS,
#             ra=self.DR_MV_RA_DUPLICATE,
#         )

#         # 5. 하강 완료 후 파지
#         self.grip_close()
#         self.wait(GRIP_SETTLE_SEC)

#         self.logger.info(
#             "상승 → 접선 1.75 mm → 열기 → 하강 → 파지 완료"
#         )

#     # -------------------------------------------------------------------------
#     # 기존 분쇄 동작 1회전
#     # -------------------------------------------------------------------------

#     def grind_one_turn_test(self) -> None:
#         self.logger.info("기존 분쇄 준비 자세로 이동")

#         self.movej(
#             self.System_grind_start_j,
#             vel=APPROACH_JOINT_VEL,
#             acc=APPROACH_JOINT_ACC,
#             radius=0.0,
#             ra=self.DR_MV_RA_DUPLICATE,
#         )

#         self.task_compliance_ctrl()
#         self.compliance_active = True
#         time.sleep(0.30)

#         self.set_stiffnessx(
#             GRIND_STIFFNESS,
#             time=0.5,
#         )
#         time.sleep(0.15)

#         self.logger.info("기존 movec 경로로 1회전 테스트")

#         self.movec(
#             self.Grind_via,
#             self.Grind_end,
#             vel=10.0,
#             acc=20.0,
#             radius=0.0,
#             ref=USER_COORD,
#             angle=[360.0, 0.0],
#             ra=self.DR_MV_RA_OVERRIDE,
#         )

#         self.leave_compliance()
#         self.jar_grip_open()

#         self.logger.info("1회전 테스트 및 핸들 해제 완료")

#     # -------------------------------------------------------------------------
#     # 초기 설정
#     # -------------------------------------------------------------------------

#     def configure_robot(self) -> None:
#         self.set_singularity_handling(self.DR_AVOID)
#         self.set_velj(20.0)
#         self.set_accj(35.0)
#         self.set_velx(80.0, 25.0)
#         self.set_accx(300.0, 100.0)

#         tool_ret = self.set_tool(TOOL_NAME)
#         tcp_ret = self.set_tcp(TCP_NAME)

#         active_tool = self.get_tool()
#         active_tcp = self.get_tcp()

#         self.logger.info(
#             f"set_tool ret={tool_ret}, "
#             f"요청={TOOL_NAME}, 실제={active_tool}"
#         )
#         self.logger.info(
#             f"set_tcp ret={tcp_ret}, "
#             f"요청={TCP_NAME}, 실제={active_tcp}"
#         )

#         if active_tool != TOOL_NAME or active_tcp != TCP_NAME:
#             raise RuntimeError(
#                 "Tool/TCP 활성화 실패. "
#                 "티치펜던트 등록 이름을 확인하십시오."
#             )

#     # -------------------------------------------------------------------------
#     # 테스트 본체
#     # -------------------------------------------------------------------------

#     def run(self) -> None:
#         self.configure_robot()

#         print()
#         print("=" * 78)
#         print("그라인더 핸들 탐색 테스트")
#         print(f"- 접촉 기준: {CONTACT_FORCE_N:.1f} N")
#         print(f"- 탐색 반경: {GRINDER_RADIUS_MM:.1f} mm")
#         print(
#             f"- 탐지 후 접선 이동: "
#             f"{TANGENTIAL_GRIP_OFFSET_MM:.2f} mm"
#         )
#         print("- 비상정지 버튼을 확보하고 작업 공간을 확인하십시오.")
#         print("=" * 78)

#         answer = input(
#             "Enter를 누르면 실제 로봇 테스트를 시작합니다. "
#             "q 입력 시 종료: "
#         )
#         if answer.strip().lower() == "q":
#             self.logger.info("사용자 취소")
#             return

#         # 1. 기존 핸들 접근 자세
#         self.logger.info("1단계: System_handle_j로 이동")

#         self.movej(
#             self.System_handle_j,
#             vel=APPROACH_JOINT_VEL,
#             acc=APPROACH_JOINT_ACC,
#             radius=0.0,
#             ra=self.DR_MV_RA_DUPLICATE,
#         )

#         # 2. 닫힌 그리퍼로 기존 핸들 좌표 접근
#         self.logger.info(
#             "2단계: 그리퍼를 닫고 "
#             "System_handle_l로 접촉 탐색"
#         )

#         self.grip_close()
#         self.wait(0.5)
#         self.enter_search_compliance()

#         contact_found = self.run_force_aware_motion(
#             name="고정 핸들 좌표 접근",
#             start_motion=lambda: self.amovel(
#                 self.System_handle_l,
#                 vel=APPROACH_LINEAR_VEL,
#                 acc=APPROACH_LINEAR_ACC,
#                 radius=0.0,
#                 ref=self.DR_BASE,
#                 mod=self.DR_MV_MOD_ABS,
#                 ra=self.DR_MV_RA_DUPLICATE,
#             ),
#             timeout_sec=15.0,
#         )

#         # 3. 고정 위치에 핸들이 없으면 원호 탐색
#         if not contact_found:
#             self.logger.info(
#                 "고정 좌표에 핸들이 없습니다. "
#                 "사용자 좌표계 101 원호 탐색 시작"
#             )
#             contact_found = self.search_handle_on_circle()

#         if not contact_found:
#             raise RuntimeError(
#                 "한 바퀴 동안 그라인더 핸들을 찾지 못했습니다."
#             )

#         # 4. 접촉 후 보정·파지
#         self.leave_compliance()

#         self.logger.info(
#             "3단계: 상승 → 접선 1.75 mm → 열기 → 하강 → 파지"
#         )
#         self.move_from_contact_to_grip_center()

#         print()
#         print("핸들 파지 명령까지 완료했습니다.")

#         answer = input(
#             "핸들이 정상적으로 잡혔으면 Enter를 눌러 "
#             "1회전 테스트를 실행합니다. "
#             "q 입력 시 현재 위치에서 종료: "
#         )

#         if answer.strip().lower() == "q":
#             self.logger.info("1회전 테스트 생략")
#             return

#         self.grind_one_turn_test()
#         self.logger.info("그라인더 핸들 탐색 테스트 완료")

#     # -------------------------------------------------------------------------
#     # 종료
#     # -------------------------------------------------------------------------

#     def emergency_cleanup(self) -> None:
#         if self.motion_started:
#             try:
#                 self.quick_stop()
#                 self.wait_until_idle()
#             except Exception as error:
#                 self.logger.error(f"긴급 정지 실패: {error}")

#         if self.compliance_active:
#             try:
#                 self.release_compliance_ctrl()
#                 self.compliance_active = False
#             except Exception as error:
#                 self.logger.error(f"컴플라이언스 해제 실패: {error}")

#     def shutdown(self) -> None:
#         try:
#             self.stop_client.destroy()
#         except Exception:
#             pass

#         self.node.destroy_node()


# def main(args=None) -> None:
#     rclpy.init(args=args)
#     test: GrinderHandleSearchTest | None = None

#     try:
#         test = GrinderHandleSearchTest()
#         test.run()

#     except KeyboardInterrupt:
#         if test is not None:
#             test.logger.warning("사용자 중단 감지")
#             test.emergency_cleanup()

#     except Exception as error:
#         if test is not None:
#             test.logger.error(
#                 f"테스트 오류: "
#                 f"{type(error).__name__}: {error}"
#             )
#             test.emergency_cleanup()
#         raise

#     finally:
#         if test is not None:
#             test.shutdown()

#         if rclpy.ok():
#             rclpy.shutdown()


# if __name__ == "__main__":
#     main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
grinder_handle_search_test.py

Doosan M0609 + OnRobot RG2 그라인더 핸들 탐색/파지 테스트.

동작
====
1. 기존 System_handle_j 접근 자세로 이동
2. 그리퍼를 닫음
3. 기존 System_handle_l 좌표로 저속 접근하며 외력 감시
4. 고정 좌표에서 핸들을 찾지 못하면 사용자 좌표계 101의 원을 1회 탐색
5. 핸들 접촉 시 Quick Stop
6. System_handle_j 자세의 TCP 높이까지 수직 상승
7. 기존 그라인더 진행 방향의 접선으로 1.75 mm 이동
8. 그리퍼를 열고 상승한 거리만큼 다시 하강
9. 그리퍼를 닫아 핸들 파지
10. 터미널 확인 후 기존 분쇄 준비 자세 및 movec 1회전 테스트
11. 그리퍼를 열고 종료

주의
====
- 실제 로봇이 움직입니다.
- USER_COORD=101은 기존 그라인더 중심 사용자 좌표계여야 합니다.
- System_handle_j는 관절 좌표이므로 fkin()으로 해당 자세의 TCP Base Z를 계산합니다.
- 첫 실행은 저속으로 수행하고 비상정지 버튼을 확보하십시오.
- app_type, ori 등 현재 DSR_ROBOT2에서 지원하지 않는 인수는 사용하지 않습니다.
"""

from __future__ import annotations

import math
import sys
import time
from typing import Callable

import rclpy
import DR_init
from dsr_msgs2.srv import MoveJoint, MoveStop


# =============================================================================
# 로봇 설정
# =============================================================================

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
NODE_NAME = "grinder_handle_search_test"

TOOL_NAME = "Tool Weight_gripper"
TCP_NAME = "GripperDA_v1"
USER_COORD = 101

setattr(DR_init, "__dsr__id", ROBOT_ID)
setattr(DR_init, "__dsr__model", ROBOT_MODEL)


# =============================================================================
# 테스트 파라미터
# =============================================================================

APPROACH_JOINT_VEL = 40.0
APPROACH_JOINT_ACC = 60.0
APPROACH_LINEAR_VEL = 30.0
APPROACH_LINEAR_ACC = 50.0

SEARCH_LINEAR_VEL = 50.0
SEARCH_LINEAR_ACC = 50.0
SEARCH_MAX_TIME_SEC = 25.0

GRINDER_RADIUS_MM = 124.5
RADIUS_TOLERANCE_MM = 25.0

# 기존 원호 방향:
# 시작점 → (0, -124.5) → (-124.5, 0)이므로 시계 방향
SEARCH_DIRECTION = -1  # -1: CW, +1: CCW

CONTACT_FORCE_N = 4.5
EMERGENCY_FORCE_N = 15.0
FORCE_BASELINE_SAMPLES = 25
FORCE_SAMPLE_SEC = 0.02
FORCE_CONFIRM_SAMPLES = 2
FORCE_FILTER_ALPHA = 0.35
CONTACT_IGNORE_SEC = 0.20

# 탐지 후 기존 그라인더 회전 방향의 접선으로 이동할 거리
TANGENTIAL_GRIP_OFFSET_MM = 18.5

# 상승/하강 및 접선 보정 속도
GRIP_REPOSITION_VEL = 10.0
GRIP_REPOSITION_ACC = 16.0
GRIP_SETTLE_SEC = 0.7

SEARCH_STIFFNESS = [800.0, 800.0, 1200.0, 80.0, 80.0, 100.0]
GRIND_STIFFNESS = [1500.0, 1500.0, 2500.0, 150.0, 150.0, 200.0]

# MoveStop.srv의 DR_QSTOP
QUICK_STOP_MODE = 1

# check_motion()의 DR_STATE_IDLE
MOTION_IDLE = 0


class GrinderHandleSearchTest:
    def __init__(self) -> None:
        self.node = rclpy.create_node(
            NODE_NAME,
            namespace=ROBOT_ID,
        )
        # 클래스 메서드 안에서 DR_init.__dsr__node로 쓰면 Python의
        # name mangling 때문에 _GrinderHandleSearchTest__dsr__node라는
        # 잘못된 속성이 생성됩니다. 반드시 setattr()로 정확한 이름을 설정합니다.
        setattr(DR_init, "__dsr__node", self.node)
        self.logger = self.node.get_logger()

        try:
            import DSR_ROBOT2 as dsr
        except ImportError as error:
            raise RuntimeError(f"DSR_ROBOT2 import 실패: {error}") from error

        self.dsr = dsr

        # DSR API
        self.movej = dsr.movej
        self.movel = dsr.movel
        self.movec = dsr.movec
        self.amovel = dsr.amovel
        self.amovec = dsr.amovec

        self.task_compliance_ctrl = dsr.task_compliance_ctrl
        self.release_compliance_ctrl = dsr.release_compliance_ctrl
        self.set_stiffnessx = dsr.set_stiffnessx

        self.set_digital_output = dsr.set_digital_output
        self.set_tool = dsr.set_tool
        self.set_tcp = dsr.set_tcp
        self.get_tool = dsr.get_tool
        self.get_tcp = dsr.get_tcp

        self.get_tool_force = dsr.get_tool_force
        self.get_current_posx = dsr.get_current_posx
        self.fkin = dsr.fkin
        self.check_motion = dsr.check_motion

        self.set_singularity_handling = dsr.set_singularity_handling
        self.set_velj = dsr.set_velj
        self.set_accj = dsr.set_accj
        self.set_velx = dsr.set_velx
        self.set_accx = dsr.set_accx

        self.wait = dsr.wait
        self.posj = dsr.posj
        self.posx = dsr.posx

        self.DR_BASE = dsr.DR_BASE
        self.DR_TOOL = dsr.DR_TOOL
        self.DR_MV_MOD_ABS = dsr.DR_MV_MOD_ABS
        self.DR_MV_RA_DUPLICATE = dsr.DR_MV_RA_DUPLICATE
        self.DR_MV_RA_OVERRIDE = dsr.DR_MV_RA_OVERRIDE
        self.DR_AVOID = dsr.DR_AVOID

        self.ON = getattr(dsr, "ON", 1)
        self.OFF = getattr(dsr, "OFF", 0)

        self.compliance_active = False
        self.motion_started = False

        # 기존 커피 코드의 교시 좌표
        self.System_handle_j = self.posj(
            15.05, 35.75, 18.15, -1.7, 124.03, 13.38
        )
        self.System_handle_l = self.posx(
            527.43, 129.24, 278.22, 121.84, -180.0, 120.1
        )
        # 현재 위치 시작 방식에서는 아래 고정 분쇄 시작 자세를 사용하지 않습니다.
        self.System_grind_start_j = self.posj(
            13.43, 31.67, 32.98, 0.19, 115.35, 11.45
        )

        self.Grind_via = self.posx(
            0.0, -124.5, -5.0, 90.0, -179.99, 88.27
        )
        self.Grind_end = self.posx(
            -124.5, 0.0, -5.0, 90.0, -179.99, 88.27
        )

        self._connect_services()

    def _connect_services(self) -> None:
        probe = self.node.create_client(MoveJoint, "motion/move_joint")
        while not probe.wait_for_service(timeout_sec=1.0):
            self.logger.info("MoveJoint 서비스 연결 대기 중...")
        self.node.destroy_client(probe)

        self.stop_client = self.node.create_client(
            MoveStop,
            "motion/move_stop",
        )
        while not self.stop_client.wait_for_service(timeout_sec=1.0):
            self.logger.info("MoveStop 서비스 연결 대기 중...")

    # -------------------------------------------------------------------------
    # 그리퍼
    # -------------------------------------------------------------------------

    def grip_close(self) -> None:
        self.set_digital_output(1, self.ON)
        self.set_digital_output(2, self.OFF)

    def jar_grip_open(self) -> None:
        self.set_digital_output(1, self.OFF)
        self.set_digital_output(2, self.ON)

    # -------------------------------------------------------------------------
    # 정지 / 상태
    # -------------------------------------------------------------------------

    def quick_stop(self) -> None:
        request = MoveStop.Request()
        request.stop_mode = QUICK_STOP_MODE

        future = self.stop_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future)

        result = future.result()
        if result is None or not result.success:
            raise RuntimeError("MoveStop Quick Stop 호출 실패")

        self.motion_started = False

    def wait_until_idle(self, timeout_sec: float = 4.0) -> None:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok():
            state = int(self.check_motion())

            if state == MOTION_IDLE:
                return

            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"{timeout_sec:.1f}초 내 모션 IDLE 전환 실패"
                )

            time.sleep(0.03)

    # -------------------------------------------------------------------------
    # 외력
    # -------------------------------------------------------------------------

    def read_force_xyz(self) -> tuple[float, float, float]:
        value = self.get_tool_force(self.DR_TOOL)

        if not isinstance(value, (list, tuple)) or len(value) < 3:
            raise RuntimeError(
                f"get_tool_force() 반환값 오류: {value!r}"
            )

        result = tuple(float(value[index]) for index in range(3))

        if not all(math.isfinite(component) for component in result):
            raise RuntimeError(f"유효하지 않은 외력값: {result!r}")

        return result

    def measure_force_baseline(self) -> tuple[float, float, float]:
        samples: list[tuple[float, float, float]] = []

        for _ in range(FORCE_BASELINE_SAMPLES):
            samples.append(self.read_force_xyz())
            time.sleep(FORCE_SAMPLE_SEC)

        baseline = tuple(
            sum(sample[axis] for sample in samples) / len(samples)
            for axis in range(3)
        )

        self.logger.info(
            "외력 기준값: "
            f"Fx={baseline[0]:.3f}, "
            f"Fy={baseline[1]:.3f}, "
            f"Fz={baseline[2]:.3f} N"
        )
        return baseline

    @staticmethod
    def force_delta_norm(
        force: tuple[float, float, float],
        baseline: tuple[float, float, float],
    ) -> float:
        return math.sqrt(
            sum(
                (force[axis] - baseline[axis]) ** 2
                for axis in range(3)
            )
        )

    def run_force_aware_motion(
        self,
        *,
        name: str,
        start_motion: Callable[[], int],
        timeout_sec: float,
    ) -> bool:
        """비동기 모션 중 외력 접촉 감지.

        True: 접촉 후 정지
        False: 접촉 없이 모션 완료
        """
        baseline = self.measure_force_baseline()
        filtered_delta = 0.0
        consecutive = 0
        started_at = time.monotonic()
        last_log_at = 0.0
        saw_active_motion = False

        result = start_motion()
        if result != 0:
            raise RuntimeError(
                f"{name} 비동기 모션 시작 실패: ret={result}"
            )

        self.motion_started = True

        self.logger.info(
            f"{name} 시작 — 접촉 {CONTACT_FORCE_N:.1f} N, "
            f"비상 {EMERGENCY_FORCE_N:.1f} N"
        )

        while rclpy.ok():
            now = time.monotonic()
            elapsed = now - started_at

            force = self.read_force_xyz()
            raw_delta = self.force_delta_norm(force, baseline)
            filtered_delta = (
                FORCE_FILTER_ALPHA * raw_delta
                + (1.0 - FORCE_FILTER_ALPHA) * filtered_delta
            )

            if now - last_log_at >= 0.20:
                self.logger.info(
                    f"{name}: ΔF={filtered_delta:.2f} N, "
                    f"raw={raw_delta:.2f} N"
                )
                last_log_at = now

            if elapsed >= CONTACT_IGNORE_SEC:
                if filtered_delta >= EMERGENCY_FORCE_N:
                    self.quick_stop()
                    self.wait_until_idle()
                    raise RuntimeError(
                        f"{name} 중 비상 외력 "
                        f"{filtered_delta:.2f} N 감지"
                    )

                if filtered_delta >= CONTACT_FORCE_N:
                    consecutive += 1
                else:
                    consecutive = 0

                if consecutive >= FORCE_CONFIRM_SAMPLES:
                    self.logger.info(
                        f"{name}: 핸들 접촉 감지 "
                        f"ΔF={filtered_delta:.2f} N"
                    )
                    self.quick_stop()
                    self.wait_until_idle()
                    return True

            motion_state = int(self.check_motion())

            if motion_state != MOTION_IDLE:
                saw_active_motion = True

            if saw_active_motion and motion_state == MOTION_IDLE:
                self.motion_started = False
                self.logger.info(f"{name}: 접촉 없이 모션 완료")
                return False

            if elapsed >= timeout_sec:
                self.quick_stop()
                self.wait_until_idle()
                raise TimeoutError(
                    f"{name} 제한시간 {timeout_sec:.1f}초 초과"
                )

            time.sleep(FORCE_SAMPLE_SEC)

        raise KeyboardInterrupt

    # -------------------------------------------------------------------------
    # 위치 / 원호 계산
    # -------------------------------------------------------------------------

    def get_pose(self, ref: int) -> list[float]:
        pose, solution = self.get_current_posx(ref=ref)

        if pose is None:
            raise RuntimeError(
                f"좌표계 {ref}의 현재 pose 읽기 실패"
            )

        values = [float(value) for value in pose]

        if len(values) != 6:
            raise RuntimeError(
                f"현재 pose 길이 오류: {values!r}"
            )

        self.logger.info(
            f"현재 pose(ref={ref}, sol={solution}): "
            f"{[round(value, 3) for value in values]}"
        )

        return values

    def get_pose_in_user_coord(self) -> list[float]:
        return self.get_pose(USER_COORD)

    def get_system_handle_j_tcp_base_z(self) -> float:
        """System_handle_j 자세의 TCP Base Z를 순기구학으로 계산한다."""
        pose = self.fkin(
            self.System_handle_j,
            ref=self.DR_BASE,
        )

        if pose is None:
            raise RuntimeError(
                "System_handle_j의 순기구학 계산 결과가 없습니다."
            )

        values = [float(value) for value in pose]

        if len(values) != 6:
            raise RuntimeError(
                f"System_handle_j fkin 결과 길이 오류: {values!r}"
            )

        lift_z = values[2]
        self.logger.info(
            f"System_handle_j의 TCP Base Z={lift_z:.3f} mm"
        )
        return lift_z

    def make_circle_point(
        self,
        theta: float,
        *,
        z: float,
        orientation: tuple[float, float, float],
    ):
        return self.posx(
            GRINDER_RADIUS_MM * math.cos(theta),
            GRINDER_RADIUS_MM * math.sin(theta),
            z,
            orientation[0],
            orientation[1],
            orientation[2],
        )

    # -------------------------------------------------------------------------
    # 컴플라이언스
    # -------------------------------------------------------------------------

    def enter_search_compliance(self) -> None:
        self.task_compliance_ctrl()
        self.compliance_active = True
        time.sleep(0.30)

        self.set_stiffnessx(
            SEARCH_STIFFNESS,
            time=0.5,
        )
        time.sleep(0.15)

    def leave_compliance(self) -> None:
        if not self.compliance_active:
            return

        self.release_compliance_ctrl()
        self.compliance_active = False
        time.sleep(0.20)

    # -------------------------------------------------------------------------
    # 핸들 탐색 / 파지
    # -------------------------------------------------------------------------

    def search_handle_on_circle(self) -> bool:
        current = self.get_pose_in_user_coord()
        x, y, z, a, b, c = current

        measured_radius = math.hypot(x, y)
        radius_error = abs(measured_radius - GRINDER_RADIUS_MM)

        self.logger.info(
            f"현재 반경={measured_radius:.3f} mm, "
            f"기준={GRINDER_RADIUS_MM:.3f} mm, "
            f"오차={radius_error:.3f} mm"
        )

        if radius_error > RADIUS_TOLERANCE_MM:
            raise RuntimeError(
                "현재 TCP가 그라인더 탐색 원호에서 벗어났습니다. "
                f"반경 오차={radius_error:.2f} mm"
            )

        theta0 = math.atan2(y, x)
        direction = float(SEARCH_DIRECTION)
        orientation = (a, b, c)

        via = self.make_circle_point(
            theta0 + direction * math.pi / 2.0,
            z=z,
            orientation=orientation,
        )
        end = self.make_circle_point(
            theta0 + direction * math.pi,
            z=z,
            orientation=orientation,
        )

        self.logger.info(
            f"원호 탐색 시작각={math.degrees(theta0):.2f}°, "
            f"방향={'CW' if SEARCH_DIRECTION < 0 else 'CCW'}"
        )

        return self.run_force_aware_motion(
            name="원호 핸들 탐색",
            start_motion=lambda: self.amovec(
                via,
                end,
                vel=SEARCH_LINEAR_VEL,
                acc=SEARCH_LINEAR_ACC,
                radius=0.0,
                ref=USER_COORD,
                angle=[360.0, 0.0],
                ra=self.DR_MV_RA_OVERRIDE,
            ),
            timeout_sec=SEARCH_MAX_TIME_SEC,
        )

    def move_from_contact_to_grip_center(self) -> None:
        """탐지 후 상승 → 접선 1.75 mm → 열기 → 하강 → 파지."""
        contact_user = self.get_pose(USER_COORD)
        contact_base = self.get_pose(self.DR_BASE)

        ux, uy, uz, ua, ub, uc = contact_user
        bx, by, bz, ba, bb, bc = contact_base

        theta = math.atan2(uy, ux)

        # 기존 그라인더 탐색/회전 방향으로 고정된 접선 벡터
        tangent_x = SEARCH_DIRECTION * (-math.sin(theta))
        tangent_y = SEARCH_DIRECTION * math.cos(theta)

        lift_base_z = self.get_system_handle_j_tcp_base_z()
        lift_distance = lift_base_z - bz

        if lift_distance <= 0.0:
            raise RuntimeError(
                "System_handle_j의 TCP 높이가 현재 접촉 위치보다 높지 않습니다. "
                f"contact_z={bz:.3f}, target_z={lift_base_z:.3f}"
            )

        self.logger.info(
            f"접촉 후 {lift_distance:.3f} mm 상승 후 "
            f"진행 방향 접선으로 {TANGENTIAL_GRIP_OFFSET_MM:.3f} mm 이동"
        )

        # 1. 접촉 위치의 Base X/Y와 자세를 유지하고 목표 Z까지만 상승
        lifted_base = self.posx(
            bx,
            by,
            lift_base_z,
            ba,
            bb,
            bc,
        )

        self.movel(
            lifted_base,
            vel=GRIP_REPOSITION_VEL,
            acc=GRIP_REPOSITION_ACC,
            radius=0.0,
            ref=self.DR_BASE,
            mod=self.DR_MV_MOD_ABS,
            ra=self.DR_MV_RA_DUPLICATE,
        )

        # 2. 상승한 위치에서 기존 진행 방향 접선으로 1.75 mm 이동
        lifted_user = self.get_pose(USER_COORD)
        lx, ly, lz, la, lb, lc = lifted_user

        shifted_lifted_user = self.posx(
            lx + tangent_x * TANGENTIAL_GRIP_OFFSET_MM,
            ly + tangent_y * TANGENTIAL_GRIP_OFFSET_MM,
            lz,
            la,
            lb,
            lc,
        )

        self.movel(
            shifted_lifted_user,
            vel=GRIP_REPOSITION_VEL,
            acc=GRIP_REPOSITION_ACC,
            radius=0.0,
            ref=USER_COORD,
            mod=self.DR_MV_MOD_ABS,
            ra=self.DR_MV_RA_DUPLICATE,
        )

        # 3. 핸들 위쪽에서 그리퍼 열기
        self.jar_grip_open()
        self.wait(0.5)

        # 4. 접촉 높이로 다시 하강
        #    X/Y는 탐색 진행 방향으로 1.75 mm 이동한 위치를 유지
        grip_target_user = self.posx(
            ux + tangent_x * TANGENTIAL_GRIP_OFFSET_MM,
            uy + tangent_y * TANGENTIAL_GRIP_OFFSET_MM,
            uz,
            ua,
            ub,
            uc,
        )

        self.movel(
            grip_target_user,
            vel=GRIP_REPOSITION_VEL,
            acc=GRIP_REPOSITION_ACC,
            radius=0.0,
            ref=USER_COORD,
            mod=self.DR_MV_MOD_ABS,
            ra=self.DR_MV_RA_DUPLICATE,
        )

        # 5. 하강 완료 후 파지
        self.grip_close()
        self.wait(GRIP_SETTLE_SEC)

        self.logger.info(
            "상승 → 접선 1.75 mm → 열기 → 하강 → 파지 완료"
        )

    # -------------------------------------------------------------------------
    # 기존 분쇄 동작 1회전
    # -------------------------------------------------------------------------

    def grind_one_turn_test(self) -> None:
        """현재 핸들 파지 위치를 시작점으로 기존 방향으로 정확히 1회전한다."""
        current = self.get_pose(USER_COORD)
        x, y, z, a, b, c = current

        current_radius = math.hypot(x, y)
        radius_error = abs(current_radius - GRINDER_RADIUS_MM)

        if current_radius <= 1.0:
            raise RuntimeError(
                f"현재 파지 위치의 반경이 유효하지 않습니다: "
                f"{current_radius:.3f} mm"
            )

        if radius_error > RADIUS_TOLERANCE_MM:
            raise RuntimeError(
                "현재 파지 위치가 설정된 그라인더 원호에서 너무 멉니다. "
                f"현재 반경={current_radius:.3f} mm, "
                f"설정 반경={GRINDER_RADIUS_MM:.3f} mm, "
                f"오차={radius_error:.3f} mm"
            )

        start_theta = math.atan2(y, x)
        direction = float(SEARCH_DIRECTION)

        # 현재 파지 위치가 실제 movec 시작점이다.
        # 고정된 System_grind_start_j로 이동하지 않는다.
        # 현재 위치 기준 90도 지점을 via, 180도 지점을 end로 만든다.
        via_theta = start_theta + direction * math.pi / 2.0
        end_theta = start_theta + direction * math.pi

        via = self.posx(
            current_radius * math.cos(via_theta),
            current_radius * math.sin(via_theta),
            z,
            a,
            b,
            c,
        )
        end = self.posx(
            current_radius * math.cos(end_theta),
            current_radius * math.sin(end_theta),
            z,
            a,
            b,
            c,
        )

        self.logger.info(
            "현재 파지 위치에서 1회전 시작: "
            f"시작각={math.degrees(start_theta):.3f} deg, "
            f"반경={current_radius:.3f} mm, "
            f"방향={'CW' if SEARCH_DIRECTION < 0 else 'CCW'}"
        )
        self.logger.info(
            f"movec via={math.degrees(via_theta):.3f} deg, "
            f"end={math.degrees(end_theta):.3f} deg"
        )

        self.task_compliance_ctrl()
        self.compliance_active = True
        time.sleep(0.30)

        self.set_stiffnessx(
            GRIND_STIFFNESS,
            time=0.5,
        )
        time.sleep(0.15)

        self.movec(
            via,
            end,
            vel=10.0,
            acc=20.0,
            radius=0.0,
            ref=USER_COORD,
            angle=[360.0, 0.0],
            ra=self.DR_MV_RA_OVERRIDE,
        )

        self.leave_compliance()
        self.jar_grip_open()

        self.logger.info(
            "현재 핸들 파지 위치 기준 1회전 및 핸들 해제 완료"
        )

    # -------------------------------------------------------------------------
    # 초기 설정
    # -------------------------------------------------------------------------

    def configure_robot(self) -> None:
        self.set_singularity_handling(self.DR_AVOID)
        self.set_velj(20.0)
        self.set_accj(35.0)
        self.set_velx(80.0, 25.0)
        self.set_accx(300.0, 100.0)

        tool_ret = self.set_tool(TOOL_NAME)
        tcp_ret = self.set_tcp(TCP_NAME)

        active_tool = self.get_tool()
        active_tcp = self.get_tcp()

        self.logger.info(
            f"set_tool ret={tool_ret}, "
            f"요청={TOOL_NAME}, 실제={active_tool}"
        )
        self.logger.info(
            f"set_tcp ret={tcp_ret}, "
            f"요청={TCP_NAME}, 실제={active_tcp}"
        )

        if active_tool != TOOL_NAME or active_tcp != TCP_NAME:
            raise RuntimeError(
                "Tool/TCP 활성화 실패. "
                "티치펜던트 등록 이름을 확인하십시오."
            )

    # -------------------------------------------------------------------------
    # 테스트 본체
    # -------------------------------------------------------------------------

    def run(self) -> None:
        self.configure_robot()

        print()
        print("=" * 78)
        print("그라인더 핸들 탐색 테스트")
        print(f"- 접촉 기준: {CONTACT_FORCE_N:.1f} N")
        print(f"- 탐색 반경: {GRINDER_RADIUS_MM:.1f} mm")
        print(
            f"- 탐지 후 접선 이동: "
            f"{TANGENTIAL_GRIP_OFFSET_MM:.2f} mm"
        )
        print("- 비상정지 버튼을 확보하고 작업 공간을 확인하십시오.")
        print("=" * 78)

        answer = input(
            "Enter를 누르면 실제 로봇 테스트를 시작합니다. "
            "q 입력 시 종료: "
        )
        if answer.strip().lower() == "q":
            self.logger.info("사용자 취소")
            return

        # 1. 기존 핸들 접근 자세
        self.logger.info("1단계: System_handle_j로 이동")

        self.movej(
            self.System_handle_j,
            vel=APPROACH_JOINT_VEL,
            acc=APPROACH_JOINT_ACC,
            radius=0.0,
            ra=self.DR_MV_RA_DUPLICATE,
        )

        # 2. 닫힌 그리퍼로 기존 핸들 좌표 접근
        self.logger.info(
            "2단계: 그리퍼를 닫고 "
            "System_handle_l로 접촉 탐색"
        )

        self.grip_close()
        self.wait(0.5)
        self.enter_search_compliance()

        contact_found = self.run_force_aware_motion(
            name="고정 핸들 좌표 접근",
            start_motion=lambda: self.amovel(
                self.System_handle_l,
                vel=APPROACH_LINEAR_VEL,
                acc=APPROACH_LINEAR_ACC,
                radius=0.0,
                ref=self.DR_BASE,
                mod=self.DR_MV_MOD_ABS,
                ra=self.DR_MV_RA_DUPLICATE,
            ),
            timeout_sec=15.0,
        )

        # 3. 고정 위치에 핸들이 없으면 원호 탐색
        if not contact_found:
            self.logger.info(
                "고정 좌표에 핸들이 없습니다. "
                "사용자 좌표계 101 원호 탐색 시작"
            )
            contact_found = self.search_handle_on_circle()

        if not contact_found:
            raise RuntimeError(
                "한 바퀴 동안 그라인더 핸들을 찾지 못했습니다."
            )

        # 4. 접촉 후 보정·파지
        self.leave_compliance()

        self.logger.info(
            "3단계: 상승 → 접선 1.75 mm → 열기 → 하강 → 파지"
        )
        self.move_from_contact_to_grip_center()

        print()
        print("핸들 파지 명령까지 완료했습니다.")

        answer = input(
            "핸들이 정상적으로 잡혔으면 Enter를 눌러 "
            "현재 파지 위치에서 1회전 테스트를 실행합니다. "
            "q 입력 시 현재 위치에서 종료: "
        )

        if answer.strip().lower() == "q":
            self.logger.info("1회전 테스트 생략")
            return

        self.grind_one_turn_test()
        self.logger.info("그라인더 핸들 탐색 테스트 완료")

    # -------------------------------------------------------------------------
    # 종료
    # -------------------------------------------------------------------------

    def emergency_cleanup(self) -> None:
        if self.motion_started:
            try:
                self.quick_stop()
                self.wait_until_idle()
            except Exception as error:
                self.logger.error(f"긴급 정지 실패: {error}")

        if self.compliance_active:
            try:
                self.release_compliance_ctrl()
                self.compliance_active = False
            except Exception as error:
                self.logger.error(f"컴플라이언스 해제 실패: {error}")

    def shutdown(self) -> None:
        try:
            self.stop_client.destroy()
        except Exception:
            pass

        self.node.destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    test: GrinderHandleSearchTest | None = None

    try:
        test = GrinderHandleSearchTest()
        test.run()

    except KeyboardInterrupt:
        if test is not None:
            test.logger.warning("사용자 중단 감지")
            test.emergency_cleanup()

    except Exception as error:
        if test is not None:
            test.logger.error(
                f"테스트 오류: "
                f"{type(error).__name__}: {error}"
            )
            test.emergency_cleanup()
        raise

    finally:
        if test is not None:
            test.shutdown()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()