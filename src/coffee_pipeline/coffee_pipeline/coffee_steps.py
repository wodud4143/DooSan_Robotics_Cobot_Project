# =============================================================
# coffee_steps.py — 확정 3단계 공정
#   1) bean_drop()        원두: 스푼 파지 -> 그라인더 호퍼 투입
#   2) grinder(turns)     그라인딩: 손잡이 파지 -> 회전 분쇄
#   3) transfer_grounds() 갈린 원두 운반: 병 파지 -> 이송/붓기 -> 외력 감지 -> 복귀
# (이후 3단계가 더 붙을 예정 — 새 메서드 + process_state.STEPS 줄 추가로 확장)
# -------------------------------------------------------------
# 실행: 라이브러리 (모션은 orchestrator.py가 호출)
# 의존: robot.Robot, gripper.Gripper, process_state.ProcessReporter(선택)
# -------------------------------------------------------------
# 원본: src/coffee_system/coffee_system/m0609_coffee_system_v2.py (main() 한 덩어리)
# 통합 시 바뀐 것
#  1. main() 안의 지역 함수였던 3개 서브루틴을 클래스 메서드로 꺼냈다 —
#     플로우(선택·재시도·중단)를 바깥에서 짤 수 있게 하려고.
#  2. 그리퍼 DO 접점 조합 -> gripper.Gripper (probe_grip과 공유, 파지 판정 포함).
#  3. 웹UI용 StatusReporter(/coffee_system/status JSON) 제거 ->
#     process_state.ProcessReporter(/coffee_process/state)로 일원화.
#     웹UI를 계속 쓰려면 README §제외한 것 참고.
#  4. grip 닫기 지점마다 파지 판정을 넣었다 (docs/GRIP_DETECTION.md §4).
#     실패 시 GripFailed를 던진다 — 놓친 채 다음 모션으로 가면 낙하 위험.
#
# 교시 좌표(System_*)는 원본 System.drvar 값 그대로다. 작업물(그라인더/드리퍼/
# 병/컵/스푼) 위치가 교시 당시와 다르면 전부 틀린다 — README §튜닝 표 참고.
# =============================================================

import math
import time

import rclpy

from coffee_pipeline.gripper import GripFailed
from coffee_pipeline.robot import TCP_NAME

# --- 교시 포즈 (원본 System.drvar) --------------------------------------
# posj = 관절각 6개[deg], posx = [x,y,z(mm), A,B,C(deg)]
SPOON_J = [-69.6, 53.27, 96.56, 25.63, 114.79, -171.03]
SPOON_L = [251.01, -118.46, 40.17, 87.01, 92.73, -3.35]
SPOON_L_RELEASE = [251.01, -118.46, 50.17, 87.01, 92.73, -3.35]
GRINDER_J = [-40.58, -9.25, 131.96, 78.44, 107.42, -125.46]
GRINDER_L = [371.82, 168.64, 360.0, 61.05, 86.52, 56.67]
GRIND_READY_J = [13.43, 31.67, 32.98, 0.19, 115.35, 11.45]
HANDLE_J = [15.05, 35.75, 18.15, -1.7, 124.03, 13.38]
HANDLE_L = [527.43, 129.24, 278.22, 121.84, -180.0, 120.1]
BOTTLE_J_1 = [-19.18, 34.8, 22.24, -2.53, 124.42, -13.34]
BOTTLE_J_2 = [-43.18, 55.32, 88.81, 53.44, 114.38, -60.57]
BOTTLE_L = [401.53, 167.78, 71.68, 92.22, 89.54, 89.25]
BOTTLE_L_RELEASE = [401.53, 167.78, 76.68, 92.22, 89.54, 89.25]
DRIP_J = [-26.64, 44.1, 73.65, 89.85, 91.27, -26.21]
DRIP_L = [751.71, 41.51, 238.65, 60.13, 91.27, -92.13]
HOME_J = [-71.33, 47.91, 97.52, 18.17, 114.49, -168.37]

# --- 분쇄 --------------------------------------------------------------
DEGREES_PER_GRINDER_TURN = 360.0
GRIND_USER_COORD = 101          # 티치펜던트에 등록된 사용자 좌표계
GRIND_STIFFNESS = [1500.0, 1500.0, 2500.0, 150.0, 150.0, 200.0]
GRIND_ARC_VIA = [0.0, -124.5, -5.0, 90.0, -179.99, 88.27]
GRIND_ARC_END = [-124.5, 0.0, -5.0, 90.0, -179.99, 88.27]
GRIND_PROGRESS_POLL_SEC = 0.10  # 회전량 측정 주기. 낮추면 서비스 호출 부하가 는다
GRIND_START_TIMEOUT_SEC = 2.0   # amovec가 실제로 움직이기 시작할 때까지 기다리는 한계


def _wrap_pi(angle):
    """각도차를 [-pi, pi)로 정규화. 원호가 ±180°를 넘을 때 부호 튐 방지."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


# --- 드립 후 "병 두드림" 외력 감지 ---------------------------------------
FORCE_TRIGGER_N = 4.0           # 기준 대비 이만큼 변하면 사람이 쳤다고 판정
FORCE_SETTLE_SEC = 0.60         # move_periodic 잔류 진동이 가라앉을 시간
FORCE_BASELINE_SAMPLES = 20
FORCE_SAMPLE_SEC = 0.02
FORCE_CONFIRM_SAMPLES = 2       # 연속 이만큼 임계 초과해야 확정
FORCE_REPORT_SEC = 0.20         # 모니터로 현재 외력을 다시 알리는 주기

DRIP_PERIODIC_AMP = [0.0, 0.0, 0.0, 2.0, 0.0, 0.0]
DRIP_PERIODIC_PERIOD = [1.0, 1.0, 1.0, 0.3, 1.0, 1.0]
DRIP_PERIODIC_REPEAT = 5
DRIP_TCP_NAME = "joint4"        # 드립 흔들기 동안만 쓰는 TCP


class CoffeeSteps:
    """커피 공정 서브루틴. 각 메서드는 블로킹이고 예외를 그대로 올린다."""

    def __init__(self, robot, gripper, report=None, verify_grip=True):
        self.robot = robot
        self.d = robot.dsr
        self.log = robot.log
        self.gripper = gripper
        self.report = report
        self.verify_grip = verify_grip

    # ---------- 내부 헬퍼 ----------

    def _say(self, step, message="", progress_in_step=None, waiting=None):
        if self.report is not None:
            self.report.set(step, message, progress_in_step, waiting)

    def _grip(self, what, verify=None):
        """닫고 파지 확인. 실패하면 GripFailed (호출자가 정지/재시도 결정)."""
        verify = self.verify_grip if verify is None else verify
        if not verify:
            self.gripper.close()
            time.sleep(1.0)
            return
        held, reason = self.gripper.close_and_verify(what)
        if not held:
            raise GripFailed(f"{what} 파지 실패: {reason}")

    def _movej(self, joints, **kwargs):
        d = self.d
        d.movej(d.posj(joints), radius=0.0, ra=d.DR_MV_RA_DUPLICATE, **kwargs)

    def _movel_abs(self, pose):
        d = self.d
        d.movel(d.posx(pose), radius=0.0, ref=d.DR_BASE,
                mod=d.DR_MV_MOD_ABS, ra=d.DR_MV_RA_DUPLICATE)

    def _movel_rel(self, delta, ref=None):
        d = self.d
        d.movel(d.posx(delta), radius=0.0, ref=d.DR_BASE if ref is None else ref,
                mod=d.DR_MV_MOD_REL, ra=d.DR_MV_RA_DUPLICATE)

    # ---------- 공정 ----------

    def home(self):
        self._say("HOME")
        self.gripper.open_cup()
        self._movej(HOME_J)

    def bean_drop(self):
        """스푼을 잡고 원두를 퍼서 그라인더 호퍼에 투입."""
        d = self.d
        self._say("BEAN_DROP", "스푼 파지")
        self.gripper.open_cup()
        self._movej(HOME_J)

        self._movej(SPOON_J)
        self._movel_abs(SPOON_L)
        self._grip("스푼")

        self._say("BEAN_DROP", "그라인더로 이동", progress_in_step=0.3)
        self._movel_rel([0.0, 0.0, 100.0, 0.0, 0.0, 0.0])
        self._movej(GRINDER_J)
        self._movel_abs(GRINDER_L)

        self._say("BEAN_DROP", "원두 투입", progress_in_step=0.6)
        d.amovel(d.posx([32.0, -15.0, 0.0, 0.0, 0.0, 0.0]), time=1.0,
                 ref=d.DR_BASE, mod=d.DR_MV_MOD_REL, ra=d.DR_MV_RA_DUPLICATE)
        d.movej(d.posj([0.0, 0.0, 0.0, 0.0, 0.0, 45.0]), time=1.0, radius=0.0,
                mod=d.DR_MV_MOD_REL, ra=d.DR_MV_RA_DUPLICATE)
        self._movel_rel([0.0, 0.0, 5.0, 0.0, 0.0, 0.0])
        self._movej(GRINDER_J)

        self._say("BEAN_DROP", "스푼 내려놓기", progress_in_step=0.85)
        self._movel_abs(SPOON_L_RELEASE)
        self._movel_rel([0.0, 0.0, -10.0, 0.0, 0.0, 0.0])
        self.gripper.open_cup()
        d.wait(1.0)
        self._movej(HOME_J)

    def _grind_arc(self, grind_turns):
        """원호를 돌리면서 **실제** 회전량을 진행률로 보고한다 (블로킹).

        블로킹 movec 한 방이면 수십 초 동안 보고가 끊겨 모니터가 "스텝 정체"로
        본다. amovec로 던져 놓고 좌표계 101의 X/Y 각도를 폴링해 누적한다 —
        컴플라이언스 때문에 명령 각도와 실제 각도가 어긋나므로 실측이 맞다.
        """
        d = self.d
        via_angle = math.atan2(GRIND_ARC_VIA[1], GRIND_ARC_VIA[0])

        pose, _ = d.get_current_posx(ref=GRIND_USER_COORD)
        last = math.atan2(pose[1], pose[0])
        # 현재점 -> 경유점 방향이 곧 원호 진행 방향.
        # UNVERIFIED: 시작 자세가 경유점과 거의 정반대(Δ≈±180°)면 부호가 뒤집힌다.
        #   GRIND_READY_J 자세에서 실기 확인 필요 (README §미검증).
        direction = -1.0 if _wrap_pi(via_angle - last) < 0.0 else 1.0

        d.amovec(d.posx(GRIND_ARC_VIA), d.posx(GRIND_ARC_END), radius=0.0,
                 ref=GRIND_USER_COORD,
                 angle=[DEGREES_PER_GRINDER_TURN * grind_turns, 0.0],
                 ra=d.DR_MV_RA_OVERRIDE)

        net = 0.0
        travelled = 0.0
        moving = False
        start_deadline = time.monotonic() + GRIND_START_TIMEOUT_SEC
        while rclpy.ok():
            state = d.check_motion()          # 서비스 실패 시 -1
            pose, _ = d.get_current_posx(ref=GRIND_USER_COORD)
            if state < 0 or pose is None:
                self.log.warning("분쇄 진행률 측정 실패 — 모션 종료만 기다립니다.")
                break

            angle = math.atan2(pose[1], pose[0])
            net += direction * _wrap_pi(angle - last)
            last = angle
            # 순증분을 그대로 더한다(진동은 상쇄됨). 전진분만 골라 더하면
            # 왕복 진동의 복귀 스트로크가 매번 새 진행량으로 잡혀 부풀려진다.
            # 표시는 뒤로 가지 않게 최대값만 유지.
            travelled = max(travelled, net)
            turns = min(travelled / (2.0 * math.pi), float(grind_turns))
            self._say("GRINDING", f"{turns:.1f}/{grind_turns}회전 분쇄 중",
                      progress_in_step=0.2 + 0.75 * turns / grind_turns)

            if state != d.DR_STATE_IDLE:
                moving = True
            elif moving:                      # 움직였다가 멈춤 = 원호 완료
                break
            elif time.monotonic() > start_deadline:
                self.log.warning("amovec 시작을 확인하지 못했습니다 — 모션 종료만 기다립니다.")
                break
            time.sleep(GRIND_PROGRESS_POLL_SEC)

        d.mwait(0)                            # 이미 끝났으면 즉시 리턴

    def grinder(self, grind_turns):
        """선택된 회전 수만큼 그라인더 손잡이를 돌려 분쇄."""
        d = self.d
        if grind_turns <= 0:
            raise ValueError(f"그라인더 회전 수는 1 이상이어야 합니다: {grind_turns}")
        self._say("GRINDING", f"손잡이 파지 ({grind_turns}회전)")
        self._movej(HANDLE_J)
        self.gripper.open_jar()
        self._movel_abs(HANDLE_L)
        self._grip("그라인더 손잡이")

        self._movej(GRIND_READY_J)

        self._say("GRINDING", f"{grind_turns}회전 분쇄 중", progress_in_step=0.2)
        d.task_compliance_ctrl()
        d.set_stiffnessx(GRIND_STIFFNESS, time=0.5)
        try:
            # ori/app_type 키워드는 실제 amovec() 시그니처에 없다 (원본에서 제거됨).
            self._grind_arc(grind_turns)
        finally:
            # 예외로 빠져나가도 손잡이를 40N으로 문 채 멈추면 안 된다.
            d.release_compliance_ctrl()
            self.gripper.open_jar()

        self._say("GRINDING", "분쇄 완료", progress_in_step=0.95)

    def transfer_grounds(self, on_wait_tap=None):
        """3단계: 갈린 원두 운반. 병 파지 -> 드리퍼 위 주기 운동 -> 외력 감지 -> 복귀.

        on_wait_tap: 외력 대기 중 매 샘플마다 부를 콜백(delta_n, peak_n).
                     None이면 report로만 알린다.
        """
        d = self.d
        self._say("BOTTLE_PICK", "병 파지")
        self._movej(BOTTLE_J_1)
        self._movej(BOTTLE_J_2)
        self._movel_abs(BOTTLE_L)
        self._grip("드립 병")
        self._movel_rel([0.0, 0.0, 5.0, 0.0, 0.0, 0.0])

        self._say("BOTTLE_MOVE", "드리퍼로 이동")
        self._movej(BOTTLE_J_2)
        self._movel_rel([0.0, 0.0, 300.0, 0.0, 0.0, 0.0])
        self._movej(DRIP_J)
        self._movel_abs(DRIP_L)
        # 실패해도 계속 간다 — 병을 든 채 여기서 멈추는 게 더 위험할 수 있다.
        if not self.robot.apply_tcp(DRIP_TCP_NAME):
            self.log.warning(f"TCP '{DRIP_TCP_NAME}' 전환 실패 — 기본 TCP로 흔든다")

        self._say("BOTTLE_MOVE", "주기 운동 추출", progress_in_step=0.5)
        d.move_periodic(amp=DRIP_PERIODIC_AMP, period=DRIP_PERIODIC_PERIOD,
                        atime=0.0, repeat=DRIP_PERIODIC_REPEAT, ref=d.DR_TOOL)

        detected = self.wait_for_external_force(on_sample=on_wait_tap)

        self._say("BOTTLE_RETURN", f"{detected:.1f} N 감지 — 병 복귀")
        self.robot.apply_tcp(TCP_NAME)   # 드립용 TCP -> 기본 TCP 복귀
        self._movel_rel([0.0, 0.0, -150.0, 0.0, 0.0, 0.0], ref=d.DR_TOOL)
        self._movej(BOTTLE_J_2)
        self._movel_abs(BOTTLE_L_RELEASE)
        self.gripper.open_jar()
        return detected

    # ---------- 외력 감지 ----------

    def _read_force_xyz(self):
        d = self.d
        value = d.get_tool_force(d.DR_TOOL)
        if not isinstance(value, (list, tuple)) or len(value) < 3:
            raise RuntimeError(f"get_tool_force() 반환값 이상: {value!r}")
        force = tuple(float(value[i]) for i in range(3))
        if not all(math.isfinite(v) for v in force):
            raise RuntimeError(f"get_tool_force()에 비정상 값: {force!r}")
        return force

    def wait_for_external_force(self, threshold_n=FORCE_TRIGGER_N, on_sample=None):
        """기준 힘 대비 변화량이 threshold_n 이상일 때까지 블로킹. 변화량 반환.

        move_periodic 직후의 잔류 진동·정적 하중을 기준으로 삼지 않도록 잠깐
        안정화한 뒤 평균을 기준값으로 잡는다.
        """
        self._say("WAIT_TAP", f"안정화 {FORCE_SETTLE_SEC:.1f}초", waiting="external force")
        time.sleep(FORCE_SETTLE_SEC)

        samples = []
        for _ in range(FORCE_BASELINE_SAMPLES):
            samples.append(self._read_force_xyz())
            time.sleep(FORCE_SAMPLE_SEC)
        baseline = tuple(sum(s[axis] for s in samples) / len(samples)
                         for axis in range(3))
        self.log.info(
            f"외력 기준값: Fx={baseline[0]:.3f} Fy={baseline[1]:.3f} "
            f"Fz={baseline[2]:.3f} N, threshold={threshold_n:.1f} N")

        consecutive, peak, next_report = 0, 0.0, 0.0
        while rclpy.ok():
            current = self._read_force_xyz()
            delta = [current[i] - baseline[i] for i in range(3)]
            delta_norm = math.sqrt(sum(v * v for v in delta))
            peak = max(peak, delta_norm)

            if on_sample is not None:
                on_sample(delta_norm, peak)
            now = time.monotonic()
            if now >= next_report:
                self._say("WAIT_TAP",
                          f"병 바닥을 쳐주세요 — 현재 {delta_norm:.1f} N / "
                          f"{threshold_n:.1f} N", waiting="external force")
                next_report = now + FORCE_REPORT_SEC

            if delta_norm >= threshold_n:
                consecutive += 1
                if consecutive >= FORCE_CONFIRM_SAMPLES:
                    self.log.info(f"외력 감지: {delta_norm:.3f} N (peak={peak:.3f} N)")
                    return delta_norm
            else:
                consecutive = 0
            time.sleep(FORCE_SAMPLE_SEC)

        raise KeyboardInterrupt
