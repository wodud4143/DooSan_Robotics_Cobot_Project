# =============================================================
# orchestrator.py — 통합 플로우 (여기가 당신이 손댈 파일이다)
# -------------------------------------------------------------
# 실행: ros2 run coffee_pipeline orchestrator --ros-args -p arm:=true
#       (arm:=true 없이는 로봇에 아무 명령도 나가지 않는다 — 실기 안전)
# 노드: /dsr01/coffee_pipeline — 이 프로세스가 DSR 모션 노드의 '유일한' 주인
# 발행: /coffee_process/state (process_state 규약) -> system_monitor가 구독
# -------------------------------------------------------------
# 구조
#   Robot        : DSR 세션 1개 (모션 API + 정지 + TCP 전환)
#   Gripper      : RG2 명령 + 파지 판정
#   CoffeeSteps  : bean_drop / grinder / transfer_grounds
#   ProcessReporter : 모니터로 진행 보고
#
# 공정은 3단계로 확정됐다 (2026-07-27):
#   1) 원두      스푼 파지 -> 그라인더 호퍼 투입          steps.bean_drop()
#   2) 그라인딩   손잡이 파지 -> 선택 회전수만큼 분쇄       steps.grinder(n)
#   3) 운반      병 파지 -> 이송/붓기 -> 힘제어 외력 감지   steps.transfer_grounds()
# 컵 접촉 탐지(probe_grip)는 이 공정에서 분리했다 — 단독 실행으로만 돌린다:
#   ros2 run coffee_pipeline probe_grip --ros-args -p arm:=true
#
# 남은 결정(TODO 플로우):
#   1. 파지 실패(GripFailed) 시 재시도/중단/사람 호출 중 무엇을 할지
#   2. 사이클 반복 / 중단 요청(외부 토픽) 처리
#   3. 예외 후 복구 자세(홈 복귀)를 자동으로 할지 사람이 확인 후 할지
# =============================================================

import rclpy

from coffee_pipeline.buttons import BEAN_BY_BUTTON, GRIND_BY_BUTTON, PhysicalButtonInput
from coffee_pipeline.coffee_steps import CoffeeSteps
from coffee_pipeline.gripper import GripFailed, Gripper
from coffee_pipeline.process_state import STEP, ProcessReporter
from coffee_pipeline.robot import Robot, create_node

NODE_NAME = "coffee_pipeline"


def declare_params(node):
    p = node.declare_parameter
    p("arm", False)                     # 실기 모션 장전 스위치
    p("gripper_channel", "digital_output")   # digital_output | service
    p("verify_grip", True)              # 파지 판정 on/off
    return lambda name: node.get_parameter(name).value


def wait_selection(node, buttons, report, step, table, prompt):
    """물리 버튼 1개를 기다려 table의 선택지를 돌려준다."""
    report.set(step, prompt, waiting="DI13~16")
    button = buttons.wait_for_button()
    choice = table[button]
    node.get_logger().info(f"DI {button} -> {choice['name']}")
    report.set(step, f"{choice['name']} 선택")
    return button, choice


def run_cycle(node, robot, gripper, steps, buttons, report, get):
    """1 사이클. 예외는 그대로 올려서 main()의 핸들러가 처리한다."""
    report.set(STEP.INIT, "Tool/TCP 설정")
    robot.apply_motion_defaults()
    robot.set_tool_tcp()

    steps.home()

    _, bean = wait_selection(node, buttons, report, STEP.SELECT_BEAN,
                             BEAN_BY_BUTTON, "원두를 선택하세요 (DI 13~16)")
    steps.bean_drop()

    _, grind = wait_selection(node, buttons, report, STEP.SELECT_GRIND,
                              GRIND_BY_BUTTON, "분쇄 굵기를 선택하세요 (DI 13~16)")
    steps.grinder(int(grind["turns"]))

    # TODO(플로우 2): 컵 파지 위치가 공정 어디에 들어가는지 확정할 것.
    #   지금은 "분쇄 후 · 드립 전"에 컵을 집어 place_pose에 놓는다는 가정.
    if get("run_cup_pick"):
        ctx = probe_grip.ProbeGripContext(
            robot=robot, gripper=gripper, report=report,
            detection_ready_xyz=[float(v) for v in get("cup_detection_ready_xyz")],
            grasp_orientation=[float(v) for v in get("cup_grasp_orientation")],
            detect_enabled=bool(get("cup_detect_enabled")),
            place_pose=[float(v) for v in get("cup_place_pose")],
            place_via_pose=[float(v) for v in get("cup_place_via_pose")],
            verify_grip=bool(get("verify_grip")),
        )
        result = probe_grip.run_once(ctx)
        if not result["found"]:
            # TODO(플로우 1): 컵이 없을 때 — 사람 호출? 다음 위치 재탐색? 중단?
            raise RuntimeError(f"컵을 찾지 못했습니다: {result['reason']}")
        if not result["grip_ok"]:
            raise GripFailed(f"컵 파지 실패: {result['reason']}")

    detected_n = steps.dripper_in()
    report.set(STEP.DONE, f"완료 (외력 {detected_n:.1f} N 확인)")
    return {"bean": bean["id"], "grind": grind["id"], "tap_force_n": detected_n}


def main(args=None):
    rclpy.init(args=args)
    node = create_node(NODE_NAME)
    get = declare_params(node)
    report = ProcessReporter(node)

    if not bool(get("arm")):
        node.get_logger().error(
            "로봇 미장전(arm=false) — 모션을 내보내지 않는다. "
            "실기 실행은 사람 감독 하에 -p arm:=true 로.")
        node.destroy_node()
        rclpy.shutdown()
        return

    robot = Robot.connect(node)
    gripper = Gripper(robot, channel=str(get("gripper_channel")))
    steps = CoffeeSteps(robot, gripper, report, verify_grip=bool(get("verify_grip")))
    buttons = PhysicalButtonInput(node, robot.dsr.get_digital_input)

    try:
        summary = run_cycle(node, robot, gripper, steps, buttons, report, get)
        node.get_logger().info(f"사이클 완료: {summary}")
        # TODO(플로우 3): 여기서 while로 감아 사이클 반복 / 중단 요청 수신.

    except GripFailed as error:
        # 놓친 채 다음 모션으로 가면 낙하한다 -> 즉시 정지하고 사람에게 넘긴다.
        node.get_logger().error(f"파지 실패로 중단: {error}")
        report.error(str(error))
        _safe_stop(node, robot)
        # TODO(플로우 1): 재시도 정책을 넣는다면 여기 (열고 -> 재접근 -> 재파지).

    except KeyboardInterrupt:
        node.get_logger().warning("사용자 중단(Ctrl-C) — 모션 정지")
        report.error("사용자 중단")
        _safe_stop(node, robot)

    except Exception as error:
        node.get_logger().error(f"실행 중 오류: {type(error).__name__}: {error}")
        report.error(f"{type(error).__name__}: {error}")
        _safe_stop(node, robot)
        raise
        # TODO(플로우 4): 정지 후 자동 홈 복귀를 할지 결정. 지금은 '그 자리에
        #   멈춘 채 사람 확인'이 기본 — 장애물 상황을 모르는 채 움직이면 위험.

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _safe_stop(node, robot):
    try:
        robot.dsr.release_compliance_ctrl()
    except Exception as error:
        node.get_logger().warning(f"release_compliance_ctrl 실패(무시): {error}")
    try:
        robot.stop()
    except Exception as error:
        node.get_logger().error(f"move_stop 실패: {error}")


if __name__ == "__main__":
    main()
