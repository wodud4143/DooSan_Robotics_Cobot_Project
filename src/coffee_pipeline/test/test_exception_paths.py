# =============================================================
# test_exception_paths.py — 2026-07-28 추가한 예외처리 3건 (로봇 불필요)
# -------------------------------------------------------------
# 실행: pytest src/coffee_pipeline/test/test_exception_paths.py
# 검증:
#   1) 파지 실패(GripFailed)는 기존대로 재시도 루프로 간다 -> test_retry_stage.py
#      (여기서는 GripFailed가 재시도 가능 경로임만 확인)
#   2) 그리퍼 판정 신호 이상(grip bit=0인데 접촉 흔적 있음 / 상태 토픽 없음)은
#      GripSensorFault -> run_stage가 재시도를 제안하지 않고 즉시 중단
#   3) 선택 대기 무입력 타임아웃 -> 기본 버튼으로 자동 진행
# DR_init(gripper/orchestrator import 경로)이 없으면 skip — 다른 테스트와 같은 관례.
# =============================================================

import time

import pytest

pytest.importorskip("DR_init")

from coffee_pipeline import orchestrator as orch          # noqa: E402
from coffee_pipeline.buttons import (                     # noqa: E402
    ABORT_BUTTON, BEAN_BY_BUTTON, DEFAULT_SELECT_BUTTON, RETRY_BUTTON,
)
from coffee_pipeline.gripper import (                     # noqa: E402
    GripFailed, GripSensorFault, Gripper, POS_CLOSED_EMPTY, POS_MARGIN,
)


class _StubLogger:
    def info(self, _text):
        pass

    warning = info
    error = info


class _StubNode:
    def get_logger(self):
        return _StubLogger()


class _StubRobot:
    node = _StubNode()
    log = _StubLogger()

    def __init__(self):
        self.stop_calls = 0
        self.motion_defaults_calls = 0

    class dsr:
        @staticmethod
        def release_compliance_ctrl():
            pass

    def stop(self):
        self.stop_calls += 1

    def apply_motion_defaults(self):
        self.motion_defaults_calls += 1


class _StubSteps:
    def __init__(self):
        self.home_calls = 0

    def home(self):
        self.home_calls += 1


class _StubButtons:
    def __init__(self, presses=()):
        self._presses = iter(presses)

    def wait_for_button(self):
        return next(self._presses)


class _StubReport:
    def __init__(self):
        self.errors = []
        self.sets = []

    def error(self, message):
        self.errors.append(message)

    def set(self, step, message="", progress_in_step=None, waiting=None, detail=None):
        self.sets.append((step, message, waiting, detail))


# --- 2) 그리퍼 판정 신호 이상 --------------------------------------------

def _verdict(grip, eff, pos):
    """실물 Gripper.verdict()를 부른다 (ROS 구독/스핀 없이 판정부만)."""
    gripper = Gripper.__new__(Gripper)
    gripper.pos_closed_empty = POS_CLOSED_EMPTY
    gripper.pos_margin = POS_MARGIN
    held, _reason = gripper.verdict({"grip": grip, "eff": eff, "pos": pos})
    return held


def test_grip_bit_true_is_held():
    assert _verdict(grip=True, eff=40.0, pos=0.7141) is True


def test_empty_close_is_plain_grip_failure():
    # 빈손: 비트 0, 힘 0, position은 empty 그대로 -> 재시도 가능한 실패
    assert _verdict(grip=False, eff=0.0, pos=POS_CLOSED_EMPTY) is False


def test_bit_zero_with_contact_is_sensor_fault():
    # 손가락 안쪽까지 물려 digital 신호가 안 뜬 경우: 비트 0인데 물체 두께가 남는다
    assert _verdict(grip=False, eff=0.0, pos=POS_CLOSED_EMPTY - 0.045) is None
    assert _verdict(grip=False, eff=40.0, pos=POS_CLOSED_EMPTY) is None


def test_no_topic_at_all_is_sensor_fault():
    # onrobot_rg_control 미기동 -> "안 잡힘"이 아니라 "판정 불가"
    assert _verdict(grip=None, eff=None, pos=None) is None


def test_sensor_fault_aborts_without_retry_prompt():
    node, robot, steps = _StubNode(), _StubRobot(), _StubSteps()
    buttons = _StubButtons()          # 호출되면 StopIteration -> 대기했다는 증거
    report = _StubReport()

    def fn():
        raise GripSensorFault("주전자 파지 판정 불가: grip bit=0 인데 접촉 흔적 있음")

    with pytest.raises(GripSensorFault):
        orch.run_stage("HAND_DRIP", fn, node, robot, steps, buttons, report)

    assert steps.home_calls == 0          # 재시도 없음
    assert robot.stop_calls == 1          # 안전 정지는 한다
    assert len(report.errors) == 1
    assert "관리자" in report.errors[0]
    assert f"DI{RETRY_BUTTON}=재시도" not in report.errors[0]


def test_plain_grip_failure_still_offers_retry():
    node, robot, steps = _StubNode(), _StubRobot(), _StubSteps()
    buttons = _StubButtons([ABORT_BUTTON])
    report = _StubReport()

    def fn():
        raise GripFailed("스푼 파지 실패: hardware grip bit=0")

    with pytest.raises(GripFailed):
        orch.run_stage("BEAN_DROP", fn, node, robot, steps, buttons, report)

    assert f"DI{RETRY_BUTTON}=재시도" in report.errors[0]


# --- 3) 선택 대기 무입력 자동 진행 ---------------------------------------

class _TimeoutButtons:
    """wait_for_button의 타임아웃 계약만 흉내낸다 (항상 default 반환)."""

    def __init__(self):
        self.calls = []

    def wait_for_button(self, on_poll=None, timeout_sec=None, default=None):
        self.calls.append((timeout_sec, default))
        if not timeout_sec:
            raise AssertionError("타임아웃 없이 무한 대기로 빠졌다")
        return default


def test_selection_auto_advances_on_timeout():
    node, report, buttons = _StubNode(), _StubReport(), _TimeoutButtons()

    button, choice = orch.wait_selection(
        node, buttons, report, "SELECT_BEAN", BEAN_BY_BUTTON,
        "원두를 선택하세요 (DI 13~16)",
        timeout_sec=5.0, default_button=DEFAULT_SELECT_BUTTON)

    assert button == DEFAULT_SELECT_BUTTON
    assert choice is BEAN_BY_BUTTON[DEFAULT_SELECT_BUTTON]
    assert buttons.calls == [(5.0, DEFAULT_SELECT_BUTTON)]
    assert "자동 진행" in report.sets[0][1]      # 사람에게 예고는 하고 넘어간다


def test_default_select_timeout_is_ten_seconds():
    """무입력 자동 진행 기본값. 무한 대기로 되돌리려면 -p select_timeout_sec:=0.0."""
    assert orch.SELECT_TIMEOUT_SEC == 10.0


def test_selection_without_timeout_keeps_blocking_contract():
    """timeout_sec=0(기본)이면 예전처럼 timeout 없이 부른다."""
    node, report = _StubNode(), _StubReport()
    seen = {}

    class _Buttons:
        def wait_for_button(self, on_poll=None, timeout_sec=None, default=None):
            seen["timeout"] = timeout_sec
            return 15

    button, _ = orch.wait_selection(
        node, _Buttons(), report, "SELECT_BEAN", BEAN_BY_BUTTON, "원두 선택")

    assert button == 15
    assert not seen["timeout"]
    assert "자동 진행" not in report.sets[0][1]


def test_wait_for_button_returns_default_after_timeout(monkeypatch):
    """buttons.PhysicalButtonInput 실물 루프의 타임아웃 경로.

    DI는 늘 0이라 아무도 안 누른 상황. rclpy는 스핀만 흉내내면 되므로
    모듈 전역을 스텁으로 갈아끼운다(ROS 미기동 환경에서도 돌게).
    """
    from coffee_pipeline import buttons as buttons_module

    class _RclpyStub:
        @staticmethod
        def ok():
            return True

        @staticmethod
        def spin_once(_node, timeout_sec=0.0):
            return None

    class _Node:
        def get_logger(self):
            return _StubLogger()

        def create_subscription(self, *_a, **_k):
            return None

        def get_topic_names_and_types(self):
            return []

    monkeypatch.setattr(buttons_module, "rclpy", _RclpyStub)
    monkeypatch.setattr(buttons_module, "SOURCE_WAIT_SEC", 0.05)

    buttons = buttons_module.PhysicalButtonInput(_Node(), lambda _i: 0)
    t0 = time.monotonic()
    result = buttons.wait_for_button(timeout_sec=0.5, default=DEFAULT_SELECT_BUTTON)

    assert result == DEFAULT_SELECT_BUTTON
    assert time.monotonic() - t0 >= 0.5


def test_wait_for_button_without_timeout_still_returns_press(monkeypatch):
    """타임아웃 미지정이면 기존 동작(눌릴 때까지 대기)이 그대로여야 한다."""
    from coffee_pipeline import buttons as buttons_module

    # DI15를 몇 폴 동안 '누른 채'로 유지했다가 놓는다. wait_for_button은
    # 눌림 -> DEBOUNCE 후 재확인 -> 해제 확인 순으로 최소 3번은 읽으므로
    # 한 폴만 1을 내면 debounce에서 튕겨 영원히 안 잡힌다.
    hold = {"polls": 0, "armed": True}

    class _RclpyStub:
        @staticmethod
        def ok():
            return True

        @staticmethod
        def spin_once(_node, timeout_sec=0.0):
            return None

    class _Node:
        def get_logger(self):
            return _StubLogger()

        def create_subscription(self, *_a, **_k):
            return None

        def get_topic_names_and_types(self):
            return []

    def _di(index):
        if index != 15 or hold["polls"] <= 0:
            return 0
        hold["polls"] -= 1
        return 1

    monkeypatch.setattr(buttons_module, "rclpy", _RclpyStub)
    monkeypatch.setattr(buttons_module, "SOURCE_WAIT_SEC", 0.05)

    buttons = buttons_module.PhysicalButtonInput(_Node(), _di)

    def _press_once():
        if hold["armed"]:            # baseline 확정 후 딱 한 번만 누른다
            hold["armed"] = False
            hold["polls"] = 3

    assert buttons.wait_for_button(on_poll=_press_once) == 15
    assert hold["polls"] == 0        # 눌림·debounce 재확인·해제까지 다 읽었다


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-q", "-p", "no:anyio"]))
