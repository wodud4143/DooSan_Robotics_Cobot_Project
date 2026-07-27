# =============================================================
# buttons.py — 컨트롤박스 물리 버튼(DI 13~16) 입력
# -------------------------------------------------------------
# 실행: 라이브러리
# 의존: rclpy, dsr_msgs2/RobotState
# -------------------------------------------------------------
# RobotState 토픽을 우선 쓰고, 안 들어오면 get_digital_input()으로 폴백한다.
# 해제 상태를 0으로 가정하지 않고 "안정된 현재값"을 기준으로 잡기 때문에
# Active-High/Active-Low 배선 둘 다 처리된다 (원본 커피 노드에서 검증된 로직).
#
# 블로킹 함수다(wait_for_button). 절차형 플로우 안에서만 쓰고, 콜백 안에서
# 부르지 말 것.
# =============================================================

import time

import rclpy
from dsr_msgs2.msg import RobotState

PHYSICAL_BUTTONS = (13, 14, 15, 16)

BEAN_BY_BUTTON = {
    13: {"id": "ethiopia", "name": "에티오피아 예가체프"},
    14: {"id": "colombia", "name": "콜롬비아 수프리모"},
    15: {"id": "brazil", "name": "브라질 산토스"},
    16: {"id": "guatemala", "name": "과테말라 안티구아"},
}

# 분쇄 굵기: 1회전 = movec angle 360도 (coffee_steps.DEGREES_PER_GRINDER_TURN).
GRIND_BY_BUTTON = {
    13: {"id": "coarse", "name": "굵게 분쇄", "turns": 3},
    14: {"id": "medium_coarse", "name": "중간 굵게 분쇄", "turns": 5},
    15: {"id": "medium_fine", "name": "중간 곱게 분쇄", "turns": 7},
    16: {"id": "fine", "name": "곱게 분쇄", "turns": 10},
}

POLL_SEC = 0.03
DEBOUNCE_SEC = 0.05
BASELINE_STABLE_SEC = 0.20
STATE_STALE_SEC = 1.00
SOURCE_WAIT_SEC = 3.00

ROBOT_STATE_TYPE = "dsr_msgs2/msg/RobotState"
ROBOT_STATE_TOPIC_CANDIDATES = (
    "/dsr01/msg/robot_state",
    "/dsr01/robot_state",
    "/dsr01/dsr_controller2/robot_state",
)


class PhysicalButtonInput:
    """DI 13~16을 RobotState 우선, get_digital_input() 보조로 감지한다."""

    def __init__(self, node, get_digital_input):
        self._node = node
        self._get_digital_input = get_digital_input
        self._subscriptions = {}
        self._robot_state_buttons = {}
        self._robot_state_stamp = 0.0
        self._source = "uninitialized"

        for topic in ROBOT_STATE_TOPIC_CANDIDATES:
            self._register_topic(topic)

    def _register_topic(self, topic):
        if not topic or topic in self._subscriptions:
            return
        self._subscriptions[topic] = self._node.create_subscription(
            RobotState, topic,
            lambda msg, source=topic: self._on_robot_state(msg, source), 10)
        self._node.get_logger().info(f"RobotState 구독 등록: {topic}")

    def _discover_topics(self):
        try:
            topics = self._node.get_topic_names_and_types()
        except Exception as error:
            self._node.get_logger().warning(f"RobotState 토픽 탐색 실패: {error}")
            return
        for topic, type_names in topics:
            if ROBOT_STATE_TYPE in type_names:
                self._register_topic(topic)

    def _on_robot_state(self, msg, source):
        values = {}
        if hasattr(msg, "controller_digital_input"):
            mask = int(getattr(msg, "controller_digital_input"))
            values = {i: (mask >> (i - 1)) & 0x1 for i in PHYSICAL_BUTTONS}
        elif hasattr(msg, "ctrlbox_digital_input"):
            raw = list(getattr(msg, "ctrlbox_digital_input"))
            if len(raw) >= max(PHYSICAL_BUTTONS):
                values = {i: int(raw[i - 1]) for i in PHYSICAL_BUTTONS}
        if not values:
            return

        self._robot_state_buttons = values
        self._robot_state_stamp = time.monotonic()
        new_source = f"RobotState:{source}"
        if self._source != new_source:
            self._source = new_source
            self._node.get_logger().info(
                f"물리 버튼 입력 소스 전환: {self._source}, raw={values}")

    def _is_fresh(self):
        return (bool(self._robot_state_buttons)
                and time.monotonic() - self._robot_state_stamp <= STATE_STALE_SEC)

    def _wait_for_source(self):
        deadline = time.monotonic() + SOURCE_WAIT_SEC
        self._discover_topics()
        while rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=0.05)
            self._discover_topics()
            if self._is_fresh():
                return
            if time.monotonic() >= deadline:
                self._node.get_logger().warning(
                    "RobotState DI를 받지 못해 get_digital_input()으로 대체합니다.")
                return

    def read(self):
        rclpy.spin_once(self._node, timeout_sec=0.0)
        self._discover_topics()
        if self._is_fresh():
            return dict(self._robot_state_buttons)

        values = {i: int(self._get_digital_input(i)) for i in PHYSICAL_BUTTONS}
        if self._source != "DSR:get_digital_input":
            self._source = "DSR:get_digital_input"
            self._node.get_logger().warning(
                f"물리 버튼 입력 소스: {self._source}, raw={values}")
        return values

    def _stable_baseline(self):
        self._wait_for_source()
        baseline = None
        stable_since = time.monotonic()
        while rclpy.ok():
            current = self.read()
            now = time.monotonic()
            if baseline != current:
                baseline = dict(current)
                stable_since = now
                self._node.get_logger().info(
                    f"버튼 기준값 확인 ({self._source}): {baseline}")
            if now - stable_since >= BASELINE_STABLE_SEC:
                return dict(baseline)
            time.sleep(POLL_SEC)
        raise KeyboardInterrupt

    def wait_for_button(self, on_poll=None):
        """버튼 1개가 눌렸다 떨어질 때까지 블로킹. 눌린 DI 번호를 반환.

        on_poll: 대기 중 주기적으로 부를 콜백(진행 상태 재발행 등). 예외를
        던지면 그대로 전파된다 — 취소를 이걸로 구현해도 된다.
        """
        baseline = self._stable_baseline()
        self._node.get_logger().info(
            f"DI 13~16 버튼 입력 대기: source={self._source}, baseline={baseline}")

        while rclpy.ok():
            if on_poll is not None:
                on_poll()
            current = self.read()
            changed = [i for i in PHYSICAL_BUTTONS if current[i] != baseline[i]]
            if changed:
                index = changed[0]
                time.sleep(DEBOUNCE_SEC)
                if self.read()[index] != baseline[index]:
                    self._node.get_logger().info(f"물리 버튼 DI {index} 감지")
                    while rclpy.ok():
                        if self.read()[index] == baseline[index]:
                            self._node.get_logger().info(f"물리 버튼 DI {index} 해제 확인")
                            return index
                        time.sleep(POLL_SEC)
            time.sleep(POLL_SEC)
        raise KeyboardInterrupt
