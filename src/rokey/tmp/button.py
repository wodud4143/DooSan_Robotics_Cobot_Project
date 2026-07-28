#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
test_buttons.py

DI 13~16 (스위치 1~4) 원시 값을 0.2초마다 계속 출력하는 최소 진단 스크립트.
coffee_node / web_ui 로직과 완전히 무관하게 동작하므로, "버튼을 눌러도 반응이
없을 때" 원인이 (a) 배선/DI 번호 문제인지 (b) coffee_node 쪽 로직 문제인지를
가장 빠르게 구분할 수 있습니다.

사용법
======
    ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 model:=m0609
    python3 test_buttons.py

버튼을 눌러보면서 터미널 출력을 확인하세요.

  - 버튼을 눌렀을 때 해당 DI 값이 0 -> 1로 바뀐다
      -> 배선/DI 번호는 정상. coffee_node의 button_watcher 쪽 로직/상태를 의심하세요.
        (예: coffee_node가 select_bean/done/error 상태가 아니어서 폴링을 건너뛰고
         있을 수 있습니다. `ros2 topic echo /dsr01/coffee_system/status`로 현재
         stage를 확인해 보세요.)

  - 버튼을 눌러도 값이 계속 0이다
      -> DI 번호가 실제 배선과 다르거나(예: 13~16이 아니라 다른 번호), 컨트롤박스
         스위치가 해당 접점에 연결되어 있지 않을 가능성이 큽니다. 티치펜던트의
         I/O 모니터링 화면에서 실제로 어떤 DI 번호가 반응하는지 직접 확인해 보세요.

  - 스크립트 자체가 에러로 죽는다 (ImportError, AttributeError 등)
      -> DSR_ROBOT2 쪽 문제이니 에러 메시지를 그대로 알려주세요.
"""

from __future__ import annotations

import time
from typing import Optional

import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

TARGET_DI = (13, 14, 15, 16)
POLL_INTERVAL_SEC = 0.2

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = rclpy.create_node("button_test", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import get_digital_input
    except ImportError as error:
        node.get_logger().error(f"DSR_ROBOT2 임포트 실패: {error}")
        node.destroy_node()
        rclpy.shutdown()
        return

    node.get_logger().info(
        f"DI {list(TARGET_DI)} 값을 {POLL_INTERVAL_SEC}초마다 출력합니다. "
        "버튼을 눌러보고 값이 바뀌는지 확인하세요. (Ctrl+C 종료)"
    )

    previous = {di: None for di in TARGET_DI}

    try:
        while rclpy.ok():
            values = {}
            for di in TARGET_DI:
                try:
                    values[di] = get_digital_input(di)
                except Exception as error:  # noqa: BLE001
                    values[di] = f"ERROR({error})"

            if values != previous:
                print(f"[{time.strftime('%H:%M:%S')}] DI 값: {values}", flush=True)
                previous = values

            time.sleep(POLL_INTERVAL_SEC)

    except KeyboardInterrupt:
        node.get_logger().info("종료합니다.")

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()