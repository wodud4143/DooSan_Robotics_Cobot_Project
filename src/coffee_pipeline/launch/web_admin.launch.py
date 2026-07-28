# =============================================================
# web_admin.launch.py — 브라우저 UI + 모니터 백엔드를 한 프로세스로
# -------------------------------------------------------------
# 실행: ros2 launch coffee_pipeline web_admin.launch.py
#       ros2 launch coffee_pipeline web_admin.launch.py control_enabled:=true
#   고객 화면: http://<로봇PC>:8000/    관리자: http://127.0.0.1:8000/admin
# 전제: 로봇 드라이버가 이미 떠 있어야 데이터가 들어온다 (monitor.launch.py와 동일).
# -------------------------------------------------------------
# monitor.launch.py와의 차이:
#   monitor.launch.py   = system_monitor + Qt dashboard (프로세스 2개)
#   web_admin.launch.py = web_ui 프로세스 하나. 그 안에 /coffee_webui_bridge와
#                         /system_monitor를 MultiThreadedExecutor로 같이 돌린다.
# 둘을 동시에 띄우면 /system_monitor가 둘이 된다 -> 그럴 땐
#   ros2 launch coffee_pipeline web_admin.launch.py embed_monitor:=false
#
# name=을 주지 않는 이유: launch_ros는 노드 이름이 확정된 경우에만 그 이름으로
# 파라미터를 키잉하고, 아니면 와일드카드 `/**`를 쓴다(launch_ros/actions/node.py:373).
# 여기선 한 프로세스 안의 노드 2개(브리지·모니터)에 모두 파라미터가 닿아야 하므로
# 이름을 비워 `/**`로 나가게 둔다.
# =============================================================

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_id", default_value="dsr01"),
        # 기본 false = 읽기 전용. true로 켜도 관리자 화면의 "제어 활성화"는 따로 눌러야 함.
        DeclareLaunchArgument("control_enabled", default_value="false"),
        # false면 web_ui가 /system_monitor를 임베드하지 않는다 (위 주석 참고).
        DeclareLaunchArgument("embed_monitor", default_value="true"),
        Node(
            package="coffee_pipeline",
            executable="web_ui",
            output="screen",
            parameters=[{
                "robot_id": LaunchConfiguration("robot_id"),
                "control_enabled": LaunchConfiguration("control_enabled"),
                "embed_monitor": LaunchConfiguration("embed_monitor"),
            }],
        ),
    ])
