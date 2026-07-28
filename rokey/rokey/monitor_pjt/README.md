# M0609 웹 관리자 모니터

`monitor_pjt`는 Doosan M0609의 상태를 웹 브라우저에서 확인하고, 제한된
수동 제어 명령을 ROS 2 서비스로 전달하는 관리자 모듈이다.

현재 버전은 `web_ui` 하나를 실행하면 다음 두 ROS 노드가 같은 프로세스에서
함께 시작된다.

- `coffee_webui_bridge`: FastAPI 웹 서버와 ROS 토픽 브리지
- `system_monitor`: M0609 상태 수집 및 실제 로봇 서비스 호출

따라서 웹 UI와 `system_monitor`를 별도 터미널에서 동시에 실행하면 안 된다.

## 주요 기능

관리자 화면은 `http://127.0.0.1:8000/admin`에서 제공되며 일반 웹 화면의
`관리자 모드` 버튼으로도 열 수 있다.

| 화면 | 표시 및 제어 내용 |
| --- | --- |
| 공정 진행 | 현재 커피 공정 단계, 진행률, 단계별 상태 |
| 1. 로봇 상태 | 로봇 상태, 운전 모드, 속도 모드, TCP 속도 |
| 2. 통신 상태 | ROS 연결, 서비스 준비 상태, RG2 연결 상태 |
| 3. 로봇 위치 | J1~J6 각도와 현재 TCP 좌표 |
| 4. 로봇 제어 | E-STOP, START, STOP, MANUAL/AUTO, XYZ 이동, TCP 회전, J6, RG2 |
| 5. IO / 그리퍼 | 컨트롤 박스 DI/DO 1~16 및 그리퍼 상태 |
| 6. 이벤트 로그 | 로봇 오류, 제어 명령, 통신 및 공정 이벤트 |

## 구조

```text
브라우저 (127.0.0.1:8000)
        │ HTTP / WebSocket
        ▼
web_ui 프로세스
├── coffee_webui_bridge
│   ├── 일반 커피 시스템 상태 수신
│   ├── 관리자 상태와 로그 수신
│   └── 관리자 명령 발행
└── system_monitor
    ├── M0609 상태·위치·IO 폴링
    ├── 관리자 상태·로그 발행
    └── Doosan motion/system 서비스 호출
        │
        ▼
Doosan bringup (/dsr01)
```

두 노드는 하나의 `MultiThreadedExecutor`에서 동작한다. FastAPI가 종료되면
executor와 두 ROS 노드도 함께 정리된다.

## 파일 구성

| 파일 | 역할 |
| --- | --- |
| `web_ui.py` | FastAPI 화면, 관리자 API, ROS 브리지와 `SystemMonitor` 통합 실행 |
| `system_monitor.py` | 로봇 상태 수집, 안전 게이트, 실제 제어 서비스 호출 |
| `snapshot.py` | 웹 화면에 전달하는 상태 데이터 모델 |
| `process_state.py` | 커피 공정 단계와 상태 메시지 규약 |
| `dashboard.py` | 기존 Qt 기반 관리자 대시보드 |
| `README.md` | 설치, 실행, 안전 및 문제 해결 문서 |
| `../../launch/web_admin.launch.py` | 웹 UI 단일 실행용 ROS 2 launch |

## ROS 인터페이스

### 내부 상태 및 명령 토픽

| 토픽 | 방향 | 내용 |
| --- | --- | --- |
| `/coffee_system/status` | 커피 시스템 → 웹 | 일반 화면에 표시할 공정 상태 JSON |
| `/system_monitor/status` | 모니터 → 웹 | 로봇·통신·위치·IO 상태 JSON |
| `/system_monitor/log` | 모니터 → 웹 | 관리자 이벤트 로그 |
| `/system_monitor/cmd` | 웹 → 모니터 | 이동·모드·정지·그리퍼 명령 JSON |

### 기본 로봇 인터페이스

기본 `robot_id`는 `dsr01`이며 다음 인터페이스를 사용한다.

- 상태: `/dsr01/joint_states`, `/dsr01/error`,
  `/dsr01/robot_disconnection`
- IO: `/dsr01/io/ctrl_box_digital_input_state`
- 시스템: `/dsr01/system/get_robot_state`,
  `/dsr01/system/get_robot_mode`, `/dsr01/system/set_robot_mode`,
  `/dsr01/system/set_robot_control`
- 위치: `/dsr01/aux_control/get_current_posx`,
  `/dsr01/aux_control/get_current_velx`
- 모션: `/dsr01/motion/move_line`, `/dsr01/motion/move_joint`,
  `/dsr01/motion/move_stop`
- 그리퍼: `/onrobot/sendCommand`

## 요구 환경

- Ubuntu 22.04
- ROS 2 Humble
- Doosan ROS 2 패키지와 `dsr_msgs2`
- OnRobot RG 메시지 및 서비스 패키지
- Python 3.10 이상
- FastAPI 0.95 이상
- Uvicorn 0.20 이상

Python 웹 의존성:

```bash
python3 -m pip install "fastapi>=0.95" "uvicorn>=0.20"
```

## 최초 빌드

아래 예시는 저장소가 `~/ws_cobot_pjt_main`에 clone된 경우다.

```bash
cd ~/ws_cobot_pjt_main

source /opt/ros/humble/setup.bash
rosdep install -r \
  --from-paths doosan-robot2 onrobot-ros2 rg2 rokey \
  --ignore-src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash
```

새 터미널을 열 때마다 `/opt/ros/humble`과 현재 작업 공간의
`install/setup.bash`를 다시 source해야 한다.

## 실행

### 1. M0609 bringup

실제 로봇 또는 가상 로봇 bringup을 먼저 실행한다. 실제 로봇 예시:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_cobot_pjt_main/install/setup.bash

ros2 launch m0609_rg2_bringup bringup.launch.py \
  mode:=real host:=192.168.1.100 model:=m0609
```

로봇 IP와 bringup 옵션은 현장 설정에 맞게 변경한다.

### 2. 웹 UI 단일 실행

새 터미널에서 다음 명령 하나만 실행한다.

```bash
cd ~/ws_cobot_pjt_main

source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rokey web_admin.launch.py robot_id:=dsr01
```

이 명령은 `web_ui`를 시작하며 `system_monitor`는 웹 UI 내부에서 자동으로
시작된다.

launch 없이 실행하려면:

```bash
ros2 run rokey web_ui
```

소스 파일을 직접 실행하려면:

```bash
cd ~/ws_cobot_pjt_main
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 rokey/rokey/monitor_pjt/web_ui.py
```

### 3. 브라우저 접속

로봇 PC의 브라우저에서 다음 주소로 접속한다.

```text
http://127.0.0.1:8000
```

관리자 화면 직접 주소:

```text
http://127.0.0.1:8000/admin
```

관리자 API는 안전을 위해 요청 클라이언트가 `127.0.0.1` 또는 `::1`인
경우에만 허용한다. 다른 PC에서 로봇 PC의 IP로 접속하면 일반 화면은 열릴
수 있지만 관리자 화면과 제어 API는 HTTP 403으로 차단된다.

### 4. 종료

웹 UI를 실행한 터미널에서 `Ctrl+C`를 누르면 웹 서버와 내장
`system_monitor`가 함께 종료된다.

## Launch 인자

| 인자 | 기본값 | 설명 |
| --- | --- | --- |
| `robot_id` | `dsr01` | Doosan 토픽과 서비스에 사용할 로봇 이름 |
| `control_enabled` | `false` | 모니터 시작 시 제어 게이트의 초기 상태 |

예시:

```bash
ros2 launch rokey web_admin.launch.py \
  robot_id:=dsr01 control_enabled:=false
```

브라우저가 관리자 화면을 열면 체크박스 상태를 기준으로 제어 게이트를 다시
설정하므로, 기본값 `false`를 유지하고 화면에서 명시적으로
`제어 활성화`를 선택하는 방식을 권장한다.

## 제어 동작과 제한

### 제어 활성화

이동, 모드 변경, START 및 그리퍼 명령은 `제어 활성화`가 켜져 있어야 한다.
체크박스는 버튼 표시만 바꾸는 것이 아니라 `system_monitor` 내부의
서버 측 안전 게이트도 함께 변경한다.

STOP과 E-STOP은 제어 게이트가 꺼져 있어도 정지할 수 있다.

### 버튼별 동작

| 버튼 | 동작 |
| --- | --- |
| E-STOP | `MoveStop`의 긴급 정지 모드 호출 |
| STOP | 소프트 정지 호출 |
| START | `SAFE_STOP`을 reset하여 `STANDBY` 복귀 시도 |
| MANUAL/AUTO | 로봇 운전 모드 변경 |
| X/Y/Z ± | `DR_BASE` 기준 상대 `moveL` |
| A/B/C ± | 현재 TCP 자세와 TOOL offset을 이용한 절대 회전 목표 생성 |
| J6 ± | 현재 관절 위치 기준 J6 상대 목표를 만들어 `moveJ` 호출 |
| 그리퍼 열기/닫기 | `/onrobot/sendCommand`에 `o` 또는 `c` 명령 전달 |

기본 선속도는 `20 mm/s`이며 백엔드는 입력 선속도를 `1~300 mm/s` 범위로
제한한다. 이전 모션 응답을 기다리는 동안 추가 이동 명령은 무시한다.

## 안전 주의사항

- 동작 전 로봇 주변, 그라인더, 드리퍼, 컵과 작업자가 안전 영역 밖에 있는지
  확인한다.
- 처음에는 `1 mm`와 같은 작은 이동 간격과 낮은 속도로 방향을 확인한다.
- TCP offset 회전은 현재 TCP 자세가 정상 수신된 상태에서만 사용한다.
- `START`는 커피 공정 시작 버튼이 아니라 안전정지 상태 복귀 명령이다.
- 웹 E-STOP은 소프트웨어 서비스 호출이며 물리 E-Stop을 대체하지 않는다.
- 실제 로봇 운용 중에는 항상 물리 E-Stop에 즉시 접근할 수 있어야 한다.
- 웹 UI와 독립 `system_monitor`를 동시에 실행하지 않는다.

## 상태 확인

ROS 노드와 인터페이스 확인:

```bash
ros2 node list
ros2 topic hz /dsr01/joint_states
ros2 topic echo --once /system_monitor/status
ros2 service list | rg '^/dsr01/(system|motion|aux_control)'
```

관리자 화면에서 다음 항목을 먼저 확인한다.

1. 상단 상태가 `정상 — STANDBY`로 표시되는지 확인한다.
2. 통신 상태의 ROS와 서비스가 연결 상태인지 확인한다.
3. J1~J6 및 TCP 위치가 실제 로봇과 일치하는지 확인한다.
4. 그 후 `제어 활성화`를 체크하고 작은 이동부터 시험한다.

## 문제 해결

### `ModuleNotFoundError: No module named 'dsr_msgs2'`

Doosan 메시지가 설치된 작업 공간을 source하지 않은 상태다.

```bash
source /opt/ros/humble/setup.bash
source ~/ws_cobot_pjt_main/install/setup.bash
```

아직 빌드하지 않았다면 `colcon build --symlink-install`을 먼저 수행한다.

### `address already in use` 또는 포트 8000 충돌

기존 웹 UI가 아직 실행 중인지 확인한다.

```bash
ss -ltnp 'sport = :8000'
```

기존 웹 UI 터미널에서 `Ctrl+C`로 종료한 뒤 다시 실행한다.

### 관리자 화면이 HTTP 403을 반환함

관리자 기능은 로봇 PC의 localhost에서만 허용한다. 로봇 PC에서
`http://127.0.0.1:8000/admin`으로 접속한다.

### 화면이 `ROS 연결 대기`에 머무름

bringup과 상태 토픽을 확인한다.

```bash
ros2 node list
ros2 topic list | rg 'dsr01|system_monitor'
ros2 topic hz /dsr01/joint_states
```

`robot_id`가 bringup의 로봇 이름과 다르면 launch 인자를 맞춘다.

### 서비스가 `미연결`로 표시됨

Doosan bringup의 system, motion 및 aux_control 서비스가 준비되지 않은
상태다.

```bash
ros2 service list | rg '^/dsr01/(system|motion|aux_control)'
```

서비스가 없다면 bringup 로그와 실제 로봇 연결 상태를 먼저 확인한다.

### RG2가 `미연결`로 표시됨

OnRobot 메시지 패키지와 서비스가 실행 중인지 확인한다.

```bash
ros2 service list | rg '/onrobot/sendCommand'
```

가상 모드와 실제 모드의 그리퍼 드라이버 구성이 다를 수 있으므로 사용하는
bringup 설정도 함께 확인한다.

### Fast DDS SHM 오류가 출력됨

`RTPS_TRANSPORT_SHM Error`가 출력되어도 노드가 계속 시작되고 ROS 상태가
정상 수신된다면 웹 UI 기능은 동작할 수 있다. 실제 통신이 끊겼다면 이전에
비정상 종료된 ROS 프로세스가 남아 있는지 먼저 확인하고 관련 터미널을
정상 종료한 뒤 bringup부터 다시 실행한다.

## 개발자 확인

로봇 없이 순수 상태 및 좌표 계산 로직을 확인:

```bash
cd ~/ws_cobot_pjt_main
source /opt/ros/humble/setup.bash
source install/setup.bash

PYTHONPATH="$PWD/rokey:${PYTHONPATH:-}" \
  python3 -m rokey.monitor_pjt.system_monitor --selftest
```

패키지 빌드 및 실행 등록 확인:

```bash
colcon build --packages-select rokey --symlink-install
source install/setup.bash

ros2 pkg executables rokey | rg 'system_monitor|web_ui'
ros2 launch rokey web_admin.launch.py --show-args
```
