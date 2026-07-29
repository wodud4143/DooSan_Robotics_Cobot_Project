# ☕ 협동 로봇의 핸드 '그립' 커피 자동화 (Robot Hand-Drip Coffee System)

> **조 이름:** F-3 · Team **SPIRAL BUCKS**
> **팀원:** 이재영(팀장) · 김두용 · 신준원 · 김관희 · 조지혁
> **지도 멘토:** 이일주
> **과정:** [두산로보틱스] 지능형 로보틱스 엔지니어 — 협동-1: ROS2를 활용한 로봇 자동화 공정 시스템 구현

Doosan **M0609** 협동로봇과 **OnRobot RG2** 그리퍼로 핸드드립 커피 추출 전 과정
(원두 계량 → 분쇄 → 필터 투입 → 나선 드립 → 서빙)을 **비전 센서 없이 고정 교시 좌표만으로** 자동화한 프로젝트입니다.

| 항목 | 내용 |
|:---|:---|
| 로봇 제어 노드 | `src/rokey/rokey/coffee_system.py` |
| 웹 UI · 브릿지 | `src/rokey/rokey/web_ui.py` |
| 상태 모니터 | `src/rokey/rokey/monitor_pjt/system_monitor.py` |
| ROS2 패키지명 | `rokey` |
| 워크스페이스 | `~/ws_cobot_pjt/ws_dsr` |

---

## 1. ⭐ 주요 기능 (Features)

### 1-1. 자동 커피 추출 5단계 공정

| 단계 | 함수 | 내용 |
|:---:|:---|:---|
| ① | `bean_drop()` | 스푼 파지 → 원두 계량 → **이동 + 관절 회전 동시 실행**으로 스푼 끝 위치를 고정한 채 그라인더 호퍼에 투입 |
| ② | `grinder()` | 크랭크 손잡이 파지 → **순응 제어(task_compliance_ctrl) 진입** → `movec`/`amovec` 원호 모션으로 분쇄, `check_motion()` 폴링으로 실시간 회전 진행률(%) 산출 |
| ③ | `dripper_in()` | 분쇄 원두 병 파지 → 드리퍼 위 `move_periodic` 주기 운동(Rx 2° 단축 진동) → **외력(4 N) 기반 "두드림" 완료 감지** |
| ④ | `spiral_pour()` | 주전자 파지 → `pot` TCP로 전환 → **100개 6D 경유점 `movesx` 내향 스파이럴 드립** (r = 44 mm, 5회전, 15 s) → 원위치 반환 |
| ⑤ | `final_drip()` | `mug` TCP를 컵 입구로 재정의 → 배출 지점을 고정한 채 자세만 55° 기울여 붓기 → 저장한 시작 자세로 직접 복귀 |

### 1-2. 제어 핵심 3가지

<p align="center">
  <img src="./images/control_core.png" alt="제어 핵심 3가지" width="720">
</p>

* **4.0 N — 순응 / 힘 제어**: 스푼 파지, 크랭크 회전, 병 원위치 구간에서 외력 변화를 임계값과 비교해 성공/실패 판정
* **3·5·7·10 — 회전 기반 그라인딩**: 분쇄 굵기를 크랭크 회전 수로 매핑(1회전 = `movec` 360°) 후 현재/전체 회전량 카운트
* **DI 13~16 — 버튼 기반 명령**: 원두 종류(에티오피아·콜롬비아·브라질·과테말라)와 분쇄 굵기를 물리 버튼 하나로 선택

### 1-3. 나선 드립 궤적 생성 (핵심 기술)

<p align="center">
  <img src="./images/spiral_resampling.png" alt="등호길이 재표본화" width="760">
</p>

* Doosan 내장 `move_spiral()`은 **자세(A, B, C) 파라미터가 없어** "나선 이동 + 주전자 기울임"을 하나로 표현할 수 없음 → 곡선 명령 개념을 원천 제거
* 위치는 **삼각함수**로, 자세는 **회전행렬**로 직접 계산해 6D 경유점 `P_i = [X, Y, Z, A, B, C]` 생성 → `movesx` 단일 연속 경로로 실행
* **등호길이 재표본화**: 4,000개 임시점 → 인접 거리 누적 → 이동거리 등간격 100개 경유점 재배치 (각도 간격은 다르지만 실제 이동거리는 균일 → 유량 일정)

<p align="center">
  <img src="./images/smoothstep.png" alt="5차 Smoothstep" width="760">
</p>

* **5차 Smoothstep** (`10u³ − 15u⁴ + 6u⁵`)으로 기울기 blend → 시작·끝에서 속도·가속도가 모두 0으로 수렴, 급출발/급정지 없이 물줄기 제어
* 실행 전 전 구간 수치 검증(경유점 간 이동량 5 mm / 회전량 3° 이내), 실행 후 실제 TCP 이탈량 3 mm 초과 시 경고

### 1-4. 예외 처리 & Fail-Safe

**① 3단 폴백 파지 검증 (`GripMonitor.verify_grip`)**

<p align="center">
  <img src="./images/grip_detection.png" alt="그리퍼 파지 판정" width="760">
</p>

| 순위 | 신호 | 판정 |
|:---:|:---|:---|
| 최우선 | `/onrobot/grip_detected` (하드웨어 grip 비트) | Modbus로 읽은 값이 있으면 즉시 확정 |
| 차선 | `/onrobot_joint_states` → `effort` | 물체 파지 시 40 유지(stall), 빈손은 0 |
| 최후 | `/onrobot_joint_states` → `position` 갭 | 빈손 정착 0.7587 rad vs 40 N 파지 0.7141 rad, 갭 ≈ **0.045 rad**의 절반을 마진으로 사용 |

**② 그리퍼 신호 워치독 (20 Hz, fail-closed)**

<p align="center">
  <img src="./images/gripper_signal_timeline.png" alt="신호 두절 감지 → 정지" width="760">
</p>

`create_timer(0.05, _watchdog)`로 50 ms마다 감시 → `/OnRobotRGInput` **1.0초 이상 미수신** 또는 **gSTA 세이프티 비트** 감지 시
`이상 감지 → 오류 래치(idempotent) → motion/move_stop(stop_mode=1) → 오류 화면 잠금` 4단계를 한 호흡에 실행

**③ 사이클 전체가 아니라, 실패한 단계만 재실행**

<p align="center">
  <img src="./images/stage_retry.png" alt="단계 단위 복구" width="760">
</p>

`run_protected_stage()`가 실패 단계만 처음부터 재실행하며, 전용 TCP를 쓰던 중이었다면 `restore_default_context_after_recovery()`로 기본 TCP/Tool 원복

**④ 그 외 방어 로직**

| 예외 | 대응 |
|:---|:---|
| AUTO 모드에서 `set_tcp()` 거부 | `drl/drl_start`로 인라인 DRL `set_tcp(...)` 강제 실행 후 `get_drl_state`가 PLAY를 벗어날 때까지 대기 |
| DSR_ROBOT2 초기 discovery 경쟁 (무한 Hang) | 대표 서비스 `motion/move_joint` 하나를 `wait_for_service()`로 게이팅 (고정 sleep 방식 폐기) |
| 불특정 특이점 발생 | 공정 시작 시 `set_singularity_handling(DR_AVOID)` 사전 적용 |
| `RobotState` 토픽 미수신 | 3초(`BUTTON_SOURCE_WAIT_SEC`) 내 미수신 시 `io/get_ctrl_box_digital_input` 폴링으로 자동 전환 |
| `movesx()` 인자 시그니처 버전 차이 | `TypeError` 포착 후 대체 인자 조합으로 재시도 |

### 1-5. 웹 인터페이스

| 화면 | 경로 | 접근 |
|:---|:---|:---|
| 공정 진행 화면 | `/` | 공개 |
| 단계별 테스트 | `/test` | 로봇 PC(127.0.0.1) 전용 |
| 관리자 대시보드 | `/admin` | 로봇 PC(127.0.0.1) 전용 |

* `/ws` WebSocket으로 **0.2초 간격 상태 변경분만 push**
* 전체 공정 속도 **10~100% 실시간 변경** (`motion/change_operation_speed`)
* 관리자 화면: 소프트 E-Stop, Jog(J1~J6 / XYZ·RxRyRz), AUTO↔MANUAL 전환, 그리퍼 수동 개폐, 이벤트 로그 스트리밍(최대 300줄)

<p align="center">
  <img src="./src/rokey/rokey/web_ui_screenshots/s01_bean_select.png" alt="원두 선택 화면" width="400">
  <img src="./src/rokey/rokey/web_ui_screenshots/s06_spiral_pour.png" alt="스파이럴 드립 화면" width="400">
</p>
<p align="center">
  <img src="./src/rokey/rokey/web_ui_screenshots/admin_page.png" alt="관리자 대시보드" width="400">
  <img src="./src/rokey/rokey/web_ui_screenshots/s10_grip_failure.png" alt="파지 실패 복구 화면" width="400">
</p>

---

## 2. 🎨 시스템 설계 및 플로우 차트

### 2-1. 시스템 설계도 (System Architecture)

<p align="center">
  <img src="./images/flow_chart_detail.png" alt="상세 상태 흐름도" width="380">
</p>

* *설명: Order UI → Robot Controller → Spoon / Grinder / Bottle / dripper / Pot / Cup 서브루틴별 상세 상태 전이도입니다. 각 서브루틴은 `Gripper On/Off`와 파지 검증 분기를 포함합니다.*


<p align="center">
  <img src="./images/system_design.png" alt="시스템 설계도" width="620">
</p>

* *설명: 사용자는 브라우저에서 **HTTP**로 FastAPI Web UI Server에 접속합니다. Web UI Server는 **ROS2 토픽**(`/coffee_system/status`, `/coffee_system/control`)으로 Robot Control Node와 통신하고, Robot Control Node는 `dsr_controller2`를 통해 **TCP/IP**로 M0609 컨트롤러에 모션 서비스를 호출합니다. RG2 그리퍼는 컨트롤 박스 DO 1·2 접점 조합과 Modbus TCP 상태 신호로 제어·감시됩니다.*

<p align="center">
  <img src="./images/dev_environment.png" alt="개발 환경" width="760">
</p>

* *설명: **UI**(JavaScript + FastAPI) / **Control**(Python + ROS2 + DRL) / **Execution**(M0609 + Gripper + Workcell) 3계층 구성입니다.*

### 2-2. 플로우 차트 (Flow Chart)

<p align="center">
  <img src="./images/flow_chart.png" alt="플로우 차트" width="880">
</p>

* *설명: 주문 입력(①~③)부터 스푼 파지·원두 투입(⑤~⑧), 그라인딩(⑨~⑫), 드리퍼 투입(⑬~⑮), 물 붓기(⑯~⑱), 서빙(⑲~⑳)까지 20단계 전체 프로세스입니다.*


### 2-3. 워크스페이스 배치도 (Workcell Layout)

<p align="center">
  <img src="./images/workspace_layout.png" alt="작업 공간 도면" width="820">
</p>

* *설명: 1210 × 650 mm 작업대 위 5개 구역 — **[1]** Roasted Bean Spoon, **[2]** Grinder / Grinded Bean Bottle(Ø250 Grinding Area), **[3]** Warm Water Cup, **[4]** Drip Area, **[5]** Serve Area. M0609 가동 반경 Ø1558, Joint1 간섭 영역 Ø411. RG2 그리퍼 폭은 Grip 5 mm / Spoon·Cup Ready 35 mm / Handle·Bottle Ready 70 mm로 운용합니다. (역설계 도면이므로 치수는 실제 코드값과 완전히 일치하지 않습니다.)*

<p align="center">
  <img src="./images/project_structure.png" alt="실제 워크셀 사진" width="760">
</p>

---

## 3. 🖥️ 운영체제 환경 (OS Environment)

| 항목 | 버전 |
|:---|:---|
| **OS** | Ubuntu 22.04 LTS |
| **ROS Version** | ROS 2 Humble Hawksbill |
| **Language** | Python 3.10.12 |
| **Web Framework** | FastAPI + Uvicorn (ASGI) |
| **로봇 제어** | DRL (Doosan Robot Language) / `DSR_ROBOT2` Python API |
| **로봇 드라이버** | `doosan-robot2` (dsr_controller2) |
| **그리퍼 드라이버** | `onrobot-ros2` (Modbus TCP) |
| **IDE** | VS Code |
| **네트워크** | 로봇 `192.168.1.100` · 그리퍼 컴퓨트박스 `192.168.1.1` · Web UI `0.0.0.0:8000` |

---

## 4. 🛠️ 사용 장비 목록 (Hardware List)

| 장비명 (Model) | 수량 | 비고 |
|:---|:---:|:---|
| **Doosan M0609** 협동로봇 | 1 | 6 DOF, 가반하중 6 kg, 작업반경 900 mm |
| **OnRobot RG2** 그리퍼 | 1 | 최대 개폐폭 100 mm, 파지력 40 N, Modbus TCP |
| **Laptop (제어 PC)** | 1 | Ubuntu 22.04, ROS2 Humble, FastAPI 서버 호스팅 |
| **Teaching Pendant** | 1 | 교시 좌표(`System.drvar`) 취득, Tool/TCP 프리셋 등록 |
| **아날로그 버튼** | 4 | 컨트롤 박스 **DI 13~16** — 원두 선택 / 분쇄 굵기 선택 / 관리자 호출 / 재시작 승인 |
| **Lego 블록 지그** | 1 set | 그라인더·드리퍼·병 고정 지그 (커피 툴 지그 역할, 반복 정밀도 확보) |
| **주전자 (Pot)** | 1 | 나선 드립용, 전용 TCP `pot` 등록 |
| **Spoon** | 1 | 원두 계량용, 전용 파지 프리셋(35 mm) |
| **Grinder** | 1 | 수동 크랭크형, 회전 수로 분쇄 굵기 제어 |
| **Mug (물컵)** | 1 | 서빙용, 전용 TCP `mug`(컵 입구 끝점) 등록 |
| 드리퍼 / 필터 홀더 | 1 | 추출부 |
| 분쇄 원두 Bottle | 1 | 그라인더 하단 수거통 겸 이송 용기 |

---

## 5. 📦 의존성 (Dependencies)

### 5-1. 시스템 패키지 (APT)

```bash
sudo apt update
sudo apt install libpoco-dev

# ROS2 빌드 및 실행
sudo apt install ros-humble-joint-state-publisher-gui \
    ros-humble-xacro \
    ros-humble-gazebo-ros-pkgs

# 제어 및 하드웨어 인터페이스
sudo apt install ros-humble-hardware-interface \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers
```

### 5-2. Python 패키지 — `requirements.txt`

```txt
# --- Web UI (web_ui.py) ---
fastapi>=0.110.0
uvicorn[standard]>=0.27.0
websockets>=12.0

# --- 로봇 제어 / 궤적 연산 (coffee_system.py) ---
numpy>=1.21.5

# --- OnRobot RG2 Modbus TCP 드라이버 ---
pymodbus==3.6.9
```

```bash
pip3 install -r requirements.txt
```

> `pymodbus`는 `onrobot_rg_control/setup.py` 기준 `3.6.9`입니다.
> 워크스페이스 초기 안내 문서에는 `3.3.2`로 되어 있어, 드라이버 실행 중 Modbus 오류가 나면 두 버전을 교차 확인하세요.

### 5-3. ROS 2 패키지 의존성 (`rokey/package.xml`)

| 구분 | 패키지 |
|:---|:---|
| 필수 | `rclpy`, `std_msgs`, `sensor_msgs`, `action_msgs` |
| 로봇 | `dsr_msgs2`, `dsr_common2` (`doosan-robot2`) |
| 그리퍼 | `onrobot_rg_msgs` (`onrobot-ros2`) |
| 실행 의존 | `python3-numpy`, `python3-matplotlib`, `python3-tk` |

```bash
cd ~/ws_cobot_pjt/ws_dsr
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
```

---

## 6. ▶️ 실행 순서 (Usage Guide)

### Step 0. 워크스페이스 빌드 (최초 1회)

```bash
mkdir -p ~/ws_cobot_pjt/ws_dsr/src
cd ~/ws_cobot_pjt/ws_dsr/src
git clone https://github.com/wodud4143/DooSan_Robotics_Cobot_Project.git .

cd ~/ws_cobot_pjt/ws_dsr
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install
source install/setup.bash
```

**Real 모드 사전 조건 — UDP 특권 포트 해제 (필수)**

```bash
sudo sysctl -w net.ipv4.ip_unprivileged_port_start=0
# 재부팅 후에도 유지
echo 'net.ipv4.ip_unprivileged_port_start=0' | sudo tee /etc/sysctl.d/99-ros2-doosan.conf
```

---

### Step 1. 로봇 + 그리퍼 브링업 (터미널 ①)

로봇 전원을 켜고 티치펜던트를 **AUTO 모드 / SERVO ON** 상태로 둔 뒤 실행합니다.
`m0609_rg2_bringup`이 `dsr_controller2`와 OnRobot RG2 드라이버(`OnRobotRGControllerServer`)를 함께 기동합니다.

```bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash

# Real 모드 (실제 로봇)
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 model:=m0609

# Virtual 모드 (시뮬레이션 — DRCF 에뮬레이터 필요)
ros2 launch m0609_rg2_bringup bringup.launch.py
```

**확인 사항** — 아래 토픽이 살아 있어야 다음 단계로 진행합니다.

```bash
ros2 topic hz /OnRobotRGInput      # 그리퍼 상태 (1.0초 이상 끊기면 워치독이 공정을 정지시킴)
ros2 topic echo /dsr01/joint_states --once
```

---

### Step 2. 메인 제어 노드 실행 (터미널 ②)

> ⚠️ **이 노드는 실행 직후 실제 로봇 모션을 수행합니다.**
> 그라인더·드리퍼·병·컵·스푼의 위치가 교시 당시(`System.drvar`)와 동일한지, 작업 공간에 사람/장애물이 없는지 반드시 확인하십시오.

```bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
ros2 run rokey coffee_system
```

기동 시 `motion/move_joint` 서비스가 매칭될 때까지 `컨트롤러 서비스 연결 대기 중...` 로그를 반복 출력합니다.
이 메시지가 멈추고 `WAITING_BEAN_SELECT` 상태가 되면 정상입니다.

---

### Step 3. 웹 UI 서버 실행 (터미널 ③)

`web_ui.py`는 FastAPI 서버와 함께 `system_monitor` 노드를 lifespan에서 동시 기동합니다.

```bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
ros2 run rokey web_ui
# → Uvicorn running on http://0.0.0.0:8000
```

---

### Step 4. 브라우저 접속 & 공정 시작

| 화면 | URL | 접근 제한 |
|:---|:---|:---|
| 공정 진행 화면 | `http://localhost:8000/` | 공개 (같은 네트워크의 다른 기기에서도 접속 가능) |
| 단계별 테스트 | `http://127.0.0.1:8000/test` | 로봇 PC 전용 |
| 관리자 대시보드 | `http://127.0.0.1:8000/admin` | 로봇 PC 전용 |

**정상 공정 진행 순서**

1. 화면에 `STEP 01 · 원두 선택 대기` 표시 → **물리 버튼 DI 13~16** 중 하나를 눌러 원두 선택
2. 자동으로 `bean_drop` 진행
3. `STEP 03 · 분쇄 굵기 선택 대기` → **DI 13~16**으로 굵기 선택 (3 / 5 / 7 / 10 회전, 15초 내 미입력 시 DI 13 자동 선택)
4. `grinder` → `dripper_in` 자동 진행
5. `dripper_in` 종료 시 **병을 손으로 가볍게 두드려(4 N 이상)** 완료 신호 전달
6. `spiral_pour` → `final_drip` 자동 진행 → `STEP 07 · 커피 완성`
7. 새 주문은 **DI 13**을 눌러 시작

---

### Step 5. (선택) 단계별 개별 테스트

전체 공정 대신 `/test` 페이지에서 `bean_drop` / `grinder` / `dripper_in` / `spiral_pour` / `final_drip` /
`gripper_open` / `gripper_close`를 개별 실행할 수 있습니다.
단계 테스트는 **해당 단계 시작 위치에 물체를 미리 배치**하고 작업 공간을 비운 뒤 실행하십시오.

---

### 종료

각 터미널에서 `Ctrl + C` (역순: Step 3 → Step 2 → Step 1).
`coffee_system`은 `KeyboardInterrupt`를 받아 executor 종료 → 노드 destroy → `rclpy.shutdown()` 순으로 정리합니다.

---

## 7. 📡 부록 — 노드 · 토픽 · 서비스 요약

### 7-1. 노드 구성

| 노드 | 파일 | 역할 |
|:---|:---|:---|
| `coffee_webui_bridge` | `web_ui.py` — `CoffeeWebBridge` | 브라우저 ↔ ROS 중계 (FastAPI 프로세스 내 rclpy 노드) |
| `system_monitor` | `monitor_pjt/system_monitor.py` | 관리자 화면 전용. 10 Hz 로봇 상태 스냅샷 발행 + 수동 제어 중계 |
| `dsr01/m0609_coffee_system_single_tilt_v2` | `coffee_system.py` — `main()` | 실제 공정을 순차 실행하는 로봇 제어 메인 스레드 |
| `…_web_control` | `coffee_system.py` — `CoffeeControlBridge` | 메인 스레드가 `movej`/`movel`로 블로킹된 동안에도 웹 명령을 받는 별도 노드 |
| `dsr_controller2` | `doosan-robot2` (외부) | 모든 `motion/*`, `force/*`, `io/*`, `tcp/*`, `tool/*`, `drl/*`, `system/*`, `aux_control/*` 서비스 서버 |
| `OnRobotRGControllerServer` | `onrobot-ros2` (외부) | RG2 Modbus TCP 드라이버, gSTA 상태 발행 |

### 7-2. 주요 토픽

| 토픽 | 타입 | 발행 → 구독 | 역할 |
|:---|:---|:---|:---|
| `/coffee_system/status` | `std_msgs/String` (JSON) | 로봇 노드 → 웹 UI | 공정 단계·진행률·복구 상태 (0.2 s 폴링용) |
| `/coffee_system/control` | `std_msgs/String` (JSON) | 웹 UI → 로봇 노드 | `start_test`, `set_speed` |
| `/system_monitor/status` | `std_msgs/String` (JSON) | monitor → 웹 UI | 조인트각·모드·TCP pose·안전 판정 (10 Hz) |
| `/system_monitor/log` | `std_msgs/String` | monitor → 웹 UI | 이벤트/오류 로그 스트림 (`/rosout` 합류, 최대 300줄) |
| `/system_monitor/cmd` | `std_msgs/String` (JSON) | 웹 UI → monitor | `estop`, `stop`, `start`, `set_mode`, `move_task`, `move_joint6`, `gripper` |
| `/dsr01/msg/robot_state` 외 2종 | `dsr_msgs2/msg/RobotState` | 컨트롤러 → 로봇 노드 | `controller_digital_input` 비트마스크로 DI 13~16 읽기 |
| `/OnRobotRGInput` | `onrobot_rg_msgs/OnRobotRGInput` | RG2 드라이버 → 로봇 노드 | gSTA 권위 신호 (fail-closed 판정) |
| `/onrobot/grip_detected` | `std_msgs/Bool` | 외부 → 로봇 노드 | 하드웨어 grip 비트 (파지 1순위) |
| `/onrobot_joint_states` | `sensor_msgs/JointState` | 외부 → 로봇 노드 | effort / position 기반 보조 파지 판정 |

### 7-3. 주요 서비스 (전부 `dsr_controller2`가 서버)

| 분류 | 서비스 | 용도 |
|:---|:---|:---|
| 탐색 | `motion/move_joint` | 기동 시 discovery 게이팅 (`wait_for_service`) |
| 모션 | `motion/move_joint`, `move_line`, `move_circle`, `move_spline_task`, `move_periodic` | 관절/직선/원호/스플라인/주기 모션 |
| 모션 | `motion/check_motion` | 그라인더 원호 진행 여부 0.1 s 폴링 → 회전 진행률 |
| 모션 | `motion/change_operation_speed` | 전체 공정 속도 10~100 % 실시간 변경 |
| 모션 | `motion/move_stop` | 신호 단절 시 즉시 정지 / 관리자 E-Stop |
| 모션 | `motion/set_singularity_handling` | `DR_AVOID` 특이점 자동 회피 |
| 모션 | `motion/jog`, `motion/fkin` | 관리자 조그, 순기구학 |
| 힘 제어 | `force/task_compliance_ctrl`, `release_compliance_ctrl`, `set_stiffnessx` | 그라인더 순응 제어 (`[1500,1500,2500,150,150,200]`) |
| I/O | `io/set_ctrl_box_digital_output` | **DO 1·2 조합으로 RG2 그립/열기 제어** |
| I/O | `io/get_ctrl_box_digital_input` | DI 13~16 폴백 폴링 |
| 조회 | `aux_control/get_current_posx`, `get_current_posj`, `get_current_velx`, `get_tool_force` | 자세·속도·외력 조회 |
| TCP/Tool | `tcp/set_current_tcp`, `get_current_tcp`, `tool/set_current_tool`, `get_current_tool` | `GripperDA_v1` ↔ `pot` ↔ `mug` 전환 |
| DRL | `drl/drl_start`, `drl/get_drl_state` | AUTO 모드 `set_tcp` 거부 시 폴백 |
| 시스템 | `system/get_robot_system`, `get_robot_state`, `get_robot_mode`, `set_robot_mode`, `set_robot_control` | 상태 조회 및 관리자 제어 |
| 그리퍼 | `/onrobot/sendCommand` | 관리자 화면 수동 개폐 전용 (공정은 DO 1·2 사용) |

> 📄 전체 통신 명세는 **`docs/커피_시스템_통신_정의서.pdf`** 참고
> (12 토픽 / 27 서비스 / 8 HTTP·WS 엔드포인트 / 5 예외처리 흐름)

---

## 8. 📂 디렉터리 구조

```
DooSan_Robotics_Cobot_Project/
├── README.md
├── requirements.txt
├── images/                              # README 이미지
└── src/
    ├── rokey/                           # ★ 본 프로젝트 패키지
    │   ├── package.xml
    │   ├── setup.py
    │   └── rokey/
    │       ├── coffee_system.py         # ★ 로봇 제어 메인 노드 (공정 5단계 + 예외 복구)
    │       ├── web_ui.py                # ★ FastAPI 웹 UI · ROS 브릿지
    │       ├── monitor_pjt/
    │       │   ├── system_monitor.py    # 관리자용 상태 모니터 노드
    │       │   ├── snapshot.py          # 상태 스냅샷 dataclass
    │       │   └── process_state.py     # 공정 상태 규약
    │       └── web_ui_screenshots/      # UI 화면 캡처
    ├── doosan-robot2/                   # Doosan ROS2 드라이버 (외부)
    ├── onrobot-ros2/                    # OnRobot RG2 드라이버 (외부)
    └── rg2/                             # m0609_rg2_bringup / moveit (외부)
```
---

## 9. 🧯 트러블슈팅

| 증상 | 원인 | 조치 |
|:---|:---|:---|
| `컨트롤러 서비스 연결 대기 중...` 무한 반복 | bringup 미실행 / 네임스페이스 불일치 | Step 1 확인, `ros2 service list \| grep motion/move_joint` |
| 노드 기동 직후 그대로 멈춤 (Hang) | DSR_ROBOT2 discovery 미완료 상태에서 API 호출 | 이미 `wait_for_service()` 게이팅 적용됨. 그래도 발생하면 bringup 재기동 |
| 즉시 `장비 오류: 그리퍼 상태 이상` 화면 | `/OnRobotRGInput` 2.0 s(`STARTUP_WAIT_SEC`) 내 미수신 | 그리퍼 전원·이더넷·컴퓨트박스 IP(`192.168.1.1`) 확인 |
| 파지했는데 `그리퍼 파지 실패` | grip 비트/effort/position 3단 폴백 모두 실패 | RG2 캘리브레이션, `GRIP_EMPTY_CLOSED_POSITION_RAD` 재측정 |
| `set_tcp()` 후에도 TCP 미반영 | AUTO 모드 TCP 변경 거부 | DRL 폴백이 자동 동작. 티치펜던트에 `pot` / `mug` / `GripperDA_v1` 프리셋 등록 여부 확인 |
| `movesx() TypeError` | DSR_ROBOT2 버전별 인자 시그니처 차이 | 방어 로직이 대체 조합 재시도. 전부 실패 시 로그의 시그니처 확인 |
| Real 모드 통신 실패 | UDP 특권 포트 미해제 | Step 0의 `sysctl` 설정 적용 후 재실행 |

---

## 10. 📝 자체 평가 및 향후 계획

**완성도 자체 평가: 9.5 / 10**

**보완할 점**
1. WorkSpace 확장 구성으로 충돌 여유 확보 (30 mm → 50 mm)
2. 완전 자동화를 위한 **Vision 도입 노드** 명시 필요 (현재는 고정 교시 좌표 기반, 비전 요구량 0)

**팀원별 기여**

| 이름 | 역할 | 담당 업무 |
|:---:|:---:|:---|
| 이재영 | 팀장 | M0609 Process Develop, Integration Manager — 핸드드립 과정 Imitate, 내장 나선 명령의 한계를 극복한 궤적 생성·검증·실행 |
| 김관희 | 팀원 | ROS2 Gripper Management, Error TroubleShooting — 그리퍼 예외 상황 처리 및 정상 공정 복귀 알고리즘 |
| 김두용 | 팀원 | Pooling Process Develop — Tool 위치 데이터 MI, 곡선 이동 디버깅 및 시뮬레이션 |
| 신준원 | 팀원 | M0609 Process Develop — TCP 및 좌표계 Configuration, 로봇 Dynamics 설계 |
| 조지혁 | 팀원 | Hardware setup — 두산로봇 패키지 Structure Reorganize, 시스템 모니터 제작 |
| 이일주 | 멘토 | 아이디어 구체화, 협동로봇 기능 구현 조언, 예외처리 피드백 |

---

<p align="center">
  <b>Team SPIRAL BUCKS · COFFEE AUTOMATION</b><br>
  <i>사람이 매번 흔들리는 나선 푸어링을, 편차 없이 같은 궤적으로 반복한다.</i>
</p>
