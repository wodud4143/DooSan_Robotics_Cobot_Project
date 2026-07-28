# OnRobot RG2 드라이버 구동 — 수정 내역과 실행 절차

`coffee_pipeline`의 파지 판정(`gripper.py`)이 동작하려면 `onrobot_rg_control`
노드가 특정 상태로 떠 있어야 한다. 이 문서는 **그 노드를 구동하기 위해
`cobot_rg2` 쪽에 실제로 가해진 수정**과, 그 수정이 이 ws의 어느 코드와
맞물리는지를 정리한 것이다.

> **작성 근거 / 저자 표기 (2026-07-28)**
> 아래 수정들은 **이 세션에서 내가 만든 것이 아니다.** 이 대화가 시작된 시점에
> 이미 워크스페이스에 적용돼 있었고(`git status`에 `m src/cobot_rg2`로 표시),
> [`GRIP_DETECTION.md`](GRIP_DETECTION.md) §2가 이를 "이미 끝난 선행 작업"으로
> 기록하고 있다. 이 문서는 그 내용을 기억이 아니라 **디스크의 실제 `git diff`를
> 읽어서** 검증·정리한 것이다. 검증에 쓴 명령:
> ```bash
> cd ~/cobot1_ws/src/cobot_rg2 && git status --short && git diff
> ```

---

## 0. 코드 위치 — 이 ws 밖의 별도 git 저장소다

```
~/cobot1_ws/src/cobot_rg2/          ← 독립 git 저장소 (상위 ws에 커밋 안 됨)
├── onrobot-ros2/onrobot_rg_control/   ← RG2 드라이버 (수정됨)
├── rg2/m0609_rg2_bringup/             ← bringup launch (remap 정의)
└── doosan-robot2/                     ← 두산 SDK (dsr_bringup2 등)
```

⚠️ **이 수정들은 커밋되지 않은 워킹트리 변경이다.** `cobot_rg2`를 다시 클론하거나
`git checkout`으로 되돌리면 전부 사라지고, 파지 판정이 조용히 죽는다
(`/onrobot/grip_detected`가 안 나와 `gripper.py`가 effort→position 폴백으로
내려가거나 "그리퍼 상태 토픽 없음"으로 판정 불가가 된다). 아래 §5에 복원 절차를 적어뒀다.

---

## 1. 실제 수정 내역 (`git diff` 4개 파일)

| 파일 | 성격 | 파지 판정에 필요? |
|---|---|---|
| `onrobot_rg_control/.../OnRobotRGControllerServer.py` | **핵심** — grip 비트 토픽 추가 | **예** |
| `doosan-robot2/dsr_example2/.../dance_m1013.py` | 모델명 `m1013`→`m0609` | 아니오 (예제) |
| `doosan-robot2/dsr_example2/.../single_robot_simple.py` | 모델명 `m1013`→`m0609` | 아니오 (예제) |
| `rg2/m0609_rg2_bringup/rviz/default.rviz` | rviz 창 레이아웃 저장분 | 아니오 (노이즈) |

### 1-1. `OnRobotRGControllerServer.py` — `/onrobot/grip_detected` 발행 추가

```diff
 from std_srvs.srv import Trigger
+from std_msgs.msg import Bool

@@ class OnRobotRGNode(Node):
+        self.grip_pub = self.create_publisher(Bool, '/onrobot/grip_detected', 3)
         self.joint_states_pub = self.create_publisher(JointState, '/joint_states', 3, ...)

@@ (joint_states 발행 직후)
         self.joint_states_pub.publish(msg)
+        # grip은 별도 레지스터가 아니라 gSTA 상태워드(register 268)의 bit1.
+        # status['grip'](register 269)은 grip이 아니라 항상 non-zero → 오검출.
+        # status['busy']에 gSTA 전체워드가 담겨있음(_baseOnRobotRG.py: gsta=status[10]).
+        gsta = int(self.status['busy'])
+        grip = bool((gsta >> 1) & 1)   # bit0=busy, bit1=grip, bit2~=safety
+        self.grip_pub.publish(Bool(data=grip))
```

**왜 `status['grip']`을 안 쓰나 — 코드로 확인된 근거**
`comModbusTcp.py:getStatus()`가 레지스터 258부터 18개를 한 번에 읽어 이름을 붙인다:

```python
response = self.client.read_holding_registers(address=258, count=18, slave=self.changer_addr).registers
...
'busy' : response[10],   # 258 + 10 = 268 → gSTA 상태워드 전체
'grip' : response[11],   # 258 + 11 = 269 → grip 플래그가 아님
```

즉 이름과 실제 내용이 어긋나 있다. `'busy'`라는 이름이 붙은 값이 사실 **gSTA
워드 전체**이고, 진짜 grip 여부는 그 워드의 **bit1**이다. `'grip'`(269)은 항상
non-zero라 `bool()`이 언제나 `True`가 된다 — 그래서 비트를 직접 뽑는다.

---

## 2. 수정은 아니지만 **반드시 알아야 하는 것** — 토픽 remap

`bringup.launch.py`(수정 아님, 저장소에 원래 커밋된 내용)가 드라이버를 띄우면서
토픽을 갈아끼운다:

```python
onrobot_driver = Node(
    package='onrobot_rg_control',
    executable='OnRobotRGControllerServer',
    parameters=[{'/onrobot/ip': '192.168.1.1', '/onrobot/port': 502,
                 '/onrobot/gripper': 'rg2', '/onrobot/changer_addr': 65, ...}],
    remappings=[('/joint_states', '/onrobot_joint_states')],   # ← 이것
    condition=IfCondition(is_real),
)
```

이게 왜 중요한가:

| 토픽 | 드라이버가 발행하는 이름 | 실제로 보이는 이름 | `gripper.py`가 구독하는 이름 |
|---|---|---|---|
| 관절 상태 | `/joint_states` | **`/onrobot_joint_states`** (remap됨) | `/onrobot_joint_states` ✓ |
| grip 비트 | `/onrobot/grip_detected` | 그대로 (절대 이름이라 remap 영향 없음) | `/onrobot/grip_detected` ✓ |

➡️ **드라이버를 `ros2 run`으로 단독 실행하면 remap이 없어서 관절 상태가
`/joint_states`로 나간다.** 그러면 `gripper.py`의 2·3순위 폴백(effort/position)이
영영 값을 못 받는다. grip 비트(1순위)는 절대 이름이라 살아있으므로 겉보기엔
동작하는 것처럼 보이지만, grip 비트를 못 받는 상황에서 폴백이 없어 판정 불가가 된다.
**반드시 bringup launch로 띄울 것.**

---

## 3. 환경 요구사항 — pymodbus 버전

드라이버가 `client.read_holding_registers(..., slave=...)` 형태로 **`slave=` 키워드**를
쓴다(`comModbusTcp.py:73, 88, 97`). pymodbus 3.14부터 이 인자가 `device_id=`로
바뀌었으므로 **3.6.9가 필요**하다.

```bash
pip3 install 'pymodbus==3.6.9'
python3 -c "import pymodbus; print(pymodbus.__version__)"   # 3.6.9 확인
```

현재 이 PC는 **3.6.9로 확인됨** (2026-07-28 실측).

### ⚠️ 문서·메타데이터가 서로 어긋나 있다 (미해결)

| 위치 | 적혀 있는 값 | 상태 |
|---|---|---|
| 실제 설치본 | `pymodbus 3.6.9` | ✅ 동작 |
| `src/cobot_rg2/README.md` | `pip3 install pymodbus==3.3.2` | ❌ 다른 버전 |
| `onrobot_rg_control/setup.py` | `install_requires=[..., 'pymodbustcp']` | ❌ **다른 패키지** (`pymodbus`가 아니라 `pymodbustcp`), 버전 핀 없음 |

새 PC에서 세팅하면 위 두 문서를 따라가다 틀린 버전이 깔린다. `GRIP_DETECTION.md`
§7의 "pymodbus 3.6.9 버전 핀을 패키지 메타에 고정" TODO가 아직 안 된 상태다.

---

## 4. 실행 · 검증 절차

```bash
# 0) 빌드 (드라이버를 고쳤으면 반드시 재빌드)
cd ~/cobot1_ws
colcon build --packages-select onrobot_rg_control
source install/setup.bash

# 1) 로봇 + 그리퍼 함께 기동 (remap이 여기 들어있다 — §2 참고)
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 model:=m0609

# 2) 검증 — 물체 유무에 따라 true/false가 갈리는지
ros2 topic echo /onrobot/grip_detected          # 빈손 닫기 false / 물체 파지 true
ros2 topic echo /onrobot_joint_states           # position·effort 확인 (remap된 이름!)
ros2 service list | grep onrobot                # /onrobot/sendCommand 존재 확인
```

`gripper.py`가 쓰는 인터페이스 3종이 전부 보이면 준비 완료다:

| 인터페이스 | 타입 | 쓰는 곳 |
|---|---|---|
| `/onrobot/grip_detected` | `std_msgs/Bool` | 파지 판정 **1순위** |
| `/onrobot_joint_states` | `sensor_msgs/JointState` | 판정 2순위(effort)·3순위(position) |
| `/onrobot/sendCommand` | `onrobot_rg_msgs/SetCommand` | `gripper_channel:=service`일 때 개폐 명령 |

> 기본 개폐 경로는 서비스가 아니라 **컨트롤박스 DO 1/2 접점**이다
> (`gripper_channel:=digital_output`이 기본). 서비스는 `probe_grip` 단독 실행처럼
> 채널을 바꿔 쓸 때만 필요하다 — 자세한 건 [`GRIP_DETECTION.md`](GRIP_DETECTION.md) §1.

---

## 5. 새로 클론했을 때 복원하는 법

`cobot_rg2`를 다시 받으면 §1-1 수정이 사라진다. 복원 절차:

1. `onrobot_rg_control/onrobot_rg_control/OnRobotRGControllerServer.py` 열기
2. `from std_msgs.msg import Bool` 추가
3. `__init__`에 퍼블리셔 추가:
   `self.grip_pub = self.create_publisher(Bool, '/onrobot/grip_detected', 3)`
4. `self.joint_states_pub.publish(msg)` 바로 뒤에 §1-1의 3줄 추가
5. `pip3 install 'pymodbus==3.6.9'`
6. `colcon build --packages-select onrobot_rg_control && source install/setup.bash`
7. §4의 검증 명령으로 확인

---

## 6. 남은 문제 (미해결)

- [ ] **`OnRobotRGInput` 토픽을 아무도 발행하지 않는다.**
      `system_monitor.py`의 그리퍼 패널(`gripper_connected` / `gripper_width_mm` /
      `gripper_busy` / `gripper_grip_detected`)이 이 토픽을 구독하는데,
      현재 드라이버는 `JointState` + `Bool`만 발행한다. `_baseOnRobotRG.py`가
      `OnRobotRGInput` 메시지를 만들긴 하지만 그 경로는 현재 서버가 쓰지 않고,
      `_OnRobotRGStatusListener.py`(밑줄 = entry_points 미등록)만 구독한다.
      ➡️ **대시보드/웹UI의 RG2 패널은 항상 "미연결"로 보인다.** 공정 자체(파지 판정)는
      `/onrobot/grip_detected`를 직접 쓰므로 영향 없다.
      고치려면 드라이버에 `OnRobotRGInput` 발행을 추가하거나, `system_monitor`가
      `/onrobot/grip_detected` + `/onrobot_joint_states`를 대신 구독하게 바꾼다.
- [ ] pymodbus 3.6.9 핀을 `package.xml`/`setup.py`에 고정 (§3의 표 참고)
- [ ] `cobot_rg2`의 수정사항을 커밋하거나 패치 파일로 보관 (지금은 워킹트리에만 존재)
- [ ] `bringup.launch.py:156`의 주석 `OnRobotRGInput.ggwd → /gripper_joint_states`는
      낡았다 — 실제 `gripper_joint_state_publisher.py`는 `onrobot_joint_states`
      (JointState)를 구독한다. 동작엔 문제없고 주석만 틀림.
