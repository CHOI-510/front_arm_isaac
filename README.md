# front_arm_isaac — MoveIt 2를 Isaac Sim에 연결하는 브릿지

로봇팔을 처음 맡으신 분을 위한 안내서입니다. Gazebo, MoveIt, MuJoCo, ros2_control을 써 보신 적이 없어도 따라올 수 있게 썼습니다.
이 저장소로 하려는 일은 **"MoveIt으로 계획한 팔 동작을 Isaac Sim 안의 로봇팔이 따라 움직이게 하기"** 이고, 가능하면 그 뒤에 **강화학습**까지 도전하는 것입니다.

표기 규칙: **확인됨**은 제가 실제로 실행해서 결과를 본 것, **미확인**은 실행해 보지 않은 것입니다.
Isaac Sim이 있어야 알 수 있는 것은 모두 **GPU_VALIDATION_PENDING**(GPU PC에서 확인 대기)이며 이번에는 한 번도 Isaac을 실행하지 못했습니다.

---

## 1. 이게 뭔가요

MoveIt이 계산한 "팔 관절을 이렇게 움직여라"는 궤적을, Isaac Sim의 팔이 이해하는 ROS 메시지(`/robot1/joint_command`)로 바꿔 주고, Isaac이 돌려주는 실제 관절 각도(`/robot1/joint_states`)를 다시 MoveIt 쪽으로 전달하는 **ros2_control 하드웨어 플러그인(브릿지)** 과 그 시험·문서 모음입니다.
Isaac이 멈추거나 피드백이 끊기면 팔 명령을 즉시 멈추는 안전장치가 들어 있습니다.

| 구분 | 상태 |
|---|---|
| 확인됨 (CPU PC, Isaac 없이) | 빌드, 단위시험 7개, **가짜 Isaac(Fake Isaac) 10개 시나리오 전부 통과**(MoveIt 계획·실행 포함), 후보 USD ↔ URDF 정적 대조 전부 일치, 기존 Gazebo+MoveIt 파지 회귀 통과 |
| 미확인 `GPU_VALIDATION_PENDING` | Isaac에서 팔이 실제로 움직이는지, Isaac의 `/clock`·`joint_states`·`joint_command` 실제 동작, drive(구동기) 추종 성능, 그래프 연결, 외부 재질 로딩, Isaac 쪽 강화학습 |

"가짜 Isaac"은 이 저장소의 시험 코드가 Isaac처럼 `/robot1/joint_states`를 내보내고 `/robot1/joint_command`를 받는 흉내를 내는 것입니다. 명령을 즉시 따르는 이상적인 팔이라서 실제 Isaac의 물리 응답은 반영하지 않습니다.

## 2. 전체 그림

```
MoveIt (move_group, 경로 계획)
   │  FollowJointTrajectory 액션 (control_msgs)  "이 시간표대로 관절을 움직여라"
   ▼
JointTrajectoryController (arm_controller, 100 Hz로 시간표를 한 칸씩 풀어서 목표 관절각을 계산)
   │  position 명령 (ros2_control 내부 연결)
   ▼
브릿지 = front_arm_isaac/JointTopicSystem (이 저장소의 C++ 플러그인; 안전 검사)
   │  /robot1/joint_command  (sensor_msgs/JointState, 단위 rad)
   ▼
Isaac Sim (robot1 articulation = 관절로 이어진 로봇 한 대)
   │  /robot1/joint_states   (sensor_msgs/JointState, 단위 rad)
   ▼
브릿지가 신선도·이름·값 검사 ──▶ JointTrajectoryController와 MoveIt에 현재 관절각으로 전달 (피드백)
```

피드백이 0.5초 넘게 없거나 같은 시각 값만 반복되면 브릿지가 ERROR가 되어 명령 발행을 멈추고, 진행 중이던 목표는 ABORTED(중단)가 됩니다.

## 3. 용어 사전

| 용어 | 뜻 |
|---|---|
| ROS 2 | 로봇 프로그램끼리 메시지(토픽)·요청(서비스)·장기 작업(액션)으로 대화하게 해 주는 미들웨어입니다. 이 저장소는 ROS 2 Jazzy(Ubuntu 24.04)용입니다. |
| 토픽 / 액션 | 토픽은 계속 흘려보내는 메시지(예: 관절각), 액션은 "목표 → 진행 상황 → 결과"가 있는 작업 요청입니다. |
| Gazebo | ROS와 잘 붙는 무료 물리 시뮬레이터입니다. 이 프로젝트에서는 MoveIt 파지를 먼저 검증하는 데 썼습니다. |
| Isaac Sim | NVIDIA의 물리·렌더링 시뮬레이터입니다. NVIDIA GPU가 필요합니다. 팀의 최종 장면(`robot1`)이 여기 있습니다. |
| MoveIt 2 | 로봇팔의 "경로 계획" 소프트웨어입니다. 목표 자세를 주면 충돌을 피하는 관절 궤적을 계산합니다. 직접 모터를 움직이지는 않습니다. |
| ros2_control | 로봇 하드웨어(또는 시뮬레이터)와 컨트롤러 사이를 표준 규격으로 잇는 틀입니다. 하드웨어 쪽은 "플러그인", 컨트롤러 쪽은 "컨트롤러"로 나뉩니다. 이 저장소의 브릿지가 그 하드웨어 플러그인입니다. |
| JointTrajectoryController (JTC) | 궤적(시간별 관절각 목록)을 받아 제시간에 따라가도록 목표 관절각을 매 주기 만들어 주는 컨트롤러입니다. 허용 오차를 넘으면 실패 처리합니다. |
| FollowJointTrajectory | JTC가 제공하는 액션 이름입니다. MoveIt이 이 액션으로 궤적을 보냅니다. 결과로 성공/중단/취소가 돌아옵니다. |
| URDF | 로봇의 링크·관절·한계·형상을 적은 XML 파일입니다. MoveIt과 Gazebo가 이 파일을 씁니다. |
| USD | Isaac Sim이 쓰는 장면 파일 형식입니다. 로봇, 물리, ROS 연결 그래프까지 한 파일에 들어갑니다. 같은 로봇이 URDF와 USD 두 곳에 따로 정의되어 있어서 서로 어긋나지 않는지 대조가 필요합니다. |
| MuJoCo | 가볍고 빠른 물리 엔진입니다. 강화학습처럼 같은 동작을 수천 번 반복할 때 씁니다. GPU가 필요 없습니다. |
| 강화학습(RL) | 시행착오로 "보상이 커지는 행동"을 배우는 방법입니다. 여기서는 예를 들어 "물체 위치 오차가 있을 때 그리퍼를 언제 닫을까"를 배우게 하는 용도입니다. |
| ROS_DOMAIN_ID | 같은 네트워크에서 ROS 프로그램 그룹을 가르는 번호(0~232)입니다. **번호가 같은 프로그램끼리만** 서로 보입니다. Isaac과 이 저장소의 터미널은 번호를 맞춰야 합니다. |
| DDS | ROS 2가 안에서 쓰는 통신 계층입니다. 서로 안 보일 때 원인이 되는 곳이 대부분 여기입니다. |
| `source` | 터미널에 ROS와 워크스페이스의 위치를 알려 주는 명령입니다. 터미널을 새로 열 때마다 해야 합니다. |

## 4. 다른 저장소와의 관계

세 저장소가 같은 워크스페이스의 `src/` 아래 나란히 놓입니다.

| 저장소 | 역할 |
|---|---|
| [CHOI-510/mobile_manipulator_set](https://github.com/CHOI-510/mobile_manipulator_set) | Ridgeback + UR10e + Robotiq 2F-140 + D455 로봇의 URDF, **Gazebo + MoveIt으로 파지(집어 올리기)를 만들고**, 그 궤적을 **MuJoCo로 재생**합니다. |
| `repair_project` (팀 저장소) | 팀의 Isaac 장면, Isaac 실행기(`isaacpjt/repair_shop/run_isaac.sh`), 기존 팔 제어 경로(`arm_cmd`). |
| **이 저장소 `front_arm_isaac`** | `mobile_manipulator_set`의 MoveIt 쪽을 Isaac Sim과 잇는 브릿지입니다. `mobile_manipulator_set`의 `model.py`를 불러다 쓰므로 그 패키지가 같은 워크스페이스에 있어야 합니다. |

참고: 이 브릿지 작업에서 `mobile_manipulator_set`과 `repair_project`의 파일은 수정하지 않았습니다.

**강화학습 체인은 어디까지 있나요** (두 저장소의 파일을 읽고 확인한 사실입니다)
- `mobile_manipulator_set`에는 Gymnasium(강화학습용 표준 환경 규격) 환경이 있습니다 (`mobile_manipulator_set/learning.py`). 기록된 파지 궤적을 MuJoCo(`replay.py`)로 재생하며 `Replay.reset(part_offset=...)`(부품 위치 오차 부여), `set_close_shift(seconds)`(닫는 시점을 ±150 ms 안에서 이동), `observation()`(관측 17개 값) 같은 메서드를 씁니다.
- 한 번의 행동(닫는 시점 보정 하나)으로 한 번 시도하고 끝나는 아주 작은 문제입니다. 보상은 성공 여부에서 보정량 벌점을 뺀 값입니다.
- 지금 있는 것은 **학습된 정책이 아니라** "보정 안 함"과 "간단한 규칙(휴리스틱) 보정"의 비교입니다. 기록된 결과는 시드 100~111, ±40 mm 오차에서 **둘 다 6/12 성공**이라 개선이 없었다고 해당 저장소 문서가 적고 있습니다. 학습 알고리즘(PPO 등)으로 훈련한 결과는 찾지 못했습니다.
- `repair_project/docs/ROADMAP.md`는 강화학습 파지 보정을 아직 시작하지 않은 확장 항목(○)으로 적고, 계획은 "MuJoCo/Gymnasium에서 오프라인 학습 후 결과 정책을 Isaac 파지 타이밍에 적용"입니다.
- **Isaac 안에서** 강화학습을 하는 코드(예: Isaac Lab 환경)는 두 저장소에서 찾지 못했습니다. 이 저장소의 브릿지는 MoveIt 궤적을 전달하는 것까지만 하며 강화학습 환경(리셋, 관측, 보상)은 만들어져 있지 않습니다. Isaac에서 하려면 그 부분을 따로 만들어야 하고, ROS 브릿지를 거치는 방식이 학습에 필요한 속도를 내는지는 **미확인**입니다.

## 5. 폴더 구조

| 경로 | 역할 |
|---|---|
| `src/isaac_system.cpp` | 브릿지 본체. 피드백 수신, 명령 발행, 안전 검사 |
| `src/feedback.hpp` | 이름 매핑·신선도·정지 stamp·한계 검사 함수 (ROS 없이 시험 가능) |
| `plugins.xml`, `CMakeLists.txt`, `package.xml` | 플러그인 등록과 빌드 설정 |
| `launch/robot1.launch.py` | robot_state_publisher + ros2_control_node + MoveIt `move_group` 실행 |
| `config/controllers.yaml` | JTC 설정 (100 Hz, 허용 오차) |
| `usd/environment_setting_robot1_nav_05_front_arm.usd` | 전방 장착 후보 Isaac 장면 (7절) |
| `tools/cpu_env.sh` | CPU 시험용 깨끗한 DDS 환경 설정 (`source`해서 사용) |
| `tools/activate.sh` | 하드웨어 → 컨트롤러 순서로 활성화하고 실제 상태까지 확인 |
| `tools/usd_urdf_check.py` | USD와 URDF 정적 대조 (합격/불합격 출력) |
| `tools/audit_usd.py` | USD와 URDF 대조 원자료를 JSON으로 출력 (`usd_urdf_check.py`와 별개) |
| `tools/isaac_scene.py` | Isaac 안에서 쓰려고 작성한 장면 스크립트. **Isaac 필요, 미확인** |
| `test/test_feedback.cpp` | 단위시험 7개 (`colcon test`) |
| `test/fake_isaac_scenarios.py` | 가짜 Isaac 통합 시나리오 10개 |
| `test/fake_smoke_orig.py` | 이전 세션의 원본 간단 시험 (보존용) |
| `docs/GPU_CHECKLIST.md` | GPU PC에서 순서대로 확인할 체크리스트 |
| `HANDOFF.md` | 작업 결과, 시험표, 미확정 값, 위험 요약 |

## 6. 시작하기

### 먼저: 워크스페이스 준비

"워크스페이스"는 ROS 패키지를 모아 두고 한꺼번에 빌드하는 폴더입니다. 아래는 `~/rokey_moveit_ws`를 예로 든 것이며 다른 이름이어도 됩니다.
제가 이 안내대로 확인한 소스 버전은 다음과 같습니다. 다른 버전은 **미확인**입니다.

| 패키지 | 확인한 버전 |
|---|---|
| `mobile_manipulator_set` | 브랜치 `feat-front-arm-mount`, 커밋 `d742f51` |
| `repair_project` | PR #29 커밋 `fccb66f` |
| `front_arm_isaac` | 이 저장소 |

```bash
export WS=$HOME/rokey_moveit_ws          # 이후 모든 명령에서 이 변수를 씁니다
mkdir -p $WS/src
# 세 저장소를 $WS/src/ 아래에 놓습니다. 폴더 이름은 mobile_manipulator_set, repair_project, front_arm_isaac 로 맞추세요.
```

`mobile_manipulator_set`와 `repair_project`를 받는 방법과 필요한 apt 패키지는 `mobile_manipulator_set/README.md`의 「공통 실행 방법」을 따르세요(접근 권한이 필요할 수 있습니다). 위 apt 목록 중 MoveIt, ros2_controllers가 이 저장소에도 필요합니다.

### A. CPU만으로 확인하기 (Isaac·GPU 불필요, 약 3분 + 최초 빌드)

**일반 터미널**에서 실행하세요. 네트워크 접근이 막힌 샌드박스(일부 AI 도구 실행 환경, 제한된 컨테이너)에서는 DDS가 통째로 실패합니다(9절).

**1) 빌드** — 순서가 중요합니다. 먼저 ROS를 `source`하고, 빌드한 뒤, 워크스페이스를 `source`합니다.

```bash
cd $WS
source /opt/ros/jazzy/setup.bash
colcon build --parallel-workers 2        # 전체 빌드. 이 명령으로 확인했습니다 (14개 패키지 성공)
source install/local_setup.bash
```

**2) 단위시험** — 7개가 통과해야 합니다.

```bash
colcon test --packages-select front_arm_isaac
colcon test-result --verbose
```

**3) 가짜 Isaac 시나리오 10개**

```bash
export WS=$HOME/rokey_moveit_ws          # 새 터미널이면 다시 설정
source $WS/src/front_arm_isaac/tools/cpu_env.sh 182
python3 $WS/src/front_arm_isaac/test/fake_isaac_scenarios.py /tmp/fake_isaac
```

`cpu_env.sh`가 하는 일: ROS와 워크스페이스를 `source`하고, 팀 DDS 설정 파일 관련 환경변수를 지우고, 같은 PC 안에서만 통신하도록(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) 한 뒤 `ROS_DOMAIN_ID`를 인자(여기서는 182)로 정합니다. 시나리오 실행기는 시나리오마다 자기 번호(기본 100번부터)를 따로 써서 서로 영향이 없게 합니다.

기대 결과 (약 150초, 확인됨):

```
PASS  success_mapping
PASS  reject_invalid
PASS  cancel_hold
PASS  feedback_loss
PASS  feedback_frozen_stamp
PASS  inactive_without_feedback
PASS  other_publisher
PASS  arm_cmd_conflict
PASS  success_sim_time
PASS  moveit_execute
```

결과 상세는 `/tmp/fake_isaac/summary.json`, 시나리오별 로그는 `/tmp/fake_isaac/<이름>/launch.log`에 있습니다. 하나만 돌리려면 이름을 뒤에 붙입니다: `... /tmp/fake_isaac success_mapping`.

| 시나리오 | 무엇을 확인하나 |
|---|---|
| success_mapping | 관절 이름·순서가 뒤섞여도 올바르게 매핑, 단위 rad, 성공 |
| reject_invalid | 모르는 관절명 거부, 도(degree)를 rad로 잘못 넣은 값은 한계 검사로 중단 |
| cancel_hold | 이동 중 취소하면 그 자리에서 멈춤 |
| feedback_loss | 피드백이 끊기면 약 0.5초 뒤 중단, 이후 명령 없음, 자동 재개 없음 |
| feedback_frozen_stamp | 같은 시각 값이 반복되어도 끊긴 것으로 처리 |
| inactive_without_feedback | 피드백이 없으면 활성화 거부 |
| other_publisher | `/robot1/joint_command`에 다른 발행자가 있으면 활성화 거부 |
| arm_cmd_conflict | 기존 `arm_cmd` 경로 메시지가 오면 정지 |
| success_sim_time | 시뮬레이션 시계(`/clock`) 모드에서도 성공 |
| moveit_execute | MoveIt이 실제로 계획하고 실행해서 목표에 도달 |

**4) USD와 URDF 정적 대조** (Isaac 불필요, OpenUSD 파이썬 패키지만 필요) — `ALL PASSED`가 나와야 합니다(확인됨).

```bash
python3 -m venv ~/.venvs/openusd
~/.venvs/openusd/bin/pip install usd-core
~/.venvs/openusd/bin/python $WS/src/front_arm_isaac/tools/usd_urdf_check.py \
  $WS/src/front_arm_isaac/usd/environment_setting_robot1_nav_05_front_arm.usd \
  $WS/src/mobile_manipulator_set/assets/ridgeback_ur10e_2f140.urdf
```


### B. GPU PC에서 Isaac과 연결하기 `GPU_VALIDATION_PENDING`

아래는 **아직 한 번도 실행하지 않은 절차**입니다. 확인할 항목과 합격 기준은 [docs/GPU_CHECKLIST.md](docs/GPU_CHECKLIST.md)에 있고, 실행 순서는 이렇습니다.

1. **팔을 제어하는 다른 경로를 끕니다.** 기존 `repair_control` → `pick_place_server` → `/robot1/arm_cmd` → Isaac `ArmTask` 경로와 이 브릿지는 **같은 팔 관절에 서로 다른 명령을 보냅니다.** 둘이 동시에 켜지면 팔이 두 명령 사이에서 떨리거나 튑니다. 그래서 시험 중에는 관제와 ArmTask의 팔 제어를 꺼서 한 번에 한 경로만 팔을 움직이게 합니다. 브릿지는 `/robot1/joint_command`에 다른 발행자가 있으면 활성화를 거부하고, `/robot1/arm_cmd` 메시지를 받으면 정지합니다(Fake 기준 확인됨).
2. **Isaac을 Play 상태로 띄웁니다.** 팀 실행기를 씁니다. 시스템 ROS를 `source`하지 않은 터미널에서 실행합니다 (Isaac 내장 ROS 브릿지와 충돌하지 않게).
   ```bash
   export ISAAC_DIR="$HOME/isaacsim"      # 설치 위치에 맞게
   export ROS_DOMAIN_ID=168               # 아래 3번 터미널과 같은 번호
   bash $WS/src/repair_project/isaacpjt/repair_shop/run_isaac.sh --headless --robots robot1
   ```
   후보 USD로 여는 방법은 7절을 참고하세요.
3. **ROS 터미널**에서 Isaac과 **같은** `ROS_DOMAIN_ID`를 맞추고 신호가 나오는지 봅니다.
   ```bash
   source /opt/ros/jazzy/setup.bash
   source $WS/install/local_setup.bash
   export ROS_DOMAIN_ID=168
   ros2 topic echo /robot1/joint_states --once     # 관절 이름 7개 이상, 위치는 rad
   ros2 topic echo /clock --once                   # 나오면 use_sim_time:=true 가능
   ```
4. **브릿지를 켭니다.** 처음에는 MoveIt 없이 JTC만 띄웁니다.
   ```bash
   ros2 launch front_arm_isaac robot1.launch.py moveit:=false
   ```
   다른 터미널(같은 환경)에서:
   ```bash
   bash $WS/src/front_arm_isaac/tools/activate.sh
   ```
   `IsaacRobot1`과 `arm_controller`가 active가 되어야 합니다. 아니면 `NOT active` 안내가 나옵니다.
5. 체크리스트 4~6단계(1축 소폭 → 1축 궤적 액션 → 6축 MoveIt) 순서로 진행합니다. `ros2 launch front_arm_isaac robot1.launch.py`(MoveIt 포함)를 쓰는 것은 6단계부터입니다. `/clock`이 확인되기 전에는 `use_sim_time`을 켜지 마세요(기본값이 꺼짐입니다).

## 7. 사용한 USD

`usd/environment_setting_robot1_nav_05_front_arm.usd` (19.9 MB, SHA-256 `1195b72407be9ff27de080528f71cf4ad199b2e41d28692a1e1d854086408b69`)는 팀의 Isaac 장면 `environment_setting_robot1_nav_05.usd`를 바탕으로 **UR10e 팔의 장착 위치를 차체 앞쪽(+x)으로 0.25 m 옮기고, 허공에 떠 있던 D455 카메라를 손목에 붙인** 후보 장면입니다. 팀 PR #29의 도구가 만든 것이며 `mobile_manipulator_set`의 URDF(`mid_mount_joint` = `0.25 0 0.06`)와 같은 값입니다.

**팀 저장소의 `assets/`에 복사해서 쓰는 이유.** 팀의 Isaac 설정 파일(`repair_project/isaacpjt/repair_shop/sim_config.yaml`)은 장면을 `env_usd: assets/environment_setting_robot1_nav_05.usd`처럼 **그 설정 파일 위치 기준 상대경로**로 부르고, 다른 자원(`../../repair_equipment/...`)도 상대경로입니다. 그래서 같은 폴더 구조 안에 장면이 있으면 설정을 안 고쳐도 되고, 폴더 구조 밖에서 열려면 설정의 경로를 직접 바꿔야 합니다. 두 USD 파일 자체에는 다른 USD 파일을 불러오는 참조가 없음을 확인했습니다(레이어 1개, 외부 USD 0개; 외부 의존성은 재질 파일뿐, 8절).

팀 저장소의 원본을 건드리지 않으려면 **임시 복사본**에서 여는 방법을 권합니다 (이전 작업 문서의 절차이며 Isaac 실행은 **미확인**):

```bash
cd $WS
scratch=$(mktemp -d)
cp -a src/repair_project/isaacpjt src/repair_project/repair_equipment src/repair_project/fastdds_whitelist.xml "$scratch/"
cp src/front_arm_isaac/usd/environment_setting_robot1_nav_05_front_arm.usd "$scratch/isaacpjt/repair_shop/assets/"
config="$scratch/isaacpjt/repair_shop/sim_config.yaml"
sed -i -E \
  -e 's|^env_usd:.*|env_usd: assets/environment_setting_robot1_nav_05_front_arm.usd|' \
  -e 's/^spawn_from_config:.*/spawn_from_config: false/' "$config"
export ISAAC_DIR="$HOME/isaacsim" ROS_DOMAIN_ID=168
bash "$scratch/isaacpjt/repair_shop/run_isaac.sh" --headless --robots robot1
```

(`spawn_from_config: false`는 "장면에 이미 있는 로봇을 그대로 쓰고 복제하지 않는다"는 뜻입니다.)

**재생성 도구:** `repair_project/isaacpjt/repair_shop/tools/make_robot_layout_usd.py` (`--arm-forward 0.25`, `--check-only` 옵션). 이 도구는 USD만 바꾸므로 URDF의 `mid_mount_joint`도 같은 값이어야 합니다. 이 도구를 이번에 실행해 보지는 않았습니다.

**URDF와의 대조 결과** (`tools/usd_urdf_check.py`, 확인됨)
- 일치: 팔 6축과 그리퍼 관절의 부모/자식, 회전 축 방향(부호 포함), 한계(USD는 도, URDF는 rad로 환산), 관절 원점, `mid_mount` 0.25 m, TCP `gripper_center`, D455 광학 프레임, 광학 프레임과 깊이 카메라의 위치·방향.
- 어긋남 / 차이:
  - 팀 **원본** USD는 `mid_mount`가 0이고 카메라 위치가 달라 3건 불합격입니다. 후보 USD는 이를 고친 것입니다.
  - URDF의 D455 하우징은 크기만 맞춘 **대체 상자**이고 실제 형상은 USD에만 있습니다.
  - USD에는 구동기(drive) 값(팔 stiffness 625, damping 0, 방식 `acceleration` 등)이 저장되어 있지만 URDF에는 없습니다. 이 값은 기록만 했고 판정·수정하지 않았습니다.
  - 정적 대조는 파일에 저장된 값만 봅니다. Isaac이 실행 중 그 값을 그대로 쓰는지는 **GPU_VALIDATION_PENDING**.

## 8. 알려진 한계와 미확정 값

- **그리퍼는 이 브릿지의 범위 밖입니다.** MoveIt의 컨트롤러에는 팔 6축(`arm_controller`)만 연결되어 있고 `gripper_finger_joint`는 없습니다. 그리퍼 열고 닫기는 기존 `arm_cmd` 경로나 별도 구현이 필요합니다.
- **`/clock` 미확인.** 팀 코드 주석으로는 `robot1` 그래프가 `/clock`을 발행하는 것으로 보이지만 확인하지 못했습니다. 그래서 `use_sim_time` 기본값을 `false`로 두었습니다. `true`인데 `/clock`이 없으면 컨트롤러가 시간이 흐르지 않아 멈춥니다.
- **drive gain 미설정.** USD에 저장된 값을 그대로 두었고 제가 바꾸지 않았습니다. JTC 허용 오차(`trajectory 0.10 rad`, `goal 0.01 rad`, `goal_time 1.0 s`)와 피드백 제한시간 500 ms도 이전에 정한 값이며 Isaac 응답에 맞는지는 **미확인**입니다. 팀의 `grasp_standalone.py`는 세션 한정으로 팔 gain을 바꾸는 기본값을 가지고 있어 어느 쪽을 쓸지 팀 결정이 필요합니다.
- **외부 재질 의존성.** 두 USD 모두 `OmniPBR.mdl`, `OmniGlass.mdl`(Isaac 기본 재질)과 Isaac 5.1 재질 3개(`Aluminum_Anodized`, `Aluminum_Cast`, `Plastic_ABS`, 주소는 `omniverse-content-production.s3-us-west-2.amazonaws.com`)를 해석하지 못했습니다. 인터넷이 없는 GPU PC에서는 재질이 빠져 보일 수 있습니다. 물리·관절에는 영향이 없을 것으로 보이나 **미확인**.
- **`hardware_spawner`는 활성화에 실패해도 종료 코드 0을 돌려줍니다.** 그래서 성공했다고 착각하기 쉽습니다. `tools/activate.sh`는 실제 상태를 한 번 더 확인합니다. 직접 `ros2 run controller_manager hardware_spawner`를 쓸 때는 `ros2 control list_hardware_components`로 `active`인지 보세요.
- **JTC는 중복된 관절 이름이 든 목표를 수락합니다.** (예: 같은 관절을 두 번 적은 목표) MoveIt은 그런 목표를 보내지 않습니다. 브릿지의 URDF 한계 검사가 마지막 방어선입니다.
- **정지 후 자동 재개가 없습니다.** 피드백이 끊겨 정지한 뒤 피드백이 돌아와도 `activate.sh`를 다시 실행해야 합니다. 의도한 동작입니다.
- **`arm_cmd` 감시는 메시지를 받을 때 반응합니다.** 이미 ArmTask가 팔을 움직이는 중에 켜는 것은 막지 못하므로 6절 B-1처럼 먼저 꺼 주세요.
- **시작 homing.** 팀 `run_sim.py`는 시작할 때 팔을 기준 자세로 돌리는 동작을 합니다. 끝나기 전에 브릿지를 활성화하면 어긋날 수 있습니다. **미확인**.
- 그 밖의 미확정 값(관절 명령 수신 방식, `joint_states` 시각 기준 등)은 `HANDOFF.md`의 표에 있습니다.

## 9. 막혔을 때

| 증상 | 확인할 것 |
|---|---|
| `Package 'front_arm_isaac' not found` | 터미널에서 `source $WS/install/local_setup.bash`를 했는지, 새 터미널마다 해야 합니다. 빌드 전에 `source /opt/ros/jazzy/setup.bash`가 먼저입니다. |
| `colcon build`가 `Duplicate package names not supported` | 같은 이름의 `package.xml`이 두 군데 있습니다. 복사본 폴더를 워크스페이스 안에 두지 말거나, 그 폴더에 빈 `COLCON_IGNORE` 파일을 만드세요. (확인됨) |
| `getifaddrs: Operation not permitted` 또는 DDS 소켓 생성 실패 | 네트워크가 막힌 샌드박스/제한된 컨테이너에서 실행 중입니다. 일반 터미널에서 실행하세요. (확인됨: 이 증상의 원인이었습니다) |
| 시나리오가 `Timeout: hardware subscription` 또는 활성화 실패(`No fresh robot1 feedback`) | 피드백이 안 들어옵니다. 가짜 Isaac 시험이면 시나리오를 하나씩 별도 도메인으로 돌리고 있는지(제공된 실행기는 그렇게 합니다), 실제 Isaac이면 **Play 상태인지**, 그리고 두 터미널의 `ROS_DOMAIN_ID`가 같은지 확인하세요. |
| 같은 도메인에서 시험을 연달아 돌렸더니 두 번째부터 실패 | 이전 실행의 흔적이 남아 서로를 오해합니다. 도메인 번호를 바꾸거나 제공된 실행기를 쓰세요. (확인됨) |
| `activate.sh`가 `NOT active` | `ros2_control_node` 터미널 로그를 보세요. "No fresh robot1 feedback"이면 Isaac이 Play가 아니거나 도메인이 다릅니다. "Another publisher on /robot1/joint_command"이면 팔을 제어하는 다른 프로그램을 끄세요. |
| `Failed to activate controller : arm_controller` | 하드웨어가 active가 아닌 채 컨트롤러를 켠 경우입니다. 먼저 하드웨어 활성화부터 해결하세요. |
| `Could not enable FIFO RT scheduling policy` 경고 | 실시간 우선순위 권한이 없다는 안내입니다. 시험은 이 경고가 있어도 통과했습니다. 무시해도 됩니다. |
| `ModuleNotFoundError: No module named 'pxr'` | OpenUSD 패키지가 없습니다. 6절 A-4의 `pip install usd-core`를 하세요. |
| 목표를 보냈는데 곧바로 ABORTED | 피드백 끊김(0.5초), 다른 발행자 감지, URDF 한계 밖 값(도를 rad로 넣은 경우 등) 중 하나입니다. `ros2_control_node` 로그에 이유가 한 줄 찍힙니다. |
| 다른 PC의 Isaac과 안 보임 | 팀 DDS 설정(`repair_project/fastdds_whitelist.xml`)은 `127.0.0.1`과 `10.10.0.1~5`만 허용합니다. 서로 그 대역에 있는지, `RMW_IMPLEMENTATION`과 DDS 설정이 같은지 확인하세요. 실제 Isaac과의 통신은 **GPU_VALIDATION_PENDING**. |
| Gazebo 시험이 끝났는데 `gz sim`이 남아 있음 | 이전 기록과 같은 현상입니다(확인됨). 남은 프로세스를 직접 종료하세요. |

## 10. 다음 단계 로드맵

1. **1단계 — Isaac에서 팔이 움직이는가** `GPU_VALIDATION_PENDING`
   후보 USD를 열고, `joint_states`가 나오는지 확인한 뒤, 팔 관절 하나를 0.02 rad만 직접 움직여 봅니다. 이름 매핑, 부호, 최종 오차 0.01 rad 이내를 봅니다. 이후 같은 관절을 FollowJointTrajectory 액션으로 움직이고 취소·Isaac Pause 때의 중단도 확인합니다. (체크리스트 1~5단계)
2. **2단계 — MoveIt로 계획해서 실행** `GPU_VALIDATION_PENDING`
   `ros2 launch front_arm_isaac robot1.launch.py`로 MoveIt까지 켜고, 홈 자세에서 ±0.05 rad 같은 작은 목표부터 계획·실행합니다. 그 뒤 충돌 장면과 TCP 높이를 눈으로 확인합니다. 그리퍼 제어 방법을 정하는 것도 이 단계의 숙제입니다. (체크리스트 6단계)
3. **3단계(선택) — 강화학습**
   먼저 CPU에서 `mobile_manipulator_set`의 Gymnasium 환경(`requirements-learning.txt`, `python -m mobile_manipulator_set.learning ...`)을 돌려 보며 관측·행동·보상 구조를 익힙니다. 그다음 학습된 정책을 Isaac의 파지 타이밍에 적용할지(로드맵의 계획), Isaac 안에서 직접 학습 환경을 만들지를 정합니다. 후자는 이 저장소에 아직 없는 작업이고 속도·재현성은 **미확인**입니다. 현재 기준·휴리스틱 정책이 6/12로 개선이 없다는 점도 감안하세요.

---

자세한 시험 결과, 안전장치 설명, 위험 목록은 [HANDOFF.md](HANDOFF.md)를 보세요. 이 저장소는 로컬 git 저장소이며 원격에 올리지 않았습니다.
