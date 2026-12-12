# front_arm_isaac HANDOFF — MoveIt 2 ↔ Isaac 연동 (GPU 없이 가능한 범위)

작성 2026-12-13. 위치 `src/front_arm_isaac` (로컬 git, 브랜치 `feat/isaac-bridge-handoff`, push 안 함).
**GPU와 Isaac은 한 번도 실행하지 않았다.** Isaac이 있어야 판정되는 항목은 `GPU_VALIDATION_PENDING`이다.
시험 순서는 [docs/GPU_CHECKLIST.md](docs/GPU_CHECKLIST.md).

## 진행 상태

| # | 항목 | 상태 |
|---|---|---|
| 1 | DDS 통신 실패 재현·해결 | 완료. 원인은 샌드박스 (§DDS) |
| 2 | MoveIt + 브릿지 + Fake Feedback 통합 | 완료 (`moveit_execute` PASS) |
| 3 | FollowJointTrajectory 수락·전달·피드백·성공·실패·취소 | 완료 (Fake 기준) |
| 4 | 이름·순서·단위·timestamp·단절 시 안전 중단 | 완료 (Fake 기준) |
| 5 | USD↔URDF 정적 대조 | 완료 (후보 USD 전부 PASS) |
| 6 | arm_cmd 등 기존 경로와 중복 명령 방지 | 완료 (브릿지 감시, Fake 기준) |
| 7 | Launch·절차·체크리스트·문서 | 완료 |
| 8 | 전체 빌드·CPU 회귀 | 완료 |
| — | Isaac 실기 확인 전부 | **GPU_VALIDATION_PENDING** |

## 구성

`front_arm_isaac/JointTopicSystem` 은 ros2_control `SystemInterface` 플러그인이다. 기존 Jazzy `joint_trajectory_controller`가
`/arm_controller/follow_joint_trajectory` 를 제공하고, MoveIt(`moveit_simple_controller_manager`)이 거기에 연결된다.

```
MoveIt move_group ─FollowJointTrajectory─▶ JTC ─position─▶ JointTopicSystem ─/robot1/joint_command (JointState, rad)─▶ Isaac
MoveIt/robot_state_publisher ◀────────── /robot1/joint_states (remap) ◀──────────────────────────────────────────── Isaac
```

| 파일 | 역할 |
|---|---|
| `src/isaac_system.cpp`, `src/feedback.hpp` | 브릿지 소스 (헤더는 ROS 없이 gtest 가능) |
| `launch/robot1.launch.py` | robot_state_publisher + ros2_control_node + move_group (`moveit:=false`로 JTC만) |
| `config/controllers.yaml` | JTC 설정 (100 Hz, 허용오차 `trajectory 0.10`, `goal 0.01` rad, `goal_time 1.0`) |
| `tools/activate.sh` | 하드웨어 → 컨트롤러 활성화, 실제 상태를 확인 |
| `tools/cpu_env.sh` | CPU 시험용 깨끗한 DDS 환경 |
| `tools/usd_urdf_check.py`, `tools/audit_usd.py` | USD↔URDF 정적 대조 (usd-core 필요) |
| `test/test_feedback.cpp` | gtest 7개 |
| `test/fake_isaac_scenarios.py` | Fake Isaac 통합 시나리오 10개 |
| `test/fake_smoke_orig.py` | 이전 세션 원본 smoke (보존) |

원본 `handoff/isaac_control/` 은 그대로 두었다(`COLCON_IGNORE` 추가: 같은 패키지명이 두 곳이면 colcon이 거부한다). 정본은 `src/front_arm_isaac`.

## 이번에 브릿지에 추가한 안전장치 (기존 동작은 유지)
- **정지 stamp 감지**: `header.stamp`가 직전과 같으면 새 피드백으로 치지 않는다 (Isaac이 멈췄는데 그래프만 같은 프레임을 재발행하는 경우). stamp 0은 "stamp 없음"으로 허용, 역행은 시뮬 리셋으로 보고 경고만.
- **URDF 한계 검사**: 명령이 URDF 한계를 벗어나거나 NaN이면 발행 전에 하드웨어를 ERROR로 내린다. (도 단위를 rad로 보낸 실수를 막는다.)
- **중복 명령 방지**: 활성화 시 `/robot1/joint_command`에 다른 발행자가 있으면 활성화 거부, 활성 중 ~1 s 주기로 재확인. `/robot1/arm_cmd` 로 메시지가 오면(ArmTask 경로가 같은 팔을 움직일 수 있음) 즉시 정지. `arm_cmd` 발행자가 존재하기만 하면 경고만 한다.
- `feedback_timeout_ms` 하드웨어 파라미터(기본 500). launch 인자 `feedback_timeout_ms`.
- 정지 후 **자동 재개 없음**: 피드백이 돌아와도 사람이 `activate.sh`를 다시 실행해야 한다.

## CPU 시험 결과 (모두 일반 호스트 셸)

`handoff/evidence/cpu-fake-isaac-01/summary.json` (실행: `source tools/cpu_env.sh; python3 test/fake_isaac_scenarios.py OUT`)

| 시나리오 | 확인한 것 | 결과 |
|---|---|---|
| success_mapping | 피드백 역순·여분 관절·목표 관절 순서 뒤섞임 → 명령은 항상 ARM 순서, 단위 rad, 명령 stamp 단조 증가, 수락→피드백 39건→SUCCEEDED | PASS |
| reject_invalid | 알 수 없는 관절명은 JTC가 거부. **중복 관절명은 JTC가 수락**(업스트림 동작, MoveIt은 보내지 않음). 90(도를 rad로 오입력) 목표는 ABORTED, 발행된 명령 최대 2.84 rad < 한계 π | PASS |
| cancel_hold | 진행 중 취소 → CANCELED(5), 팔 정지 | PASS |
| feedback_loss | 이동 중 피드백 중단 → 0.51 s 후 ABORTED(6), 이후 명령 0건, 피드백이 돌아와도 재개 안 함 | PASS |
| feedback_frozen_stamp | 같은 stamp 재발행 → 동일하게 중단 | PASS |
| inactive_without_feedback | 피드백 없이 활성화 거부 (상태 `unconfigured`), 명령 0건 | PASS |
| other_publisher | `/robot1/joint_command` 에 다른 발행자 → 활성화 거부 | PASS |
| arm_cmd_conflict | 이동 중 `/robot1/arm_cmd` 수신 → ABORTED, 명령 중단 | PASS |
| success_sim_time | `use_sim_time:=true` + Fake `/clock` 로 성공 경로 | PASS |
| moveit_execute | `/move_action` 계획+실행(홈 ±0.05 rad, 2축), `use_sim_time:=true`, 최종 오차 0.00096 rad | PASS |

QoS: Fake는 양방향 **best-effort depth 1** 로 시험했다(가장 엄격한 조합). 브릿지 구독은 SensorData(best-effort), 발행은 기본(reliable, depth 1).
Fake는 명령을 즉시 따르는 이상적 플랜트다. Isaac drive 응답·지연·추종오차는 반영하지 않는다.

그 외: `colcon test` 전체 103개 통과 (`handoff/evidence/colcon-test-final.log`), 전체 빌드 `colcon build --parallel-workers 2` 14개 패키지 성공 (`full-build-final.log`),
Gazebo+MoveIt 회귀 `ground_truth` `passed=true result=success` (`handoff/evidence/runtime-ground_truth-20261213-030524-R7cOfO`).
그 시험 후 `gz sim` 서버가 남는 현상은 이전 기록과 같았고 수동으로 종료했다. 기존 Gazebo·MoveIt 코드는 수정하지 않았다.

## DDS
- 이전 실패 로그: `getifaddrs: Operation not permitted`, UDP 소켓 생성 실패 (`handoff/evidence/isaac-cpu/full02.log`, `gz01/launch.log`).
- **원인 확정**: 네트워크 인터페이스 조회·소켓을 막는 샌드박스에서 실행한 것. 샌드박스 밖 일반 셸에서는 같은 시험이 통과한다. ROS_DOMAIN_ID·RMW·QoS·use_sim_time 설정 문제가 아니었다.
- **두 번째 원인(시험 하네스)**: 한 DDS 도메인에서 시나리오를 연속 실행하면 이전 시나리오의 잔여 discovery 때문에 두 번째부터 "피드백 없음"으로 활성화가 실패했다. 시나리오마다 별도 프로세스·고유 `ROS_DOMAIN_ID`로 해결 (`FAKE_ISAAC_DOMAIN_BASE`, 기본 100).
- 이 PC의 기본 환경(도메인 42, `~/.ros/fastdds_whitelist.xml`, SUBNET)에서도 `success_mapping`, `feedback_loss` PASS. CPU 시험은 `LOCALHOST` + whitelist 해제 환경을 권장.
- **GPU PC 주의**: 팀 whitelist(`repair_project/fastdds_whitelist.xml`)는 `127.0.0.1`과 `10.10.0.1~5`만 허용한다. Isaac과 MoveIt이 서로 다른 PC이면 이 대역에 있어야 한다. 같은 PC면 loopback으로 충분. Isaac 번들 ROS 브릿지는 시스템 ROS를 source하지 않은 터미널에서 실행하고, 두 쪽 `ROS_DOMAIN_ID`·`RMW_IMPLEMENTATION`·DDS 프로파일을 같게 맞춘다. 이 부분은 `GPU_VALIDATION_PENDING`.

## USD↔URDF 정적 대조
`usd-core 26.11`(venv `handoff/.openusd`, 네트워크 설치)로 실행. 로그 `handoff/evidence/usd-static/check-candidate.txt`, `check-team.txt`, `audit-*.json`, `usd-comparison.json`.
- 입력 해시 확인: 팀 USD `4d591911…1447`, 후보 `1195b724…8b69` (이전 문서와 일치).
- **후보 USD** (`environment_setting_robot1_nav_05_front_arm.usd`): 팔 6축+그리퍼 관절의 부모/자식, 부호 포함 축(자식·부모 프레임 양쪽), 한계(도→rad), 원점, `mid_mount_joint` 앵커 (0.25, 0, 0.06), TCP `gripper_center`(grip base 기준 z 0.198), D455 광학 프레임(마운트 기준), 광학 프레임↔`Camera_Pseudo_Depth`(위치 오차 2e-8 m, 시선 일치) 전부 **PASS**. 앞면 카메라 `FrontD455`는 후보에서 제거됨.
- **팀 원본 USD**: `mid_mount` 앵커 x=0 (URDF는 0.25), 깊이 카메라 위치 불일치로 3건 FAIL. 이는 후보 USD가 의도한 변경이다. 팔 축·한계는 원본도 동일.
- 한계 단위: USD 회전 한계는 도, URDF는 rad. 어깨/손목 ±360°=±2π, 팔꿈치 ±180°, 그리퍼 0~40.107°=0.7 rad.
- 정보로만 기록(판정·설정 안 함): drive 파라미터. 팔 6축 stiffness 625, damping 0, type `acceleration`, maxForce 330/150/54, 그리퍼 stiffness 37.52, damping 0.00125, type `force`.
- **한계**: 정적 검사는 USD에 저장된 값만 본다. 런타임에 PhysX가 그 값을 쓰는지, 실제 articulation의 관절 순서, 그래프 연결(`ROS2PublishJointState`/`ROS2SubscribeJointState`→`IsaacArticulationController`)은 `GPU_VALIDATION_PENDING`.

## 미확정 파라미터 (임의로 정하지 않았다 — GPU에서 확인)
| 항목 | 현재 값 | 비고 |
|---|---|---|
| Isaac `/clock` 발행 여부 | 미확인 | `clone_spawn.py` 주석상 robot1 그래프가 `/clock` 하나만 발행. 확인 전까지 launch 기본 `use_sim_time:=false`. `true`면 `/clock` 없을 때 controller_manager가 진행하지 않는다 |
| `joint_states` stamp 시간축 | 미확인 | 브릿지의 신선도 판단은 수신 wall-clock이라 영향 없음. MoveIt 상태 모니터는 stamp를 볼 수 있어 `use_sim_time`과 같이 확인 |
| `joint_command` 수신 방식 | 미확인 | 이름 기반 `JointState`, 위치 rad 가정(`graphs.py` 주석). Isaac 구독 노드의 QoS·이름 매핑 확인 필요 |
| JTC 허용오차 `trajectory 0.10`, `goal 0.01` rad, `goal_time 1.0` | 이전 작업에서 정한 값 | Isaac drive 추종 성능으로 재조정 필요 |
| 피드백 타임아웃 500 ms | 기존 값 유지 | Isaac 발행 주기·프레임 드롭 시 조정 |
| 제어 주기 100 Hz, `max_acceleration 1.0` | 기존 값 | Isaac 물리 스텝과 맞는지 |
| 팔 drive gain | USD 저장값 그대로 | `grasp_standalone.py`는 세션 한정으로 팔 gain을 바꾼다. 어느 쪽을 쓸지 팀 결정 |
| 그리퍼 제어 | **브릿지 범위 밖** | `gripper_finger_joint`는 MoveIt 컨트롤러에 없음. 기존 `arm_cmd` 경로 또는 별도 구현 필요 |
| 시작 homing | 미확인 | 팀 `run_sim.py`가 시작 시 homing. 끝나기 전에 활성화하면 홈 자세 기준으로 어긋남 |

## 외부 USD·Mesh 의존성
- 후보 USD는 저장소 밖 `/home/eunjeong/Downloads/environment_setting_robot1_nav_05_front_arm.usd` (19.9 MB). 담당자 PC로 따로 옮겨야 한다. 생성 도구는 PR #29 `make_robot_layout_usd.py`.
- 두 USD 모두 외부 재질 해석 실패: `OmniPBR.mdl`, `OmniGlass.mdl` (Isaac 기본 경로), 그리고 Isaac 5.1 S3 재질 `Aluminum_Anodized`, `Aluminum_Cast`, `Plastic_ABS` (`omniverse-content-production.s3-us-west-2.amazonaws.com`, 인터넷 필요). 레이어 참조·서브 USD 의존성은 없음(`resolved_layers` 1개).
- URDF 메시는 `src/mobile_manipulator_set/assets/` 내부 참조이며 누락 0개. D455 하우징 형상은 URDF에서 크기 대체 박스이고 실제 형상은 USD에만 있다.

## 사용법

```bash
cd ~/rokey_moveit_ws.YvsIgT
colcon build --parallel-workers 2            # 전체 (front_arm_isaac 포함)
source /opt/ros/jazzy/setup.bash && source install/local_setup.bash

# CPU: Fake Isaac 전체 시나리오
source src/front_arm_isaac/tools/cpu_env.sh 182
python3 src/front_arm_isaac/test/fake_isaac_scenarios.py /tmp/fake_isaac     # 하나만: ... success_mapping

# GPU PC (Isaac이 Play 중이고 /robot1/joint_states 가 나올 때만)
export ROS_DOMAIN_ID=<Isaac과 동일>            # DDS 프로파일·RMW도 동일하게
ros2 launch front_arm_isaac robot1.launch.py                   # moveit:=false 면 JTC만
ros2 launch front_arm_isaac robot1.launch.py use_sim_time:=true  # /clock 확인된 경우만
bash src/front_arm_isaac/tools/activate.sh                     # 하드웨어 → arm_controller
```
활성화가 거부되면(피드백 없음, 다른 발행자 등) `ros2_control_node` 로그에 이유가 나오고 하드웨어 상태는 `unconfigured`로 돌아간다. 원인을 고친 뒤 `activate.sh`를 다시 실행한다.
`hardware_spawner`는 활성화에 실패해도 종료 코드 0을 돌려준다. 그래서 `activate.sh`와 시험이 상태를 직접 확인한다.

## 알려진 위험·한계
- 정지(피드백 단절 등) 후 하드웨어는 ERROR 상태로 남고 자동 재개하지 않는다. 의도한 동작.
- 중복 관절명 목표는 JTC가 수락한다. 브릿지의 한계 검사가 마지막 방어선.
- `arm_cmd` 감시는 메시지를 *받을 때* 반응한다. MoveIt 시험 전에 ArmTask가 이미 동작 중인 팔을 막지는 못한다 → 체크리스트 1단계에서 관제·ArmTask 중지 확인.
- `handoff/` 의 이전 산출물(README, evidence, 빌드 결과)은 그대로 보존했다. `handoff/` 자체는 git 저장소가 아니다.

## 막힌 곳
없음. 남은 것은 전부 GPU 필요 항목이다.
