# GPU 검증 보고서 — Isaac Sim 5.1.0 + MoveIt 2 (`front_arm_isaac`)

- **일시 (UTC)**: `2026-12-13T17:27:57Z` ~ `2026-12-13T17:36:00Z`
- **GPU / OS**: NVIDIA GeForce RTX 4060 Ti (8188 MiB), Ubuntu 24.04
- **소프트웨어**: ROS 2 Jazzy (`rmw_fastrtps_cpp`), Isaac Sim 5.1.0 (`isaacsim.ros2.bridge 4.12.4`), `ros-jazzy-moveit 2.12.4`, `ros-jazzy-ros2-control 4.50.0`
- **검증 기준 버전**: `front_arm_isaac` `1d1544f` (+ 본 PR의 `isaac_scene.py` 1줄 수정), `mobile_manipulator_set` `feat-front-arm-mount` @ `d742f51`, `repair_project` `fccb66f`
- **물리 백엔드**: Isaac Sim 5.1.0 PhysX 실제 물리 (`--headless`, `physics_dt=1/240 s`, `rendering_dt=1/60 s`, USD 기본 팔 drive `stiffness=625.0, damping=0.0, type=acceleration`)

---

## 1. `docs/GPU_CHECKLIST.md` 단계별 결과

| 단계 | 항목 | 결과 | 실측 수치 / 비고 |
|---|---|---|---|
| 0 | CPU 빌드 · gtest · Fake Isaac 10종 · USD↔URDF 정적 대조 | **PASS** | 4개 패키지 빌드, gtest 8/8, Fake 10/10, USD↔URDF `ALL PASSED` (0 failures). 정적 점검상 팀 USD `/World/Robot1ROS2`에는 바퀴 4축·라이다·`/clock`만 있고 팔 `joint_states`/`joint_command` 노드는 없음. |
| 1~2 | Isaac 기동 (`tools/isaac_scene.py`) & 토픽/시계 확인 | **PASS** *(수정 후)* | 수정 전: `/World/Robot1ROS2` 비활성화 직후 만료 prim 접근(`prim.IsValid()` 누락)으로 8.4 s 만에 `RuntimeError` 종료.<br>수정 후: `/robot1/joint_states` **57.55 Hz** (65관절, rad, **sim time** stamp), `/robot1/joint_command` 구독자 1 / 발행자 0, `/clock` 발행 확인(참고: 세션 레이어 `SetActive(False)` 후에도 기존 `/World/Robot1ROS2/Clock`이 런타임에 남아 `/clock` 발행자가 2개, 115.06 Hz로 관측됨; 팔 `joint_command` 충돌은 없음). |
| 3 | 브릿지 연결 (`moveit:=false`, 명령 없음) | **PASS** | `IsaacRobot1` active(100 Hz), `arm_controller` active. 활성화 직후 `|joint_command - joint_states|` 최대 **`0.0029 rad`**, 중복 발행자/`arm_cmd` 경고 0건. |
| 4 | 직접 1축 소폭 (`ur_wrist_3_joint`, `+0.02 rad`, 2 s 램프 후 원위치) | **PASS** | 시작 `-0.0007` → 목표 `+0.0193` → 실측 `+0.0189 rad` (**변위 `+0.0196 rad`, 목표 오차 `-0.0004 rad`**, 복귀 오차 `-0.0012 rad`, `n=377`). 이름 매핑·부호 일치 확인. |
| 5a | 1축 `FollowJointTrajectory` (`+0.02 rad` 왕복) | **PASS** | `ur_wrist_3_joint` 출발 `-0.0005` / 복귀 `+0.0015 rad`, `ur_shoulder_pan_joint` 출발 `-0.0002` / 복귀 `+0.0001 rad`, 모두 `SUCCEEDED (4, error_code 0)`. |
| 5b | 1축 `FollowJointTrajectory` 도중 취소 (`+0.15 rad / 4 s`, `1.2 s` 취소) | **PASS** | `1.25 s`에 `CANCELED (5)` (`+0.0333 rad`에서 중단, 목표 미진행). 1 s 유지 드리프트 `-0.0145 rad`, 이후 원위치 복귀 `SUCCEEDED`. |
| 5c | 이동 중 Isaac 일시정지(`SIGSTOP` on `kit/python3`) 안전정지 | **PASS** *(시계 조건 확인)* | **`use_sim_time:=false`**: 일시정지 후 **정확히 `0.500 s` (wall)** 만에 `ABORTED (6)`, 정지 중 명령 `0건`, `SIGCONT` 재개 후 자동 재개 `0건`.<br>**`use_sim_time:=true`**: 일시정지 중 `/clock`도 정지해 `controller_manager` `read()` 주기가 멈춤(명령 `0건`). `SIGCONT` 직후 즉시 stale 감지 → `unconfigured` 하강, 재개 후 명령 `0건`. |
| 6 | **MoveIt 6축 계획·실행 (`/move_action`, `RRTConnect` + `TOTG`)** | **4/4 SUCCESS** (`use_sim_time:=true`) | **`use_sim_time:=false`**: `current_state_monitor` wall-vs-sim stamp 불일치로 `CONTROL_FAILED (-4)` 발생.<br>**`use_sim_time:=true`**: 아래 표와 같이 4건 전부 `moveit_error_code=1 (SUCCESS)`. |
| 7 | ERROR 후 복구 | **PASS** *(보완 포함)* | ERROR 직후 1 ms 내 즉시 재활성화 시 직전 DDS publisher 해제 경합으로 일시적 `Another publisher` 거부 관측; 안정화 후 `set_hardware_component_state inactive → active` 및 `set_controller_state arm_controller active`로 복구 확인 (`tools/activate.sh`에 이미 로드된 `arm_controller` 복구 및 `pipefail` SIGPIPE 수정 반영). |

---

## 2. 6축 MoveIt 실측 상세 (`use_sim_time:=true`, `n=496`)

![MoveIt 6축 추종 그래프](plot_step6_tracking.png)

| 시나리오 | MoveIt 결과 | 총 소요 (wall) | 궤적 점 수 | 전 6축 최대 최종 오차 (0.5 s 정착 후) | 주 오차 축 |
|---|---|---|---|---|---|
| `OUT_6AXIS` (`±0.05 rad`) | **SUCCESS (1)** | `1.721 s` | 12 | **`0.0052 rad`** (≤ 0.01 PASS) | `ur_elbow_joint` (`+0.0052`) |
| `RET_6AXIS` (원위치 복귀) | **SUCCESS (1)** | `1.732 s` | 12 | `0.0109 rad` | `ur_elbow_joint` (`+0.0109`), `ur_shoulder_lift` (`+0.0105`) |
| `LARGE_6AXIS_OUT` (`+0.20/-0.15 rad`) | **SUCCESS (1)** | `2.783 s` | 22 | `0.0127 rad` | `ur_elbow_joint` (`+0.0127`), `ur_shoulder_lift` (`+0.0095`) |
| `LARGE_6AXIS_RET` (원위치 복귀) | **SUCCESS (1)** | `2.736 s` | 21 | `0.0104 rad` | `ur_elbow_joint` (`+0.0104`) |

- **관찰된 물리 특성**: `arm_controller`는 궤적 종료 시 `0.01 rad` 이내로 `SUCCEEDED`를 반환했으나, 후보 USD 기본 팔 구동기가 **`stiffness=625.0, damping=0.0`**(감쇠 0)이라 중력 축(`ur_elbow_joint`, `ur_shoulder_lift_joint`)에서 정지 후 `0.010~0.013 rad` 미세 처짐·잔진동이 발생함(나머지 4축은 전부 `≤ 0.0056 rad`). 실제 파지·운반 통합 시 팔 `damping` 추가 튜닝을 권장합니다.

---

## 3. 미검증 항목 (`NOT TESTED`) 및 후속 검토 사항

- **그리퍼 제어**: `NOT TESTED` (브릿지 범위 밖)
- **GUI 육안 확인 (충돌 장면·TCP 높이·외부 S3 재질 렌더링)**: `NOT TESTED` (`--headless` 실행)
- **기존 `repair_control → arm_cmd` / `run_sim.py` 시작 homing 회귀**: `NOT TESTED` (`tools/isaac_scene.py` 단독 실행)
- **`use_sim_time` 분리 검토**: MoveIt `move_group`에는 `use_sim_time:=true`가 필수이고, Isaac `/clock` 정지 중에도 0.5 s 즉시 `ABORTED`를 받으려면 `ros2_control_node`만 wall-clock(`use_sim_time:=false`)으로 분리하거나 별도 watchdog을 두는 구성을 후속 검토 권장합니다.

## 4. 포함 파일

- [summary.json](summary.json) — 단계별 실측 요약
- [measurements.csv](measurements.csv) — 6축 MoveIt 실행 시계열 (`n=496`, 단위 `rad`, `s`)
- [plot_step6_tracking.png](plot_step6_tracking.png) — 6축 명령 vs 실측 추종 그래프
