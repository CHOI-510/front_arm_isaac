# GPU 시험 체크리스트 — `GPU_VALIDATION_PENDING`

아래 모든 항목은 이 CPU PC에서 **실행하지 않았다**. Isaac이 필요한 판정은 전부 미확인이다.
순서를 지키고, 앞 단계가 실패하면 멈춘다. 각 단계의 로그를 `handoff/evidence/isaac-*/`에 남긴다.

규칙: 한 번에 한 경로만 팔을 제어한다. 시험 중에는 `repair_control`, `pick_place_server`, Isaac `ArmTask`(arm_cmd)를 끈다.

## 0. 사전 (Isaac 없이, 이 PC에서도 가능)
- [ ] `colcon build --packages-select front_arm_isaac` 성공, `colcon test --packages-select front_arm_isaac` 7개 통과
- [ ] `source src/front_arm_isaac/tools/cpu_env.sh 182 && python3 src/front_arm_isaac/test/fake_isaac_scenarios.py /tmp/fake` 10개 PASS
- [ ] USD 정적 검사: `python3 src/front_arm_isaac/tools/usd_urdf_check.py <후보.usd> src/mobile_manipulator_set/assets/ridgeback_ur10e_2f140.urdf` → `ALL PASSED`
  (`usd-core` 또는 Isaac `python.sh`가 필요. Isaac은 시스템 ROS를 source하지 않은 셸에서 실행)

## 1. Isaac 기동 (팀 런처, 후보 USD 사본)  — GPU_VALIDATION_PENDING
- [ ] `nvidia-smi` 정상, `$ISAAC_DIR/exts/isaacsim.ros2.bridge/jazzy/lib` 존재
- [ ] 후보 USD가 열리고 `/World/robot1`, TCP `gripper_center`, `/World/Robot1ROS2` 그래프 활성
- [ ] USD 의존성 해석 경고 확인: `OmniPBR.mdl`, `OmniGlass.mdl`, Isaac 5.1 S3 재질 3개(§HANDOFF 외부 의존성)
- [ ] 시작 homing 종료 확인, 베이스 속도 0, 관제 목표 발행 중지
- [ ] Play 상태. `ros2 topic hz /robot1/joint_states` 가 안정적으로 발행

## 2. DDS/토픽 확인 (ROS 터미널, Isaac과 같은 도메인·DDS 설정) — GPU_VALIDATION_PENDING
- [ ] `ros2 topic info -v /robot1/joint_states` 발행자 있음, QoS 기록 (브릿지는 best-effort 구독이라 reliable/best-effort 모두 호환)
- [ ] `ros2 topic info -v /robot1/joint_command` 구독자 있음, **발행자는 0** (브릿지를 켜기 전)
- [ ] `ros2 topic echo /robot1/joint_states --once`: 관절 이름 7개 이상에 팔 6축 포함, 단위 rad, `header.stamp`가 Play 중 증가
- [ ] `ros2 topic echo /clock --once` 로 /clock 확인. 없으면 `use_sim_time:=false`(기본값) 유지
- [ ] Isaac을 Pause/Stop 하면 `joint_states`가 멈추는지(또는 stamp가 고정되는지) 기록 → 브릿지는 0.5 s 후 정지

## 3. 브릿지 연결 (명령 없이) — GPU_VALIDATION_PENDING
- [ ] `ros2 launch front_arm_isaac robot1.launch.py moveit:=false` (use_sim_time은 2단계 결과에 맞춤)
- [ ] `bash src/front_arm_isaac/tools/activate.sh` → `IsaacRobot1` active, `arm_controller` active
- [ ] 활성화 직후 `ros2 topic echo /robot1/joint_command --once` 값 == 현재 `joint_states` (팔이 움직이지 않음)
- [ ] 로그에 `Another publisher on /robot1/joint_command` 또는 `arm_cmd traffic` 가 없음

## 4. 1축 소폭 (직접 경로, 브릿지 JTC 아님) — GPU_VALIDATION_PENDING
- [ ] 여유 한계·간섭 없는 팔 관절 1개를 실측 시작각 기준 +0.02 rad, 약 2 s 보간 후 원위치
- [ ] 변위 방향·크기·최종 오차(0.01 rad 이내)·정차를 기록 (관절 이름 매핑·부호 검증)

## 5. 1축 FollowJointTrajectory — GPU_VALIDATION_PENDING
- [ ] 같은 관절 +0.02 rad `FollowJointTrajectory` 목표: 수락 → SUCCEEDED(error_code 0)
- [ ] 진행 중 취소 → CANCELED, 팔이 그 자리에 멈춤
- [ ] 진행 중 Isaac Pause → 약 0.5 s 후 ABORTED, 이후 `joint_command` 발행 없음
- [ ] 허용오차 초과(`trajectory` 0.10 rad) 시 ABORTED가 나는지, 정상 추종에서는 안 나는지 (drive 응답과 맞는지 판단)

## 6. 6축 MoveIt — GPU_VALIDATION_PENDING
- [ ] `ros2 launch front_arm_isaac robot1.launch.py` (moveit:=true) 후 RViz 또는 `/move_action` 으로 작은 관절 목표 (홈에서 ±0.05 rad)
- [ ] 계획 → 실행 성공, Isaac 팔이 계획대로 움직이고 `joint_states` 최종 오차 0.01 rad 이내
- [ ] 충돌 장면(작업대·부품)과 TCP 높이를 눈으로 확인 (USD와 URDF 일치는 정적 검사로만 확인됨)
- [ ] 그리퍼는 이 브릿지의 범위가 아니다(§HANDOFF 미결정 사항)

## 7. 종료/복구
- [ ] Isaac Stop 후 `ros2_control_node` 에러 로그, 재Play 후 `activate.sh` 로 복구 가능한지
- [ ] 브릿지 종료 후 기존 `repair_control → arm_cmd` 경로가 원래대로 동작
