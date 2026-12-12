# front_arm_isaac HANDOFF (진행 중 문서 — 작업하며 계속 갱신)

최종 갱신: 2026-12-13. GPU/Isaac은 실행하지 않았다. Isaac에서 확인할 항목은 `GPU_VALIDATION_PENDING`.

## 진행 상태

| # | 항목 | 상태 | 메모 |
|---|---|---|---|
| 1 | DDS 통신 실패 재현·해결 | 원인 확정 (아래 §DDS) | 샌드박스 `getifaddrs` EPERM. 일반 셸에서는 정상 |
| 2 | MoveIt + Bridge + Fake Feedback 통합 | TODO | fake_smoke(moveit:=false)는 통과 확인 |
| 3 | FollowJointTrajectory 수락/전달/피드백/성공/실패/취소 | TODO | 기존 시험: 성공(4)·취소(5)·피드백 단절(6) 확인 |
| 4 | 관절 이름·순서·단위·timestamp·timeout 안전 중단 | TODO | |
| 5 | USD↔URDF 정적 대조 | 완료 | 후보 USD 전부 PASS, 팀 원본 USD는 3건 FAIL(예상) |
| 6 | arm_cmd 등 기존 경로와 중복 명령 방지 | TODO | |
| 7 | Launch·절차·체크리스트·문서 | 뼈대 | |
| 8 | 전체 빌드(--parallel-workers 2)·CPU 회귀 | TODO | |

## DDS
- 증상: `getifaddrs: Operation not permitted`, UDP 소켓 생성 실패 (`handoff/evidence/isaac-cpu/full02.log`, `handoff/evidence/gz01/launch.log`).
- 원인: 네트워크 인터페이스 조회를 막는 샌드박스 셸. 일반 호스트 셸에서 같은 시험이 통과한다.
- 해결: 일반 셸에서 실행. 시험은 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 고유 `ROS_DOMAIN_ID`, `FASTRTPS_DEFAULT_PROFILES_FILE` 해제.
- 이 PC의 기본 환경에는 도메인 42와 `~/.ros/fastdds_whitelist.xml`(127.0.0.1 + 10.10.0.x만 허용)이 잡혀 있다. GPU PC에서 다른 서브넷이면 discovery가 안 될 수 있다.

## 막힌 곳 / 미해결
- (현재 없음)

## USD↔URDF 정적 대조 결과
`tools/usd_urdf_check.py`. 로그: `handoff/evidence/usd-static/check-candidate.txt`, `check-team.txt`.
- 후보 USD(`..._front_arm.usd`): 팔 6축 + 그리퍼 관절의 부모/자식, 부호 포함 축, 한계(rad), 원점, `mid_mount`(+0.25 m), TCP `gripper_center`, D455 광학 프레임·깊이 카메라 모두 PASS.
- 팀 원본 USD: `mid_mount` x=0(URDF 0.25), 카메라 위치가 달라 FAIL. 후보 USD가 URDF와 일치하는 쪽이다.
- 미확인: drive gain(stiffness 625, damping 0 등)은 정보로만 기록했고 판정·설정하지 않았다.
