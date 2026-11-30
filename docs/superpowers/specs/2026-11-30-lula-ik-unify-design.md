# 장착·체결 로봇 IK를 Lula 하나로 통합 — 설계 (2026-11-30)

## 의도
두 로봇(RS080N 장착 2대, 체결 2대)의 계획 코드와 방식을 하나로 맞춘다(사용자). 지금 장착은 Lula, 체결은 직접 짠 수치 IK라 같은 문제를 두 방식으로 푼다. 나중에 계획을 ROS 노드로 뺄 때도 한 모듈만 옮기면 되게 한다.

## 목표 / 비목표 / 실패로 볼 것
- 목표: 두 로봇이 같은 Lula IK 모듈(후보 뽑기 → 미세 보정 → 뒤집힌 해 거르기 → 가까운 해 고르기)을 쓴다.
- 비목표: 궤적 계획(RMPflow·Lula 궤적), 충돌 회피 구체(spheres), 관절 보간·순서 변경. 체결 헤드·공정 순서 변경.
- 실패: 장착 결과가 지금과 달라짐(같은 시드에서 같은 해), 체결이 지금보다 자주 실패하거나 사이클이 눈에 띄게 늘어남, Isaac 없이 도는 도구(`wheel_cell/build.py`, `map_fasten`, 최적화 벤치)가 깨짐.

## 지금 (확인한 것)
| | 장착 | 체결 |
|---|---|---|
| IK | `LulaKinematicsSolver` (`cn7_common/mount/side.py` `candidates`·`refine`·`solve`) | `cn7_common/cell/robot.py` `Arm.solve`(감쇠 최소제곱 반복, 랜덤 시드 24개) |
| 모델 | Isaac 내장 `Kawasaki/rs080n/rs080n_onrobot_rg2.urdf`, 관절 `joint1~6`, 끝 `link6` | `wheel_fasten_sim/assets/rs080n.urdf`, 관절 `joint_1~6`, 끝 `link6`, 뿌리 `world`(base_link와 같은 자리) |
| 기준 | `set_robot_base_pose`로 World의 베이스 자세 | 관측한 베이스 자세로 목표를 베이스 좌표로 바꿔서 품 |
| 부르는 곳 | `MountSide` 18곳 | `FastenController.solve`(`wheel_fasten_sim/fastening.py:329`) 한 곳 |

## 접근 (사용자 선택: A)
- **A (선택)** 공용 모듈 `cn7_common/kinematics.py`의 `LulaArm`을 두 로봇이 같이 쓴다. 장착의 검증된 절차를 그대로 옮긴다.
- B `Arm` 속만 Lula로: `fastening.py`는 안 바뀌지만 래퍼가 둘이라 "계획 코드 하나"에 맞지 않는다.
- C 궤적 계획까지 통합: 두 로봇 모션 코드를 크게 바꿔야 해 지금은 너무 크다.

## 설계
1. `cn7_common/kinematics.py` (Isaac 안에서만 import되는 부분은 지연 import)
   - `LulaArm(description, urdf, ee="link6", lo, hi, seed)`
   - `set_base(R, p)`, `fk(q) → (R, p)`, `refine(q, R, p)`(지금 `MountSide.refine` 그대로)
   - `candidates(R, p, warm, n)`: warm + J1 20°씩 돌린 시드 + 무작위 n개 → Lula IK → refine → 위치 1 mm·자세 0.5° 안만 남김(180° 뒤집힘 거르기). 지금 `MountSide.candidates`의 Lula 부분 그대로
   - `nearest(R, p, warm, n=0, key=None)`: 지금 `MountSide.solve`의 고르기 규칙
2. 장착: `MountSide`가 `LulaArm`을 갖고 `fk`·`refine`·`candidates`·`solve`는 넘겨준다. `flange_pose`·`bias`(그리퍼 → 플랜지 변환, 정렬 보정)는 장착 쪽에 남긴다. 같은 시드·같은 입력이면 같은 해가 나와야 한다.
3. 체결: 체결 URDF용 Lula 설명 파일 `wheel_fasten_sim/assets/rs080n_lula.yaml`(cspace `joint_1~6`, `default_q` = PARK, 충돌 구 없음)을 둔다. `FastenController.solve`는 목표를 베이스 좌표로 바꾼 뒤 `LulaArm`(베이스 단위 자세)의 `nearest`를 부른다. 손목 ±2π 고르기는 그대로. 해가 없으면 지금처럼 `RuntimeError`.
4. Isaac 밖: `Arm`(수치 IK)은 그대로 남긴다(오프라인 빌드·벤치·`map_fasten`). 문서에 "실행은 Lula, Isaac 밖 도구는 Arm"을 적는다.

## 검증
1. Isaac PC: 무작위 관절 200개에서 체결 `LulaArm.fk`와 `Arm.fk`의 link6 차이 < 0.1 mm·0.01°(모델·관절 순서·부호 확인)
2. Isaac PC: 체결 티칭 자세(PARK, 각 너트 접근·체결·후퇴 목표)에서 Lula 해와 지금 해의 관절 차이. 다르면 왜 다른지(다른 가지) 기록
3. 셀 headless(도메인 103, `CN7_START=B` + 시퀀서): 4바퀴 장착·체결 성공, B 허가 시간이 기준(`choongman/data/2026-11-29_rail_cell_B`)과 비슷한지
4. 순수 시험: 장착 순수 시험 유지, `Arm` 시험 유지

## 위험 / 남은 것
- `fastening.py`는 담당 팀원(jsy0605)이 오늘도 고치는 코드 → 바꾸기 전 pull, 바꾼 줄을 공유. 고치는 곳은 `solve` 한 메서드와 생성자 한 줄
- Lula 해가 다른 가지(팔꿈치·손목)를 고르면 체결 접근 경로가 바뀐다 → 검증 2에서 확인, 필요하면 `key`로 지금 가지를 고른다
- Lula가 체결 URDF를 못 읽으면(관성·메시 경고 등) 설명 파일을 고친다
