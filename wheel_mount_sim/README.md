# 장착 로봇 데이터 (`wheel_mount_sim/`)

**Kawasaki RS080N** + **SCHUNK PHL-W 63-080-S** 트레드 클램프 장착 로봇의 물리값·티칭·설정·문서를 둔다. 제어 코드는
`cn7_common/mount/`에 있고, 장착은 통합 셀에서만 돈다(2026-12-02, 단독 실행기 `run.py`·`cell_mount_run.py`·`cell_process.py`·
`cell_mount_ros2.*`·`ros2_nodes/`와 시험 셀 `mount_test.py`·`bench/`·`config/fast.json`은 지웠다. 예전 실행은 커밋 `c5196dd` 이전에서 확인).

```bash
./wheel_mount_sim/tools/fetch_assets.sh     # 처음 한 번: RS080N USD 받기 (커밋하지 않음)
./omnigraph/run.sh --build --gui --play     # 차 전체(장착·체결·AMR): 레일 셀 통합 (기본 domain 102)
amr_nav/run_cycle.sh --nodes-only           # 다른 터미널: 지도·mission·시퀀서 (AMR은 /cmd_vel로만 움직인다)
```

AMR 도킹 오차는 차 한 대에 한 변환(차 가운데 기준 yaw + x·y·z)이다. 로봇은 기준 위치만 알고, 레이저로 찾으며 다가가기
(설계 틈 58 mm에서 시작, 파일럿이 안 보이면 5 mm씩) → 허브 34 mm 앞 레이저 옆·기울기 보정 → 손목 D405 스터드 위상 확인(볼트 구멍
너머 스터드 끝) → 순응 압입 순서로 흡수한다. 스터드 각도는 브레이크로 고정이라 위상 보정은 작은 값만 한다(`MOUNT_STUD_VISION=0`이면 끔).

## 파일

| 경로 | 내용 |
|---|---|
| `params.py` | 모든 물리값과 근거(카탈로그/순정/문헌/계산/셀 모델/추정). `python3 params.py > PARAMS_table.md` |
| `PARAMS_table.md` | 위 표 |
| `scene.py` | 작업대, 허브 코너(서스펜션·베어링·파일럿·스터드·로터·캘리퍼), 휠하우스·펜더, 바퀴 장착면·배럴, 링 타이어, 로봇, 그리퍼 |
| `geom.py` | USD/PhysX 작성 도구 |
| `tools/` | 에셋 받기, USD 구조 조사 도구 |
| `docs/troubleshooting/` | 트러블슈팅 기록과 이미지(노션 「트러블슈팅 → 장착로봇팔」 원본) |
| `cell_mount.py` | 조립 셀 라이브 물리에 장착로봇·장착 물리를 넣는 모듈 ([`docs/CELL_INTEGRATION.md`](docs/CELL_INTEGRATION.md)) |
| `mount_control.py` | **장착 제어 라이브러리**(코드는 `cn7_common/mount/`로 옮김, 이 파일은 호환용 연결. `cell_mount`, `cell_layout`, `params`, `scene`, `geom`도 같음. 티칭·설정·출력은 이 폴더에 남음): `CellEnv`(셀·PhysX·기록, OmniGraph용 붙이기 모드 포함)와 `MountSide`(로봇 1대, 단계별 동작). OmniGraph 레일 셀(`omnigraph/cell_runtime`)이 이 모듈을 직접 쓴다. 분리 직후 1단계와 이벤트까지 같음을 확인했고(TS-22), 그 뒤 집기·걸림 복구·레이저 정렬 수정이 들어감 |
| `docs/STUD_SPEC.md` | 허브 스터드·너트 규격, 장착 쪽과 체결 쪽 형상 비교 |
| `config/fixed.json`, `teach/cell_fixed.json` | 고정 셀(`MOUNT_FIXED=1`: 허브 공차 0, 허브 회전각 Play마다 무작위(2026-12-02), 레이저 정렬)과 옛 티칭값(`MOUNT_PERCEPTION=teach`일 때만, 기본은 매번 측정: 타이어 회전각 무작위) |
| `cell_layout.py`, `tools/extend_belt_end.py` | 벨트 끝 적재식 공급(연장 벨트, V 끝 스토퍼: `scene/overrides/factory.usda`) |
| `docs/GOALS.md` | **목표와 합격 기준** (공정 시간, 단계별 수치 범위와 근거) |

## 현재 상태 (2026-11-27)

| 단계 | 결과 |
|---|---|
| 집기·들기 | 그리퍼 안 미끄러짐 0.02 mm |
| 세우기·운반 | 휠하우스·캘리퍼·펜더 충돌 0 |
| 허브 앞 비전 정렬 | 반경 0.03 mm, 기울기 0.009°, 위상 0.0° |
| 스터드 진입 | 통과 |
| 파일럿 안착(틈 0.086 mm) | 안착 0.32 mm, 130 N (F/T 힘 제어) |
| 놓기·후퇴 | **장착 유지** (간격 1.4 mm, 기울기 1.1°) — `RESULT mounted` |

## 모델링 요약

- **그리퍼**: 2조 평행 트레드 클램프(혼다 US9757828, 미쓰비시 US4942659 방식). 슈는 수평 아래 10°
  (누운 바퀴를 조일 때 tan θ ≤ μ/안전율, 휠하우스 아치 밖). 두 조는 랙·피니언처럼 미믹 관절로 대칭 동기화.
- **타이어**: 림에 스프링으로 연결된 강체 링(반경 180 / 원주 80 / 횡 65 N/mm, 실측 평균 문헌값).
- **허브**: 차를 든 상태(리바운드 스토퍼), 휠 레이트 23 N/mm(승차 진동수 1.3 Hz로 계산), 사전 예압 베어링 끌림 0.75 N·m.
- **충돌**: 장착면은 들로네 삼각형(셀과 같은 방식) + 허브 쪽 보어 모따기, 파일럿은 144각형 프리즘(원통 기본 도형은 가짜 접촉), 스터드는 원통. 접촉 오프셋은 틈·스텝 이동량·놓을 때 기울기로 계산.
- **제어**: Lula IK + 순기구학 뉴턴 정밀화, 로봇 실제-모델 편차 보정, 플랜지 F/T 센서 기반 힘 제어(축 145 N, 옆 25 N/mm).
