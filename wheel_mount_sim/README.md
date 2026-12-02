# 좌전륜 장착 단독 시뮬레이션 (`wheel_mount_sim/`)

컨베이어 높이(0.50 m) 작업대에 누워 있는 CN7 바퀴를 **Kawasaki RS080N**이 **SCHUNK PHL-W 63-080-S** 트레드 클램프로
집어 세우고, 앞 왼쪽 허브에 끼운 뒤 놓는 단독 시험이다. 전체 셀(`wheel_cell/`)·체결 단독 시험(`wheel_fasten_sim/`)과
섞이지 않도록 이 폴더에서만 관리한다. 공용 파일은 읽기만 한다(`assets/vehicle/CN7_Wheel_205-55R16.usd`).

## 실행 (저장소 루트에서)

2026-11-28부터 셀 장착은 `mount_control.py`를 쓴다. 2026-11-30부터 단독 셀 시험도 레일 셀 장면(`scene/cell_scene.usda`, `omnigraph/build_cell_graph.py`로 생성)에서 차를 B에 한 번 세우고, 장착 로봇을 P+에 두어 평벨트에서 전륜 한 쌍을 장착한다. 차 전체(P+ 전륜 → 캐리지 P0 후륜, F·R 체결)는 `./omnigraph/run.sh`로 돌린다. 예전 A 전륜 → B 후륜 → C 체결의 가짜 차량 이동(`--car`, `--fasten`)과 1단계 실행기 `cell_mount_run.py`는 지웠다.
2026-12-01: 통합 셀로 합치면서 단독 **시험 도구**(반복 벤치 `mount_bench.py`·`bench/`, 간이 셀 `bench_insert.py`, 분석 `analysis/`,
점검 `cell_check.*`·`cell_feed_check.py`, 진단 `tools/probe_*.py`, 비전 단독 시험, `ros2_nodes/run_ros2_test.sh`)를 지웠다. 결과·원인은
[트러블슈팅](../docs/troubleshooting/vision_bench.md)에 남아 있다. 장착은 통합 셀(아래 첫 블록)에서 확인한다.
**Isaac Sim은 한 번에 하나만 돌린다.** 동시에 돌리면 같은 시드라도 결과가 달라진다(TS-22).

```bash
./omnigraph/run.sh --build --gui --play   # 차 전체(장착·체결·AMR): 레일 셀 통합 (기본 domain 102)
amr_nav/run_cycle.sh --nodes-only          # 다른 터미널: 지도·mission·시퀀서 (AMR은 /cmd_vel로만 움직인다)
```

장착 시험 셀(2026-12-01): 같은 장면·같은 제어·같은 실제 센서(손목 D405, 레이저)로 **장착 구간만**(차는 처음부터 B, 전륜 두 대) 빠르게
돌린다. AMR·체결·ROS 없음, 1회 약 110 s. 작업자 0은 GUI로 뜨고(통합 셀과 같은 손목 D405·레이저 창과 수치), 병렬은 느려서
한 번에 하나(`-j 1`)를 권한다.

```bash
~/isaacsim/python.sh wheel_mount_sim/mount_test.py --seed 3 --gui                     # 한 번
wheel_mount_sim/bench/run_mount_test.sh <이름> 1 5 -j 1                                  # 5 시드 × 전륜 2 = 10바퀴
MOUNT_DOCK_MM=5 MOUNT_DOCK_YAW_DEG=.5 wheel_mount_sim/bench/run_mount_test.sh dock 1 5   # AMR 도킹 오차(차 x·y·z ±5 mm, 진입 각 ±0.5°)
MOUNT_HUB_NOMINAL_MM=2 MOUNT_HUB_NOMINAL_DEG=.5 wheel_mount_sim/bench/run_mount_test.sh nom2 1 5   # 허브마다 따로 설계값 오차
MOUNT_BOTTOM_FINGER=0 MOUNT_STUD_SEARCH_DEG=16 MOUNT_HUB_PHASE_DEG=36 \
  wheel_mount_sim/bench/run_mount_test.sh wide_search 1 5                                # 스터드 각도 모를 때: 찾으며 돌리기(troubleshooting 24절)
python3 wheel_mount_sim/bench/summarize.py wheel_mount_sim/bench/output/<이름>          # 요약(실행 끝에 자동): 입력 오차 → 단계별 흡수 → 결과
```

AMR 도킹 오차는 시드마다 차 한 대에 한 변환(차 가운데 기준 yaw + x·y·z)이다. 로봇은 기준 위치만 알고, 레이저로 찾으며 다가가기
(설계 틈 58 mm에서 시작, 파일럿이 안 보이면 5 mm씩) → 허브 34 mm 앞 레이저 옆·기울기 보정 → 손목 D405 스터드 위상 확인(볼트 구멍
너머 스터드 끝) → 순응 압입 순서로 흡수한다. 스터드 각도는 브레이크로 고정이라 위상 보정은 작은 값만 한다(`MOUNT_STUD_VISION=0`이면 끔).

```bash
./wheel_mount_sim/tools/fetch_assets.sh                          # 처음 한 번: RS080N USD 받기 (커밋하지 않음)
~/isaacsim/python.sh wheel_mount_sim/run.py --no-video           # 빠른 확인 (~5분)
~/isaacsim/python.sh wheel_mount_sim/run.py --fast --no-video    # 공정 시간 단축 프로필 (바퀴 1개 22.3 s)
~/isaacsim/python.sh wheel_mount_sim/run.py                      # 영상(GIF) 포함
~/isaacsim/python.sh wheel_mount_sim/run.py --gui --fast --no-video   # Isaac Sim 창에서 실시간으로 보기 (끝나도 창 유지)
~/isaacsim/python.sh wheel_mount_sim/run.py --mu-shoe .35 .28    # 슈-트레드 마찰 민감도
~/isaacsim/python.sh wheel_mount_sim/run.py --mu-hub .30 .25     # 휠-허브 마찰 민감도
```

`--replay RUN_DIR`은 창에서 실제 속도로 재생, `--gui`는 계산하면서 보기다.

(기록) 장착+체결 한 대 공정(`mount_control.py --fasten`, 2026-11-29, 2026-11-30에 지움): 최신 장착 제어(`--car`, 고정 셀) 위에 `wheel_fasten_sim`의 `FastenController`를 붙였다. A 전륜 장착 → B 이동 → **후륜 장착과 전륜 너트 체결 병렬** → 후륜 이송 고정 → C 이동 → **C에서 재장전** → 후륜 너트 체결(AGENTS.md 공정 순서). 이동 뒤에는 AMR이 차체 위치를 재서 남은 오차만큼 덱을 보정한다(`car_align`, 5 µm 이하면 생략). `MOUNT_FIXED=1` seed 1·2 모두 바퀴 4개 mounted, 너트 20개 체결, 물리 99/113 s(실제 시간의 약 0.34배).
- 고친 원인 1: 이동 감속 때 차체가 리프트 패드 위에서 미끄러지는 양이 실행마다 0~0.10 mm 달랐고, 고정 셀은 티칭한 World 위치에 끼우므로 RR이 파일럿 끝 9 mm에서 걸렸다(seed 2) → `car_align`.
- 고친 원인 2: 이동 중 재장전이 새 너트(강체·관절)를 만들면, Fabric을 켠 상태라 PhysX가 낡은 차체 자세를 다시 읽어 차가 패드 위에서 142 mm 뒤로 튀었다 → 재장전을 C 도착 뒤로 옮김.
- 남은 현상: 가끔 한 로봇이 허브 앞 120 mm에서부터 밀어 넣는다(기대 이동 118 mm, `final5_s1` RL에도 있음). seed 2 RL은 이때 걸림으로 판정됐다가 재시도로 mounted.
- 실제 공정(AMR·레일·ROS2)은 OmniGraph 레일 셀(`omnigraph/`)에서 돈다. 예전 `cell_mount_run.py --process`(AMR A→B→C)는 2026-11-29에 지웠다.

셀은 바퀴 4개의 트레드 충돌체(각 545개) 때문에 물리 계산만으로 실제 시간의 약 0.9배가 걸린다.
그래서 모든 실행이 움직이는 물체 30개의 위치를 초당 30번 `replay.npz`에 기록하고, `--replay`는 물리 없이
벽시계에 맞춰 그 기록을 그린다. 결과(접촉·힘)는 계산 실행의 `summary.json`이 기준이다.

### 장면 USD

`wheel_mount_sim/scene/wheel_mount.usda`는 `run.py`가 만드는 장면을 그대로 내보낸 파일이다(시드 1: 바퀴·허브 각도 고정).
Isaac Sim에서 **File → Open**으로 열어 형상·충돌체·관절·재질을 확인할 수 있다. 로봇 동작(IK·힘 제어)은 `run.py`에만 있으므로,
파일을 열고 재생하면 로봇은 처음 자세를 유지한 채 물리만 돈다. 장면을 바꾼 뒤에는 다시 내보낸다.

```bash
~/isaacsim/python.sh wheel_mount_sim/run.py --export-usd wheel_mount_sim/scene/wheel_mount.usda   # 시드는 --seed
```

결과: `wheel_mount_sim/output/<시각>/` — `log.csv`(1/60 s), `summary.json`(이벤트·최대 접촉력), `wide.gif`·`hub.gif`.
판정 줄은 `EVENT ...`와 `RESULT ...`로 출력된다.

## 파일

| 경로 | 내용 |
|---|---|
| `params.py` | 모든 물리값과 근거(카탈로그/순정/문헌/계산/셀 모델/추정). `python3 params.py > PARAMS_table.md` |
| `PARAMS_table.md` | 위 표 |
| `scene.py` | 작업대, 허브 코너(서스펜션·베어링·파일럿·스터드·로터·캘리퍼), 휠하우스·펜더, 바퀴 장착면·배럴, 링 타이어, 로봇, 그리퍼 |
| `run.py` | 동작 순서: 측정 → 집기 → 들기 → 세우기 → 허브 축 진입 → 비전 정렬 → 힘 제어 삽입 → 놓기 → 후퇴 |
| `geom.py` | USD/PhysX 작성 도구 |
| `scene/wheel_mount.usda` | 장면을 내보낸 USD (Isaac Sim에서 열어 보기용, `--export-usd`로 다시 생성) |
| `tools/` | 에셋 받기, USD 구조 조사 도구 |
| `docs/troubleshooting/` | 트러블슈팅 기록과 이미지(노션 「트러블슈팅 → 장착로봇팔」 원본) |
| `cell_mount.py` | 조립 셀 라이브 물리에 장착로봇·장착 물리를 넣는 모듈 ([`docs/CELL_INTEGRATION.md`](docs/CELL_INTEGRATION.md)) |
| `mount_control.py` | **장착 제어 라이브러리**(코드는 `cn7_common/mount/`로 옮김, 이 파일은 호환용 연결. `cell_mount`, `cell_layout`, `params`, `scene`, `geom`도 같음. 티칭·설정·출력은 이 폴더에 남음): `CellEnv`(셀·PhysX·기록, OmniGraph용 붙이기 모드 포함)와 `MountSide`(로봇 1대, 단계별 동작). OmniGraph 레일 셀(`omnigraph/cell_runtime`)이 이 모듈을 직접 쓴다. 분리 직후 1단계와 이벤트까지 같음을 확인했고(TS-22), 그 뒤 집기·걸림 복구·레이저 정렬 수정이 들어감 |
| `cell_mount_ros2.py`, `cell_mount_ros2.sh` | 2단계: Isaac Sim 쪽 로봇 제어기(서보·240 Hz 힘 제어·그리퍼)와 가짜 AMR. ROS 2로 단계 명령을 받고 `/Parking`(B 도킹, 한 번)을 보냄 |
| `ros2_nodes/mount_sequencer.py` | ROS 2 순서 노드(시스템 Jazzy): `/Parking`을 받으면 바퀴마다 단계를 명령하고 `/Mount`로 결과를 냄 |
| `ros2_config.py` | 토픽 이름·메시지 형식(임시, 한 곳에 모음) |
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
