# 시스템 아키텍처와 실행 방식

2026-11-29 정리. 이후 셀 실행·ROS2·데이터 수집 작업은 이 문서의 방향을 따른다. 바꿀 때는 이 문서를 먼저 고친다.

근거: 과정 평가 지표(https://sonmiran9.oopy.io/3bd450ef-7c59-82a3-bfb7-0100deaa5f70). 평가는 개별 기술보다 시스템 통합을 본다.

## 1. 결론

- 셀은 **ROS2 기반 분산 구조**로 간다. Isaac Sim은 "공장 설비와 로봇 제어기" 역할만 하고, 공정 순서·주행 계획·비전·데이터 저장은 밖의 ROS2 노드가 맡는다.
- 실행 진입점은 같은 장면(OmniGraph 포함) 하나에 두 가지다. 둘 다 ROS2 송수신은 그래프의 C++ 노드가 맡는다(`spin_once` 없음).
  - **GUI Play**: 시연·수동 확인. Play/Stop 반복.
  - **헤드리스 런처**(`omnigraph/run_headless.py` 계획, [체결 로봇 설계](superpowers/specs/2026-11-29-omnigraph-fasten-robots-design.md)): 반복 실행, 시드, 정량 측정, 녹화.
- **ROS2는 항상 켠다.** 모드 차이는 명령을 누가 내리느냐다.
  - **통합 모드**: 외부 시퀀서·Nav2가 ROS2로 명령한다. 시연, 다중 PC 검증.
  - **검증 모드**: Isaac 안의 자동 순서(`AUTO`)가 진행하고 ROS2로는 발행만 한다. 명령 도착 타이밍이 물리 결과를 바꾸지 않으므로 같은 시드면 같은 결과다. 정밀도 회귀, 성공률 반복 측정.
- **제어 로직은 하나만 둔다.** 기준은 `omnigraph/cell_runtime/`(`plan.py`, `robots.py`, `amr.py`, 로봇 칸 `RobotSlot`)이다. `wheel_cell`의 standalone 루프에 따로 구현하지 않고, 필요한 로직은 이쪽으로 옮긴다.

## 1.1 시스템 아키텍처

```
┌─ PC1: Isaac PC (여러 대 가능) ──────────────────────────────────────────┐
│  scene/cell_scene.usda + OmniGraph                                      │
│  ① 설비(Plant): PhysX 240 Hz, 차체·휠·너트·컨베이어·도크 클램프          │
│  ② 장치 제어기: RobotSlot ×4 (mount_left/right, fasten_left/right),      │
│     AMR 제어(레인 추종 / cmd_vel 추종 + 정밀 도킹), 공급 라인            │
│     - 안전 인터록은 여기서도 확인 (외부 허가가 와도 조건이 안 되면 대기) │
│  ③ ROS2 브리지 (C++ OmniGraph 노드)                                     │
│     발행: /clock /tf /odom /scan /camera/*  상태·결과 토픽               │
│     수신: 로봇 cmd, /cmd_vel, /wheel_cell/amr_release                    │
│  ④ 기록 writer (백그라운드 스레드: 로컬 SQLite 임시 저장 → 중앙 DB 전송)  │
└──────────────────────────────┬──────────────────────────────────────────┘
                     ROS2 (DOMAIN 102, use_sim_time)
          ┌────────────────────┼─────────────────────┐
┌─ PC2: 공정 제어 ─────┐ ┌─ PC3: 인식 ─────────┐ ┌─ PC4: 데이터·관제 ─────────┐
│ ⑤ 셀 시퀀서          │ │ ⑦ 비전 노드         │ │ ⑨ 중앙 PostgreSQL          │
│   (공정 순서·허가)   │ │   카메라 → 검출     │ │ ⑧ 대시보드·분석 (DB 읽기)  │
│ ⑥ Nav2 (자유 주행 시)│ │   → 픽업 좌표·정렬  │ │   rosbag2, collector(선택) │
└──────────────────────┘ └─────────────────────┘ └────────────────────────────┘
```

④ → ⑨는 ROS2가 아니라 DB 연결(TCP 5432)이다. PC는 역할 기준이다. PC가 부족하면 ⑤~⑨를 한두 대에 몰아도 구조는 같다. GPU를 쓰는 ①과 ⑦은 가능하면 나눈다.

### 층별 책임

| 층 | 담당 | 하지 않는 것 |
|---|---|---|
| ① 설비 | 물리, 접촉, 센서 원값 | 판단 |
| ② 장치 제어기 | 단계 하나(`FL:pick`, `FL:tighten`)를 끝까지 수행하고 done/fail 보고. 장치 단위 안전 인터록 | 다음에 무엇을 할지 정하기 |
| ③ 브리지 | 토픽 ↔ 그래프 값 변환 | 로직 |
| ⑤ 시퀀서 | 공정 순서([공정 시나리오](PROCESS_SCENARIO.md)), 출발 허가, 실패 시 재시도·중단 결정 | 물리·IK 계산 |
| ⑥ Nav2 | 정차점 근처까지 경로·회피 | mm 단위 도킹 (②의 도킹 제어기가 함) |
| ⑦ 비전 | 검출 결과(타이어 위치·각도, 허브 위상)를 토픽으로 | 로봇 직접 구동 |
| ④ 기록 writer | 단계 결과·이벤트·바퀴 결과·실패 스냅샷을 로컬에 먼저 쓰고 중앙 DB로 전송 | 물리 루프를 기다리게 하기 |
| ⑨ 중앙 DB | 모든 Isaac PC의 기록을 한곳에 보관, 대시보드·분석의 원본 | 제어에 끼어들기 |

### 인터페이스 규칙
- 토픽 이름과 메시지 형식은 한 곳에서 정의한다. 지금은 `wheel_mount_sim/ros2_config.py`(장착)와 `omnigraph/README.md`(셀)로 나뉘어 있다. 셀 전체 계약 파일 하나로 합치고, Isaac 쪽과 ROS2 노드가 같이 읽는다.
- 로봇 단계 명령은 지금 형식(`<wheel>:<step>` → `<wheel>:<step>:done|fail:<r>|busy`)을 유지한다. 형식이 굳으면 ROS2 action(목표·피드백·취소)으로 옮기는 것을 검토한다.
- 단계가 끝날 때 ②가 `/cell/step_result`(JSON: `run_id`, `seed`, `sim_time`, actor, wheel, step, attempt, result, fail_code, metrics)를 1번 발행한다. 상태 토픽(done/fail)은 제어용, step_result는 기록용으로 나눈다.
- 시간은 모두 `/clock` 기준 sim time. DB의 `started_at`만 벽시계 시간이다.
- 다중 PC: 같은 `ROS_DOMAIN_ID`(102). 멀티캐스트가 막힌 망이면 DDS 피어를 유니캐스트로 지정한다.

### 장애 대응
- 시퀀서나 Nav2가 죽어도 ②는 진행 중 단계를 안전하게 끝내거나 멈춘다. `cmd_vel`은 0.5 s 타임아웃 뒤 정지한다.
- 기록은 Isaac 안의 writer가 하므로 외부 노드가 죽어도 결과는 남는다. 중앙 DB가 끊겨도 로컬 임시 저장소에 쌓였다가 다시 연결되면 올라간다. 종료할 때 writer 큐를 다 비우고 닫는다.

## 2. 평가 항목과 담당 방식

| 평가 항목 | 배점 | 담당 |
|---|---|---|
| ROS2 연동 (clock, 이미지, tf), Play/Stop 반복 재현성 | 10 | OmniGraph C++ 브리지 노드, GUI Play |
| 다중 PC ROS2 통신, 2대 이상 로봇 조율, 외부 이벤트 대응, 랜덤 스폰 | 35 | OmniGraph ROS2 노드 + 외부 PC 노드. 랜덤 스폰은 시드로 제어 |
| 성공률·소요 시간 정량 측정, 실패 원인·한계 분석 | 35에 포함 | 헤드리스 검증 모드 반복 실행 + 기록 writer |
| `git clone`과 README만으로 재현, 절대 경로 없음 | 20 | 헤드리스 런처 한 줄 실행, 상대 경로 |
| 챌린지 (데이터 분석, ML, 성능 개선 리포트) | 5 | 반복 실행 + DB 분석 |
| AI 비전 (감지 결과가 동작에 반영) | 10 | ⑦ 비전 노드. **미정.** 현재 장착은 고정 셀·비전 없음 기준이라 따로 계획해야 한다 |
| 최종 영상 | 발표 | Standalone `--record` (`wheel_cell/launch.py`) |

정량 기준은 [장착 목표](../wheel_mount_sim/docs/GOALS.md)의 지표(바퀴 1개 ≤ 25 s, 첫 시도 성공률 등)를 그대로 쓴다.

## 3. 구현 규칙

### Standalone (검증·측정)
- 물리 스텝은 스크립트가 직접 돌린다(`SimulationContext`/`World`). 물리를 여러 번 스텝하고 렌더는 N스텝에 한 번 한다. 검증 실행은 렌더를 끄고, 녹화할 때만 렌더 주기를 영상 fps에 맞춘다. 지금 `wheel_cell/play.py`는 timeline + `app.update()` 구조라 렌더에 물리가 묶여 있다.
- 한 프로세스에서 반복 실행한다(`--runs N`). 무대는 한 번만 열고, 실행마다 live 레이어를 비운 뒤 셀을 다시 만든다.
- 실행마다 결과 JSON 한 줄을 남긴다: `run_id`, `seed`, `config_hash`, `git_commit`, 바퀴별 결과·간격·기울기·단계별 시간·재시도·실패 유형.
- 고장 주입(타이어 각도·위치, 정렬 오프셋, 마찰 범위, 공급 지연)은 `--config` JSON으로 넣는다.
- Isaac Sim은 한 번에 하나만 돌린다. 두 개를 동시에 돌리면 결과가 달라진다(GOALS.md 4.3). `wheel_cell/regress.py`의 기본 병렬 4개는 1개로 바꾸거나 한 프로세스 순차 실행으로 대체한다.
- 장착 정밀도 회귀 시험은 ROS 없이 돌린다. ROS·Nav2가 끼면 같은 시드에서도 결과가 달라진다.

### OmniGraph·ROS2 (시연·통합)
- 센서 발행(`/clock`, `/tf`, `/odom`, 카메라, 라이다)은 OmniGraph ROS2 브리지 노드(C++)가 맡는다. Python에서 직접 만들어 보내지 않는다.
- Python에서 ROS2를 받을 때는 메인 루프의 `spin_once`를 쓰지 않는다. 메시지가 많아지면 큐가 밀린다. 별도 스레드에서 `executor.spin()`을 돌리고 콜백은 최신 값만 저장한다. USD·PhysX는 메인(물리) 스레드에서만 바꾼다.
- `cmd_vel` 같은 명령에는 타임아웃을 둔다(예: 0.5 s 동안 새 값이 없으면 정지).
- 모든 노드는 `use_sim_time: true`로 띄우고, 시계는 Isaac의 `/clock`을 쓴다.
- ROS2 브리지는 필요한 실행에서만 켠다.

### AMR 주행
- 지금은 고정 레인 추종이다. Nav2 MPPI는 시험에서 레인을 벗어나 차를 돌린 적이 있다([공정 시나리오](PROCESS_SCENARIO.md)).
- 자유 주행(장애물 회피)을 넣을 때:
  - 역할을 나눈다. Nav2로 정차점 근처까지 가고, 별도 도킹 제어기(레인 추종이나 opennav_docking 류)로 mm 단위 정렬을 한 뒤 클램프를 닫는다. 허브 정렬은 AMR 책임이다(AGENTS.md).
  - footprint는 적재 여부에 따라 바꾼다. 차체를 실으면 AMR보다 훨씬 크다.
  - 라이다는 수와 해상도를 줄이고 주파수를 10 Hz 정도로 낮춘다. RTX 라이다는 GPU 비용이 크다.
  - Nav2와 시퀀서는 가능하면 Isaac과 다른 PC에서 돌린다.

### 데이터 수집 (DB) — 중앙 PostgreSQL
- **2026-11-30 바뀜:** 수집은 관제 PC(10.10.0.4)의 collector 노드가 맡는다. 운영 셀 PC(10.10.0.2)가 도메인 102로 내는 레일 셀 토픽(로봇 cmd·state, AMR 상태, `/clock`)에서 실행·단계·바퀴 결과를 만든다. Isaac 안 저장 스레드는 만들지 않았다. 설계 [2026-11-30-cell-data-collector-design](superpowers/specs/2026-11-30-cell-data-collector-design.md), 코드 [collectors](../collectors/README.md). 아래 내용 중 표 열·저장 경로는 그 설계가 우선한다.
- DB는 **관제 PC(⑨)의 PostgreSQL 하나**로 중앙 관리한다. 모든 Isaac PC가 같은 DB에 쓴다.
- **물리 루프에서 DB에 직접 쓰지 않는다.** 물리 루프는 큐에 넣기만 하고, Isaac 안의 백그라운드 writer 스레드가 쓴다. 별도 collector 프로세스는 두지 않는다.
- collector 노드(토픽을 구독해 저장하는 별도 프로세스)는 Isaac 밖 노드(비전, 시퀀서 판단)의 데이터도 같은 DB에 모아야 할 때 추가한다. 이때도 같은 중앙 DB에 쓴다.
- 토픽 종류:
  - 이벤트: 상태가 바뀔 때만, QoS reliable
  - 측정값: 단계가 끝날 때 1번
  - 연속 신호(관절, F/T, 포즈): DB에 넣지 않는다. 실패 때만 스냅샷으로 남기고, 전체가 필요하면 rosbag2
- 메시지 공통 키: `run_id`, `seed`, `config_hash`, `git_commit`, `sim_time`. 처음에는 `std_msgs/String` JSON으로 보내고, 형식이 굳으면 커스텀 msg로 바꾼다.
- `scene/production.sqlite3`는 `build.py`가 만드는 **키프레임 계획 이벤트**다. 실제 물리 실행 결과 DB와 섞지 않는다.

### DB 설계 (단계별 저장)
매 프레임을 저장하지 않는다. **단계가 끝날 때 요약 1줄**을 남기고, 연속 신호는 **실패했을 때만** 직전 2~3 s를 남긴다.

| 무엇을 | 언제 | 테이블 |
|---|---|---|
| 실행 정보 (PC, 시드, 설정, 커밋) | 실행 시작·끝 | `runs` |
| 단계 결과 (시간, 성공·실패, 핵심 측정값) | 단계가 끝날 때 1줄. **성공·실패 모두** | `step_results` |
| 바퀴 최종 결과 (간격, 기울기, 체결 여부) | 바퀴 공정이 끝날 때 1줄 | `wheel_results` |
| 상태 변화, 알람, 인터록 | 바뀔 때만 | `events` |
| 연속 신호 (힘, 관절, 포즈) | **실패(fail·retry) 때만**, 직전 2~3 s | `failure_snapshots` (BYTEA) |

성공률·실패 유형 통계는 `step_results`·`wheel_results`로 낸다. 실패 원인을 깊게 볼 때만 `failure_snapshots`를 같은 키(`run_id`, vehicle, wheel, step, attempt)로 찾는다.

단계 이름:
- 장착: `approach`, `grip`, `lift`, `pull_in`, `upright`, `align`, `insert`, `release`, `retract`, `return` (GOALS.md 셀 단계표)
- 체결: [체결 README](../map_fasten/README.md)의 STEP
- AMR: `pick_buffer`, `travel`, `dock_A/B/C`, `undock`, `place_buffer`

```sql
-- 중앙 PostgreSQL
CREATE TABLE IF NOT EXISTS runs (
  run_id UUID PRIMARY KEY, host TEXT NOT NULL, started_at TIMESTAMPTZ, mode TEXT,  -- integration / verify
  git_commit TEXT, config_hash TEXT, config JSONB, seed BIGINT, sim_hz INTEGER,
  result TEXT, total_s REAL);

CREATE TABLE IF NOT EXISTS step_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, actor TEXT,   -- mount_left, fasten_right, amr
  wheel TEXT, step TEXT, attempt SMALLINT,                     -- 재시도면 2, 3...
  start_s REAL, duration_s REAL, result TEXT,                  -- done / fail / retry
  fail_code TEXT, metrics JSONB,                               -- 단계별 측정값
  PRIMARY KEY (run_id, vehicle, actor, wheel, step, attempt));

CREATE TABLE IF NOT EXISTS wheel_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, wheel TEXT, mounted BOOLEAN, fastened BOOLEAN,
  gap_mm REAL, tilt_deg REAL, pilot_engaged BOOLEAN, retries SMALLINT, total_s REAL,
  PRIMARY KEY (run_id, vehicle, wheel));

CREATE TABLE IF NOT EXISTS events (
  run_id UUID REFERENCES runs, seq INTEGER, sim_s REAL, source TEXT, code TEXT, detail TEXT,
  PRIMARY KEY (run_id, seq));

CREATE TABLE IF NOT EXISTS failure_snapshots (
  run_id UUID REFERENCES runs, vehicle SMALLINT, wheel TEXT, step TEXT, attempt SMALLINT,
  sim_s REAL, fail_code TEXT, hz INTEGER, signals JSONB,       -- 신호 이름·단위
  data BYTEA, bytes INTEGER,                                   -- 직전 2~3 s 신호 (npz 바이트)
  pinned BOOLEAN DEFAULT FALSE, deleted_at TIMESTAMPTZ,
  PRIMARY KEY (run_id, vehicle, wheel, step, attempt));

CREATE TABLE IF NOT EXISTS schema_version (version INTEGER);
```

- `run_id`는 Isaac PC에서 `uuid4()`로 만든다. 여러 PC가 동시에 써도 겹치지 않는다. `host`로 PC별 차이(GPU, 버전)를 비교한다.
- 모든 테이블에 기본 키가 있어 같은 행을 두 번 보내도 `INSERT ... ON CONFLICT DO NOTHING`으로 중복이 생기지 않는다. 재전송이 안전하다.
- `metrics`는 단계마다 측정값이 달라 JSONB로 둔다(align: 중심 mm·위상 °·기울기 °, insert: 힘 N·간격 mm). `metrics->>'gap_mm'`로 조회하고, 자주 쓰는 값은 나중에 컬럼으로 올린다.
- 양: 차 1대에 약 100줄, 600회에 약 6만 줄. 스냅샷은 실패 1건에 약 150 KB.
- 조회 예:

```sql
-- 단계별 평균 시간 (25 s 목표를 어디서 넘는가)
SELECT step, AVG(duration_s) FROM step_results WHERE actor LIKE 'mount%' GROUP BY step;
-- 설정별 성공률
SELECT r.config_hash, AVG(w.mounted::int) FROM wheel_results w JOIN runs r USING(run_id) GROUP BY 1;
-- 실패 유형 분포
SELECT step, fail_code, COUNT(*) FROM step_results WHERE result <> 'done' GROUP BY 1,2;
-- PC별 공정 시간 비교
SELECT r.host, AVG(w.total_s) FROM wheel_results w JOIN runs r USING(run_id) GROUP BY 1;
```

### 중앙 DB 서버 (관제 PC)
- PostgreSQL 16을 Docker로 띄운다. 설정 파일(`compose.yaml`)은 저장소에 두고, 비밀번호는 저장소에 넣지 않는다(`.env`, `.gitignore`).
- 같은 망의 Isaac PC만 5432 포트에 접속하게 막는다(`pg_hba.conf` 또는 방화벽에서 사설 대역만 허용).
- 계정은 둘로 나눈다. Isaac writer용(INSERT만), 대시보드·분석용(SELECT만).
- 접속 정보는 환경변수 `CELL_DB_URL`(예: `postgresql://cell_writer@<관제PC>:5432/cell`)로 준다. 코드와 README에는 주소·비밀번호를 적지 않는다.
- 스키마는 writer가 시작할 때 `CREATE TABLE IF NOT EXISTS`로 맞추고 `schema_version`을 확인한다. 버전이 다르면 전송을 멈추고 알린다(로컬 임시 저장은 계속).
- 백업은 관제 PC에서 하루 1번 `pg_dump`.

### 저장 경로 (Isaac 안 비동기 writer, 로컬 임시 저장 → 중앙 전송)
```
메인 스레드 (물리 루프)             writer 스레드 (1개)
  단계 끝 → queue.put(행)   ──▶   ① 로컬 outbox.sqlite3에 기록 (sent=0)
  실패 → queue.put(스냅샷)  ──▶   ② 중앙 PostgreSQL로 묶어서 전송
  (넣고 바로 다음 스텝)            ③ 성공한 행만 sent=1
                                   연결 실패 → 로컬에 계속 쌓고, 몇 초 뒤 재시도
```
- 로컬 임시 저장소(`$CELL_DATA_DIR/outbox.sqlite3`, 기본 `data/`)를 먼저 쓰고 중앙으로 보낸다. 중앙 DB나 네트워크가 끊겨도 기록이 사라지지 않고, 다시 연결되면 밀린 것부터 올라간다.
- 전송된 행은 로컬에서 7일 뒤 지운다. 실패 스냅샷 BLOB도 전송 뒤 로컬에서 지운다.
- 제어 코드는 결과 sink 인터페이스(`sink.step_done(...)` 등)만 부른다. 저장 방식이 바뀌어도 제어 코드는 바뀌지 않는다. `/cell/step_result` 발행은 모니터링·외부 노드용으로 함께 한다.
- 중앙 DB 없이 혼자 돌릴 때(`CELL_DB_URL` 없음)는 로컬 outbox에만 쌓인다. 나중에 접속 정보를 주고 실행하면 밀린 것이 올라간다.
- writer 스레드 구현 규칙:
  - 스레드는 하나만 둔다(물리 메인 스레드 + writer 1개). 로컬 SQLite와 중앙 연결 모두 이 스레드가 다룬다.
  - 메인 스레드는 `queue.put()`만 한다. `asyncio`는 쓰지 않는다(Kit 이벤트 루프와 충돌). 별도 프로세스도 두지 않는다.
  - 큐에 넣기 전에 배열을 복사한다(`np.array(buf, copy=True)`). 링 버퍼를 그대로 넘기면 메인 스레드가 덮어쓴다.
  - writer 스레드에서는 USD·PhysX를 건드리지 않는다. 필요한 값은 메인 스레드가 꺼내서 넘긴다.
  - SQLite·PostgreSQL 연결은 writer 스레드 안에서 연다. 로컬 SQLite는 `PRAGMA journal_mode=WAL`.
  - 중앙 전송은 묶어서 한다(쌓인 행을 한 트랜잭션으로, 1 s마다 또는 큐가 비었을 때). 연결 시간 제한을 짧게(예: 3 s) 두어 writer가 오래 막히지 않게 한다.
  - PostgreSQL 드라이버(`psycopg`)는 Isaac Python(3.11)에 설치한다. 설치 방법은 README에 적는다.
  - Stop·종료 때 `close()`로 종료 신호를 넣고 `join()`한다. 데몬 스레드라 그냥 끝내면 큐에 남은 기록이 사라진다. 종료 때 중앙 전송이 안 끝나도 로컬 outbox에는 남는다.

### 실패 스냅샷 관리
- 스냅샷은 파일이 아니라 중앙 DB의 `failure_snapshots.data`(BYTEA)로 저장한다. 하나가 약 150 KB(240 Hz × 3 s × 신호 약 50개, npz 압축 전)라 DB에 넣어도 부담이 없고, 메타와 데이터가 한 트랜잭션으로 들어가 반쪽 파일·고아 파일·경로 문제가 없다.
- 보관 규칙 (관제 PC의 정리 스크립트 하나로 적용):
  - `(step, fail_code)`마다 최근 20개만 데이터를 남긴다.
  - 30일 지난 데이터는 지운다.
  - 보고서·트러블슈팅에 쓴 것은 `pinned=TRUE`로 두고 지우지 않는다.
  - 지울 때 행은 남기고 `data=NULL`, `deleted_at`만 채운다. 실패 통계는 유지한다.
- 파일로 두는 예외: rosbag2(mcap), 녹화 영상처럼 원래 파일 형식이거나 수백 MB인 것. 이런 것만 파일로 두고 DB에는 경로를 넣는다. 녹화 영상은 실패 때 자동으로 남기지 않고 `--record` 실행에서만 만든다.

### 끄는 것 (성능)
- 현재 공정 시뮬레이션·데이터 수집에는 Nav2·RViz가 필요 없다.
- 쓰지 않는 센서 prim은 비활성화한다.
- 렌더 품질은 검증 시 headless, 영상 촬영 시에만 `high`/`cinematic`.

## 4. 할 일 (순서)

1. `wheel_cell`(standalone)과 `omnigraph/cell_runtime`의 로직이 어디서 겹치는지 비교하고, 공용 모듈로 합칠 범위를 정한다.
2. Standalone에 물리 직접 스텝, `--runs N`, 결과 JSON 출력을 붙인다.
3. 랜덤 스폰(타이어 각도·위치)과 고장 주입을 시드와 `--config`로 제어한다.
4. 관제 PC에 PostgreSQL(Docker)을 띄우고, 결과 sink와 백그라운드 writer(로컬 outbox → 중앙 전송)를 만든다. collector는 외부 노드 데이터가 필요해질 때 추가한다.
5. README에 두 실행 경로(시연: Play / 검증: headless 반복)를 상대 경로로 적는다.
6. AI 비전 항목 계획을 세운다.
