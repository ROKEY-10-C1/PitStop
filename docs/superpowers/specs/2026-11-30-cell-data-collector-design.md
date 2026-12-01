# 셀 실행 결과 DB 수집 (ROS2 + collector) — 설계

- 날짜: 2026-11-30
- 대상: `omnigraph/` 레일 셀(결과 발행), 새 collector 노드(관제 PC), 중앙 PostgreSQL(10.10.0.4, `cell`)
- 상태: 구현(2026-11-30, `collectors/`, 단순화: collector가 DB와 같은 PC라 임시 저장·재시도·delivered·스냅샷 표 없이 바로 씀). 4·5절의 outbox·`/cell/*`·스냅샷은 안 만든 원래 안. Isaac 시험 불가 기간 — collector는 Isaac 없이 가짜 메시지로 시험
- 관계: `docs/RUNTIME_STRATEGY.md` "데이터 수집 (DB)"를 이 문서 기준으로 고친다(7절)

## 1. 의도

시뮬을 많이 돌려 **실패 유형과 성공률을 통계로** 보고, **대시보드**에서도 확인한다(사용자). 지금은 로그 파일(`sim.log`, `seq.log`, `events.jsonl`)을 손으로 모아 분석했다(2026-11-29 `choongman/data/2026-11-29_rail_cell_B`). 이를 실행마다 자동으로 중앙 DB에 쌓는다.

## 2. 정한 것

| 항목 | 결정 | 누가 |
|---|---|---|
| ROS2 도메인 | **177 고정** (운영 collector·Bash 환경과 같게) | 사용자 |
| 셀 네임스페이스 | 붙이지 않음(여러 셀 동시 실행 때 명령이 섞이는 위험은 운영으로 피함) | 사용자("상관없어") |
| 수집 방식 | Isaac은 결과를 **ROS2 토픽으로 발행만**, 관제 PC의 **rclpy collector**가 구독해 DB에 씀 | 사용자("그렇게 해줘") |
| collector 저장 | 로컬 SQLite 임시 저장(outbox) → 1 s마다 묶어서 PostgreSQL, `ON CONFLICT DO NOTHING` | 내 판단 |
| 실행 조건 | 두 모드: `fixed`(공차 0, 지금 `fixed.json`) / `seeded`(seed마다 허브 공차·타이어 각도) — **기본 `seeded`** | 내 판단(사용자 답 없음, 바꿀 수 있음) |
| Isaac 안 저장 스레드 | 이번에는 만들지 않음(RUNTIME_STRATEGY의 원래 안). collector에 빠진 기록 확인을 넣어 대신함 | 사용자 선택에 따름 |

### 2.1 바뀜 (2026-11-30, 사용자: "10.10.0.2에서 오는 도메인 177로 들어오는 거 받으면 돼")

- 데이터를 보내는 곳은 운영 PC **10.10.0.2**(도메인 177, 레일 셀). collector와 중앙 DB는 이 PC(**10.10.0.4**)
- Isaac 쪽에 새 `/cell/*` 발행을 만들지 않는다. **지금 레일 셀이 이미 내는 토픽**에서 표를 만든다(4.1절). `/cell/*`(4절)는 나중에 오면 함께 받는 자리로 남긴다
- 그래서 `runs`의 seed·git_commit·config, `step_results.metrics`(압입 힘·거리 등)는 비게 된다(토픽에 없음)

## 3. 목표 / 비목표 / 실패로 볼 것

- 목표: 실행 1회 = `runs` 1줄 + 단계 결과 + 바퀴 결과 + 이벤트, 실패 때 스냅샷. 많이 돌리는 반복 실행기. 대시보드가 읽을 표와 조회
- 비목표: 연속 신호(관절·힘·라이다) 전체를 DB에 넣기(rosbag2 몫), 대시보드 화면 만들기(다음 문서), AMR 주행 ROS 전환, Isaac 밖 비전 데이터(나중에 같은 collector에 추가)
- 실패로 볼 것: 기록이 빠졌는데 모름 / 같은 실행이 두 번 들어감 / 실패한 단계가 통계에서 빠짐(성공만 기록) / 물리 루프가 느려짐

## 4. 메시지 (Isaac → collector)

모두 `std_msgs/String` JSON, 도메인 177, QoS reliable. 공통 키: `run_id`(uuid4, Play마다 새로), `host`, `sim_s`.

| 토픽 | 언제 | 내용 | QoS |
|---|---|---|---|
| `/cell/run` | Play 시작, 공정 끝(`charging`·설비 오류·중단) | `phase`(start/end), `mode`(fixed/seeded), `seed`, `git_commit`, `config_hash`, `config`(설정 JSON), `sim_hz`, `result`, `total_s`, `counts`(보낸 단계·바퀴·이벤트 줄 수) | reliable + transient local(depth 20) |
| `/cell/step_result` | 로봇 칸·캐리지·AMR 단계가 끝날 때(**done·fail·retry 모두**) | `vehicle`, `actor`(mount_left, fasten_right, rail_left, amr), `wheel`, `step`, `attempt`, `start_s`, `duration_s`, `result`, `fail_code`, `metrics` | reliable, depth 100 |
| `/cell/wheel_result` | 바퀴 판정(judge)·체결(tighten) 끝 | `vehicle`, `wheel`, `mounted`, `fastened`, `gap_mm`, `tilt_deg`, `radial_mm`, `seat_error_mm`, `retries`, `total_s` | reliable |
| `/cell/event` | 상태 변화·알람·인터록 거절(`fail:order` 등) | `seq`, `source`, `code`, `detail` | reliable |
| `/cell/failure_snapshot` | 단계 fail·jam 재시도 때만 | 스냅샷 메타 + `data_b64`(npz, 직전 2~3 s: 플랜지·휠 자세, F/T, 집게, 압입 s) | reliable, depth 5 |

- 단계 이름은 `cn7_common/contract.py`(장착 `prepare…judge`, 체결 `tighten`·`reload`, 장착 캐리지 `P+/P0:move`, AMR `docked`·`undocked`·`placed`·`charging`)를 그대로 쓴다. 체결 캐리지 F/R은 ROS 토픽 없이 plant가 옮긴다. 토픽 이름도 contract에 둔다
- `metrics` 예: insert → `travel_mm`, `expected_mm`, `f_axial_N`, `lateral_mm`, `tilt_deg`, `seated`; align → 레이저 횟수, `wheel_in_G_mm`, `jaws_mm`; tighten → `seat_error_mm`, `attached_nuts`, `nut_drift_mm`
- `fixed`/`seeded`: `seeded`면 `CELL_CONFIG`의 공차를 0으로 두지 않고 seed로 허브 공차·타이어 각도를 뽑는다. 어느 쪽인지와 실제 값(`config`)을 `/cell/run`에 싣는다

### 4.1 지금 토픽에서 만들기 (우선)

구독(도메인 177, `cn7_common/contract.py` 이름): 로봇 칸 6개의 `cmd`·`state`(장착·체결 좌우, 레일 좌우), `/amr/state`, `/amr/work_station`, `/wheel_cell/amr_release`, `/wheel_cell/events`, `/clock`.

| 표 | 만드는 규칙 |
|---|---|
| `runs` | 새 실행: collector가 처음 받은 메시지, 또는 `/clock`이 1 s 넘게 뒤로 감(Stop→Play). 끝: `/amr/state` `charging`(성공)·`fault`, 또는 다음 실행 시작(중단). `run_id`는 collector가 uuid4로 만듦, `host`는 실행 옵션(기본 `10.10.0.2`). 처음 받은 게 실행 시작(`/clock` 2 s 이내)이 아니면 `complete=false` |
| `step_results` | `cmd` `"FL:pick"`(레일 `"P+:move"`)을 받으면 대기(시작 = 그때 `/clock`), 같은 칸의 `state` `"<같은 cmd>:done"`·`":fail:<이유>"`가 오면 1줄(`busy`는 무시: 시퀀서가 다시 보냄). `attempt` = 그 실행에서 같은 (칸, cmd)의 순번. `actor` = 칸 이름(mount_left …, rail_left), 레일은 `wheel="-"`, `step="P+:move"` |
| `step_results` (AMR) | `/amr/state`가 바뀔 때 앞 상태 → 이 상태 구간 1줄, `actor=amr`, `wheel="-"`: `inbound`(picked→docked), `cell_work`(docked→undocked), `outbound`(undocked→placed), `return`(placed→charging), 그 밖은 `<앞>_to_<뒤>`. fault로 끝난 구간은 fail |
| `wheel_results` | 실행 끝에 바퀴마다 1줄: `mounted` = 그 바퀴 `judge`의 마지막 결과가 done, `fastened` = `tighten` done, `retries` = 그 바퀴 단계들의 attempt>1 수, `total_s` = 그 바퀴 첫 명령 ~ 마지막 답 |
| `events` | `/amr/state`, `/amr/work_station`(정차), `/wheel_cell/amr_release`, `/wheel_cell/events`, 짝 없는 state(응답만 옴), 거절(`fail:order` 등)을 순번 `seq`로 |

- 시퀀서가 끝나지 않고 다음 실행이 시작되면 앞 실행은 `result="aborted"`
- `/clock`을 못 받으면 시각은 collector 벽시계(그 실행 첫 메시지 기준)로 넣고 `runs.sim_hz=NULL`

### Isaac 쪽에서 만드는 곳 (나중, 선택)

- `omnigraph/cell_runtime/runtime.py`: 로봇 칸 명령(`request`)과 답(`update`/`finish`)을 모두 거치므로 여기서 `step_result`를 만든다(시작 시각, 시도 번호)
- 장착 측정값: `MountSide.event()`가 이미 내는 EVENT(force_insert_end, laser_aligned_* …)를 그 단계의 `metrics`로 붙인다
- 실패 스냅샷: 장착 칸에 링 버퍼(3 s × 240 Hz)를 두고 fail·jam 때 복사해 발행. 물리 루프는 큐에 넣기만, 발행은 그래프 노드
- 발행 노드: `build_cell_graph.py`의 기존 String 발행 노드 방식(`StationPub` 등)으로 5개 추가

## 5. collector

- 위치: `collectors/`(git 추적). `collector.py`(rclpy 노드), `schema.sql`, `outbox.py`(SQLite), `tests/`
- 실행: 관제 PC(10.10.0.4)에서 상시(systemd). `ROS_DOMAIN_ID=177`, 접속은 `CELL_DB_URL`(코드·README에 비밀번호를 적지 않음, `.env` 사용)
- 흐름: 구독 콜백 → JSON 검사 → outbox(SQLite, `sent=0`) → 1 s마다 또는 100줄마다 한 트랜잭션으로 PostgreSQL → 성공한 줄만 `sent=1`. DB가 끊기면 outbox에 쌓고 5 s 뒤 재시도. 보낸 줄은 7일 뒤 outbox에서 지움
- 중복: 모든 표에 기본 키, `INSERT … ON CONFLICT DO NOTHING`. 같은 메시지가 두 번 와도 한 줄
- 빠진 기록 확인: `/cell/run` end의 `counts`와 DB에 들어간 줄 수를 비교해 `runs.complete`(true/false)를 채운다. 대시보드는 complete=false인 실행을 표시
- 늦게 뜬 collector: `/cell/run`은 transient local이라 시작은 받지만, 그 전에 지나간 단계 결과는 놓친다 → complete=false로 남음(숨기지 않음)
- 스키마: 시작할 때 `CREATE TABLE IF NOT EXISTS` + `schema_version` 확인. 다르면 PostgreSQL 전송을 멈추고 outbox에만 쌓으며 알린다

### 표 (RUNTIME_STRATEGY 안에서 바꾼 점)

```sql
CREATE TABLE IF NOT EXISTS runs (
  run_id UUID PRIMARY KEY, host TEXT NOT NULL, started_at TIMESTAMPTZ, ended_at TIMESTAMPTZ,
  mode TEXT, seed BIGINT, git_commit TEXT, config_hash TEXT, config JSONB, sim_hz INTEGER,
  result TEXT, total_s REAL, counts JSONB, complete BOOLEAN);
CREATE TABLE IF NOT EXISTS step_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, actor TEXT, wheel TEXT, step TEXT, attempt SMALLINT,
  start_s REAL, duration_s REAL, result TEXT, fail_code TEXT, metrics JSONB,
  PRIMARY KEY (run_id, vehicle, actor, wheel, step, attempt));
CREATE TABLE IF NOT EXISTS wheel_results (
  run_id UUID REFERENCES runs, vehicle SMALLINT, wheel TEXT, mounted BOOLEAN, fastened BOOLEAN,
  gap_mm REAL, tilt_deg REAL, radial_mm REAL, seat_error_mm REAL, retries SMALLINT, total_s REAL,
  PRIMARY KEY (run_id, vehicle, wheel));
CREATE TABLE IF NOT EXISTS events (
  run_id UUID REFERENCES runs, seq INTEGER, sim_s REAL, source TEXT, code TEXT, detail TEXT,
  PRIMARY KEY (run_id, seq));
CREATE TABLE IF NOT EXISTS failure_snapshots (
  run_id UUID REFERENCES runs, vehicle SMALLINT, wheel TEXT, step TEXT, attempt SMALLINT,
  sim_s REAL, fail_code TEXT, hz INTEGER, signals JSONB, data BYTEA, bytes INTEGER,
  pinned BOOLEAN DEFAULT FALSE, deleted_at TIMESTAMPTZ,
  PRIMARY KEY (run_id, vehicle, wheel, step, attempt));
CREATE TABLE IF NOT EXISTS schema_version (version INTEGER);
```
- 바뀐 점: `runs`에 `ended_at`, `counts`, `complete`; `wheel_results`에 `radial_mm`, `seat_error_mm`(체결 결과); `pilot_engaged` 뺌(지금 코드에 없는 값). `vehicle`은 차 번호(지금은 1, 여러 대 처리 때 1~3)
- 계정: collector는 `cell_writer`(INSERT·CREATE 필요 → 첫 실행에 스키마 만들 권한 확인), 대시보드는 읽기 전용 계정(관제 PC에서 따로 만듦)

## 6. 많이 돌리기

- 반복 실행기 `omnigraph/run_batch.sh`(가칭): `--runs N --mode seeded|fixed --seed0 S`. 실행마다 헤드리스(`run.sh --until-placed` 또는 `charging`까지) + 시퀀서, seed = S + i, 끝나면 다음
- 1회 약 7~10분(Kit 시작 포함) → 시간당 6~8회. 한 Kit에서 Stop→Play 반복(시퀀서 `--loop`)으로 시작 시간을 줄이는 것은 다음 단계
- 시험 전 도메인 177의 `/clock` 발행자가 0개인지 확인하고, 끝나면 GUI·헤드리스를 끈다(2026-11-30에 남은 GUI 때문에 시험이 섞임)

## 7. 바꿀 파일 (예상)

- 새: `collectors/{collector.py, outbox.py, schema.sql, README.md, tests/}`, `omnigraph/run_batch.sh`
- `cn7_common/contract.py`: `/cell/*` 토픽 이름, 메시지 키
- `omnigraph/cell_runtime/runtime.py`(step_result·run), `mount.py`·`fasten.py`(metrics·wheel_result), `plant.py`(event), 장착 링 버퍼(`cn7_common/mount/side_insert.py` 근처)
- `omnigraph/build_cell_graph.py`: 발행 노드 5개, `mode`·`run_id` 설정
- 문서: `docs/RUNTIME_STRATEGY.md`(수집 방식 바꿈: collector 중심), `docs/DB_ACCESS.md`(collector 실행), `omnigraph/README.md`(토픽)

## 8. 시험

1. collector 순수 시험(Isaac·DB 없이): JSON 검사, outbox 쓰기·재시도, 중복, counts 비교 → complete
2. collector + 실제 PostgreSQL: 가짜 메시지(rclpy 발행 스크립트)로 run 1개를 흉내 내 표에 쌓이는지, 같은 메시지 두 번, DB 끊김 중 쌓였다가 올라가는지
3. Isaac(가능해지면): B 시작 한 대 → runs 1, step_results 약 60줄, wheel_results 4, complete=true. 일부러 실패(걸림) 실행 → fail·retry 줄과 스냅샷
4. 반복 실행기 N=5 → 성공률·실패 유형 조회

## 9. 남은 것 / 위험

- 운영(사용자): 다른 PC들이 계속 돌려 데이터가 들어온다 → collector와 표가 먼저 준비돼 있어야 하고(구현 순서 1번), 메시지 형식(4절)을 그쪽 발행 코드와 맞춰야 한다
- 도메인 177에서 셀을 돌리는 PC는 **하나**(사용자). 그래서 네임스페이스 없이도 로봇 명령이 섞이지 않는다. 시험용으로 다른 셀을 띄울 때는 다른 도메인을 쓰거나, 102에 남은 GUI·헤드리스가 없는지 먼저 확인한다(2026-11-30 남은 GUI로 시험이 섞임). PC를 늘리면 이 항목을 다시 본다
- collector가 꺼져 있던 실행은 기록이 없다(Isaac 안 저장 스레드를 두지 않음). complete 표시로 드러내기만 한다
- `cell_writer`에 CREATE 권한이 있는지 확인 필요
- 대시보드(통계 화면·실시간 화면)는 별도 설계: Grafana로 SQL 패널을 빨리 볼지, `control_center` 웹에 붙일지
