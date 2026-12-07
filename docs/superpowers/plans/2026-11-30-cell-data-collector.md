# 셀 결과 collector 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **2026-11-30 단순화(사용자):** 실제 구현은 `collectors/`(derive·db·collector·fake_run). collector가 DB와 같은 PC라 Task 2~4(outbox·sink·flusher)는 만들지 않고 바로 쓴다. 아래는 원래 계획 기록.

**Goal:** ROS2 도메인 102(운영 PC 10.10.0.2)의 레일 셀 토픽(로봇 명령·상태, AGV 상태, `/clock`)을 구독해 실행·단계·바퀴 결과를 만들고, 로컬 임시 저장(SQLite)을 거쳐 중앙 PostgreSQL(`cell`)에 빠짐·중복 없이 쌓는 collector를 만든다.

**Architecture:** 순수 부분(메시지 검사 `messages.py`, 임시 저장 `outbox.py`, 전송 반복 `flusher.py`)과 바깥 연결(PostgreSQL `sink.py`, rclpy 노드 `collector.py`)을 나눈다. 순수 부분은 ROS·DB 없이 시험하고, sink는 실제 DB의 시험용 스키마에서 시험한다. 노드는 콜백에서 outbox에 넣기만 하고 1 s 타이머가 flusher를 돌린다.

**Tech Stack:** Python 3.12(시스템 ROS 2 Jazzy), rclpy, sqlite3(표준), psycopg 3(`psycopg[binary]`), pytest

**Spec:** `docs/superpowers/specs/2026-11-30-cell-data-collector-design.md` (4·5·8절)

## Global Constraints

- 접속 정보는 환경 변수 `CELL_DB_URL`로만 받는다. 코드·README·시험에 주소·비밀번호를 적지 않는다(`.env`는 커밋 제외)
- 운영 도메인 `ROS_DOMAIN_ID=102`. 내 시험은 102를 쓰지 않는다(시험 도메인 117)
- 이 PC에서는 프로젝트 코드를 실행하지 않는다. 시험은 Isaac PC 10.10.0.1의 사본 `~/cn7_build_claude`에서 `python3 -m pytest …`(시스템 ROS 2 Jazzy 환경, `source /opt/ros/jazzy/setup.bash`)
- 토픽 이름·메시지 키는 `cn7_common/contract.py`에 둔다(순수 파이썬, Isaac 없이 import)
- 모든 표 기본 키 + `INSERT … ON CONFLICT DO NOTHING`. 예외: `runs`는 start 뒤 end가 오므로 end 값만 갱신(`ON CONFLICT (run_id) DO UPDATE`)
- 스키마 버전 `SCHEMA_VERSION = 1`. DB의 `schema_version`이 다르면 전송을 멈추고 outbox에만 쌓는다
- 단계 결과는 done·fail·retry 모두 저장. 바퀴가 없는 행위자(AGV, 캐리지)의 `wheel`은 `"-"`
- 커밋 메시지 `feat:`/`fix:`/`docs:` + 한국어 문장, main에 직접

## Review Focus

1. 형식이 틀린 명령·상태 문자열이 와도 collector가 죽지 않고 이벤트로 남긴다 → Task 1 `test_garbage_text_does_not_raise`, Task 4 `test_tick_skips_bad_row`
2. 같은 메시지가 두 번 와도 DB에 한 줄 → Task 2 `test_add_same_row_twice`, Task 3 `test_write_twice_one_row`
3. DB가 한동안 끊겨도 outbox에 쌓였다가 다시 연결되면 순서대로 올라간다 → Task 4 `test_tick_db_down_then_up`
4. collector가 실행 중간에 켜지면 그 실행은 `complete=false`로 드러난다(숨기지 않음) → Task 1 `test_joined_mid_run_incomplete`
5. collector를 다시 켜면 못 보낸 outbox를 이어서 보낸다 → Task 2 `test_pending_survives_reopen`

---

## 파일 구조

```
collectors/
  __init__.py
  schema.sql        표 6개 + schema_version (설계 5절 SQL 그대로)
  messages.py       parse(topic, text) -> Row, BadMessage
  outbox.py         Outbox(path): SQLite 임시 저장
  sink.py           PgSink(url, schema): PostgreSQL 쓰기, 스키마 확인, complete 갱신
  flusher.py        Flusher(outbox, sink): 1회 전송(tick), 재시도 간격
  collector.py      rclpy 노드: 구독 → outbox, 타이머 → flusher
  fake_run.py       시험용: 가짜 실행 1회를 발행
  README.md         실행법, systemd 예시
  tests/
    test_messages.py  test_outbox.py  test_flusher.py  test_sink.py
cn7_common/contract.py   CELL_TOPICS 추가
```

---

### Task 1: 지금 토픽에서 표 줄 만들기 (derive) — 2026-11-30 바뀜(설계 2.1·4.1절)

**Files:**
- Create: `collectors/__init__.py`, `collectors/schema.sql`, `collectors/rows.py`, `collectors/derive.py`, `collectors/tests/test_derive.py`
- Modify: 없음 (토픽 이름은 `cn7_common.contract.robot_slots()`를 씀)

**Interfaces:**
- Produces:
  - `rows.Row` = `NamedTuple(table: str, key: tuple, values: dict)`, `rows.TABLE_KEYS: dict[str, tuple[str, ...]]`(schema.sql 기본 키와 같은 순서), `rows.row(table: str, values: dict) -> Row`(키는 TABLE_KEYS로 values에서 뽑음)
  - `derive.Deriver(host: str = "10.10.0.2", new_id=uuid.uuid4)`
  - `Deriver.topics() -> list[str]` — 구독할 토픽(앞에 `/`): 로봇 칸 cmd·state 12개 + `/amr/state`, `/amr/work_station`, `/wheel_cell/amr_release`, `/wheel_cell/events`
  - `Deriver.on_clock(sim_s: float, wall: float) -> list[Row]` — 1 s 넘게 뒤로 가면 앞 실행을 `aborted`로 끝낸 줄들(runs end + wheel_results) 반환하고 새 실행 대기
  - `Deriver.on_message(topic: str, text: str, wall: float) -> list[Row]` — 실행이 없으면 먼저 `runs` start 줄을 만든다(첫 메시지 시각이 sim 2 s 넘으면 `complete=False`)
  - `Deriver.close(wall: float) -> list[Row]` — 진행 중 실행을 `aborted`로 끝냄
  - `runs` start 값: `run_id, host, started_at`(wall→UTC), `mode=None`, `sim_hz=None`; end 값: `ended_at, result`(charging→`"ok"`, fault→`"fault"`, 그 밖→`"aborted"`), `total_s`, `counts`(그 실행에서 만든 step/wheel/event 줄 수), `complete`

- [ ] **Step 1: 실패하는 시험 작성** (`tests/test_derive.py`, 도우미 `feed(d, seq)`: `[(t, topic, text)]`를 차례로 넣고 Row를 모음, `/clock`은 `("clock", t)`)

```python
def test_cmd_state_pair_makes_step():
    d = Deriver(new_id=lambda: RUN); rows = feed(d, [("clock", 0.1), (1.0, "/mount_robot/left/cmd", "FL:pick"),
        ("clock", 4.3), (4.3, "/mount_robot/left/state", "FL:pick:done")])
    st = only(rows, "step_results"); assert st.key == (RUN, 1, "mount_left", "FL", "pick", 1)
    assert st.values["start_s"] == 0.1 and round(st.values["duration_s"], 1) == 4.2 and st.values["result"] == "done"
def test_fail_reason_and_retry_attempt():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/cmd", "FL:insert"),
        (2, "/mount_robot/left/state", "FL:insert:fail:jam"), (3, "/mount_robot/left/cmd", "FL:insert"),
        (4, "/mount_robot/left/state", "FL:insert:done")])
    a, b = [r for r in rows if r.table == "step_results"]
    assert (a.key[-1], a.values["result"], a.values["fail_code"]) == (1, "fail", "jam") and b.key[-1] == 2
def test_busy_ignored_and_rail_wheel_dash():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/rail/left/cmd", "P+:move"),
        (1.1, "/rail/left/state", "P+:move:busy"), (6, "/rail/left/state", "P+:move:done")])
    st = only(rows, "step_results"); assert st.key == (RUN, 1, "rail_left", "-", "P+:move", 1)
def test_charging_ends_run_with_wheel_results():
    seq = [("clock", .5)] + [x for w, side in (("FL", "left"), ("FR", "right")) for x in (
        (1, f"/mount_robot/{side}/cmd", f"{w}:judge"), (2, f"/mount_robot/{side}/state", f"{w}:judge:done"),
        (3, f"/fasten_robot/{side}/cmd", f"{w}:tighten"), (4, f"/fasten_robot/{side}/state", f"{w}:tighten:done"))]
    rows = feed(Deriver(new_id=lambda: RUN), seq + [(9, "/amr/state", "charging")])
    end = [r for r in rows if r.table == "runs"][-1]; wheels = {r.key[2]: r for r in rows if r.table == "wheel_results"}
    assert end.values["result"] == "ok" and end.values["complete"] is True
    assert wheels["FL"].values["mounted"] and wheels["FL"].values["fastened"] and set(wheels) == {"FL", "FR"}
    assert end.values["counts"] == {"step_results": 4, "wheel_results": 2, "events": 1}
def test_clock_reset_aborts_and_starts_new():
    ids = iter([RUN, RUN2]); d = Deriver(new_id=lambda: next(ids))
    rows = feed(d, [("clock", 1.), (1, "/mount_robot/left/cmd", "FL:pick"), ("clock", 50.), ("clock", .2),
        (.3, "/mount_robot/left/cmd", "FL:prepare")])
    runs = [r for r in rows if r.table == "runs"]
    assert [r.key[0] for r in runs] == [RUN, RUN, RUN2] and runs[1].values["result"] == "aborted"
def test_joined_mid_run_incomplete():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 80.), (80, "/mount_robot/left/cmd", "RL:pick")])
    assert [r for r in rows if r.table == "runs"][0].values["complete"] is False
def test_reject_and_orphan_state_become_events():
    rows = feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/state", "FL:release:fail:order"),
        (2, "/amr/state", "docked"), (3, "/wheel_cell/events", '{"code": "seated", "corner": "FL"}')])
    ev = [r for r in rows if r.table == "events"]; assert [r.values["code"] for r in ev][:2] == ["orphan_state", "docked"]
    assert [r.key[1] for r in ev] == [1, 2, 3]
def test_garbage_text_does_not_raise():
    feed(Deriver(new_id=lambda: RUN), [("clock", 1.), (1, "/mount_robot/left/state", ""), (2, "/mount_robot/left/cmd", ":::"),
        (3, "/rail/left/state", "P9:fly:done")])          # 예외 없이 지나가야 함
def test_topics_cover_all_slots():
    t = Deriver().topics(); assert "/mount_robot/left/cmd" in t and "/rail/right/state" in t and "/amr/state" in t and len(t) == 16
def test_table_keys_match_schema():
    sql = (Path(__file__).parents[1] / "schema.sql").read_text()
    for table, cols in TABLE_KEYS.items():
        assert f"PRIMARY KEY ({', '.join(cols)})" in sql or (table == "runs" and "run_id UUID PRIMARY KEY" in sql)
```

- [ ] **Step 2: 실패 확인** — Run: `python3 -m pytest collectors/tests/test_derive.py -q` → FAIL(import)
- [ ] **Step 3: 구현** — 설계 4.1절 표 규칙. `vehicle`은 지금 1 고정. 형식이 틀린 cmd/state는 `events`의 `code="bad_message"`로 남기고 예외를 내지 않는다
- [ ] **Step 4: 통과 확인** — 같은 명령 → PASS
- [ ] **Step 5: 커밋** — `git commit -m "feat: 레일 셀 로봇 명령·상태 토픽에서 실행·단계·바퀴 결과를 만드는 collector 변환을 추가한다"`

---

### Task 2: 로컬 임시 저장 (outbox)

**Files:**
- Create: `collectors/outbox.py`, `collectors/tests/test_outbox.py`

**Interfaces:**
- Consumes: `messages.Row`
- Produces:
  - `Outbox(path: str | Path)` — SQLite, `PRAGMA journal_mode=WAL`, 표 `outbox(id INTEGER PRIMARY KEY, tbl TEXT, key TEXT, row TEXT, received REAL, sent REAL, UNIQUE(tbl, key))`
  - `Outbox.add(row: Row, now: float) -> bool` — 새로 넣었으면 True, 같은 (표, 키)가 이미 있으면 False. 예외: `runs`는 같은 키여도 end 값을 합쳐 넣고 다시 `sent=NULL`
  - `Outbox.pending(limit: int = 500) -> list[tuple[int, Row]]` — `sent IS NULL`, id 순
  - `Outbox.mark_sent(ids: list[int], now: float) -> None`
  - `Outbox.purge(now: float, keep_s: float = 7*86400) -> int` — 보낸 지 keep_s 지난 줄 삭제, 지운 개수
  - `Outbox.close() -> None`
  - 저장 형식: `key`·`row`는 JSON 문자열(bytes는 base64로 감싸 되돌릴 수 있게)

- [ ] **Step 1: 실패하는 시험 작성**

```python
def test_add_same_row_twice(tmp_path):
    ob = Outbox(tmp_path / "o.sqlite3"); r = step_row()
    assert ob.add(r, 1.) is True and ob.add(r, 2.) is False and len(ob.pending()) == 1
def test_pending_order_and_mark_sent(tmp_path):
    ob = Outbox(tmp_path / "o.sqlite3"); rows = [step_row(attempt=i) for i in (1, 2, 3)]
    for i, r in enumerate(rows): ob.add(r, float(i))
    ids = [i for i, _ in ob.pending()]; assert [r.key for _, r in ob.pending()] == [r.key for r in rows]
    ob.mark_sent(ids[:2], 10.); assert [r.key for _, r in ob.pending()] == [rows[2].key]
def test_pending_survives_reopen(tmp_path):
    p = tmp_path / "o.sqlite3"; ob = Outbox(p); ob.add(step_row(), 1.); ob.close()
    assert len(Outbox(p).pending()) == 1
def test_run_end_merges_into_start(tmp_path):
    ob = Outbox(tmp_path / "o.sqlite3"); ob.add(run_start_row(), 1.); [(i, _)] = ob.pending(); ob.mark_sent([i], 2.)
    assert ob.add(run_end_row(), 3.) is True
    [(_, r)] = ob.pending(); assert r.values["mode"] == "seeded" and r.values["result"] == "charging"
def test_bytes_round_trip(tmp_path):
    ob = Outbox(tmp_path / "o.sqlite3"); ob.add(snapshot_row(data=b"\x00\xff"), 1.)
    assert ob.pending()[0][1].values["data"] == b"\x00\xff"
def test_purge_only_old_sent(tmp_path):
    ob = Outbox(tmp_path / "o.sqlite3"); ob.add(step_row(attempt=1), 0.); ob.add(step_row(attempt=2), 0.)
    [(a, _), _] = ob.pending(); ob.mark_sent([a], 0.)
    assert ob.purge(now=8 * 86400) == 1 and len(ob.pending()) == 1
```
(`step_row`, `run_start_row`, `run_end_row`, `snapshot_row`는 이 시험 파일 안의 도우미: `messages.parse`로 만든 Row)

- [ ] **Step 2: 실패 확인** — Run (Isaac PC): `python3 -m pytest collectors/tests/test_outbox.py -q` → FAIL(import)
- [ ] **Step 3: 구현** — 위 Interfaces. 연결은 객체가 연 스레드에서만 쓴다(노드는 한 스레드, 7절 규칙)
- [ ] **Step 4: 통과 확인** — 같은 명령 → 전부 PASS
- [ ] **Step 5: 커밋** — `git commit -m "feat: collector가 받은 결과를 먼저 쌓는 로컬 임시 저장소를 추가한다"`

---

### Task 3: PostgreSQL 쓰기 (sink)

**Files:**
- Create: `collectors/sink.py`, `collectors/tests/test_sink.py`

**Interfaces:**
- Consumes: `messages.Row`, `messages.TABLE_KEYS`, `schema.sql`
- Produces:
  - `SCHEMA_VERSION = 1`
  - `SchemaMismatch(RuntimeError)`
  - `PgSink(url: str, schema: str = "public", connect_timeout: float = 3.)`
  - `PgSink.ensure_schema() -> None` — 그 스키마에 `schema.sql` 실행(IF NOT EXISTS), `schema_version`이 비었으면 1을 넣고, 1이 아니면 `SchemaMismatch`
  - `PgSink.write(rows: list[Row]) -> None` — 한 트랜잭션. `runs`는 upsert(end 열만 갱신, 빈 값으로 덮어쓰지 않음), 나머지는 `ON CONFLICT DO NOTHING`. 실패하면 예외를 그대로(트랜잭션 되돌림)
  - `PgSink.update_complete(run_ids: list[str]) -> dict[str, bool]` — `counts`가 있는 실행마다 표별 실제 줄 수와 비교해 `runs.complete` 갱신, 결과 반환
  - `PgSink.close() -> None`

- [ ] **Step 1: 실패하는 시험 작성** — `CELL_DB_URL`이 없으면 모듈 전체 skip. 고정 fixture가 시험마다 `cell_test_<uuid8>` 스키마를 만들고 끝에 `DROP SCHEMA … CASCADE`

```python
def test_ensure_schema_idempotent(sink):
    sink.ensure_schema(); sink.ensure_schema()            # 두 번 해도 오류 없음
def test_schema_mismatch(sink):
    sink.ensure_schema(); execute(sink, "UPDATE schema_version SET version = 99")
    with pytest.raises(SchemaMismatch): sink.ensure_schema()
def test_write_twice_one_row(sink):
    sink.ensure_schema(); rows = [run_start_row(), step_row()]
    sink.write(rows); sink.write(rows)
    assert count(sink, "step_results") == 1 and count(sink, "runs") == 1
def test_run_end_updates_only_end_fields(sink):
    sink.ensure_schema(); sink.write([run_start_row()]); sink.write([run_end_row()])
    assert fetch(sink, "SELECT mode, result FROM runs") == [("seeded", "charging")]
def test_update_complete_late_rows(sink):
    sink.ensure_schema(); sink.write([run_start_row(), run_end_row(counts={"step_results": 2, "wheel_results": 0, "events": 0})])
    sink.write([step_row(attempt=1)]); assert sink.update_complete([RUN]) == {RUN: False}
    sink.write([step_row(attempt=2)]); assert sink.update_complete([RUN]) == {RUN: True}
def test_write_rolls_back_on_error(sink):
    sink.ensure_schema()
    with pytest.raises(Exception): sink.write([run_start_row(), step_row(run_id="22222222-2222-4222-8222-222222222222")])  # 없는 run_id → FK 오류
    assert count(sink, "runs") == 0
```

- [ ] **Step 2: 실패 확인** — Run (Isaac PC): `set -a; . ./.env; set +a; python3 -m pytest collectors/tests/test_sink.py -q` → FAIL(import). 먼저 `python3 -c "import psycopg"`가 안 되면 `python3 -m pip install --user "psycopg[binary]"`
- [ ] **Step 3: 구현** — `psycopg.connect(url, connect_timeout=…, autocommit=False)`, 연결마다 `SET search_path TO <schema>`. JSONB는 `psycopg.types.json.Jsonb`, bytes는 그대로. `cell_writer`에 CREATE 권한이 없어 시험 스키마를 못 만들면 시험을 skip하고 그 사실을 README 7절 "남은 것"에 적는다
- [ ] **Step 4: 통과 확인** — 같은 명령 → 전부 PASS(또는 권한 없음으로 skip, 사유 출력)
- [ ] **Step 5: 커밋** — `git commit -m "feat: collector의 PostgreSQL 쓰기와 실행 완전성 확인을 추가한다"`

---

### Task 4: 전송 반복 (flusher)

**Files:**
- Create: `collectors/flusher.py`, `collectors/tests/test_flusher.py`

**Interfaces:**
- Consumes: `Outbox`, `PgSink`(같은 메서드를 가진 가짜로 시험)
- Produces:
  - `Flusher(outbox: Outbox, sink, retry_s: float = 5., batch: int = 500)`
  - `Flusher.tick(now: float) -> int` — 보낼 차례면 `pending(batch)` → `sink.write` → `mark_sent`, 보낸 줄 수 반환. `sink.write`가 예외면 0을 반환하고 `now + retry_s`까지 다음 시도를 미룸. 처음 성공하기 전에 `sink.ensure_schema()`, `SchemaMismatch`면 전송을 멈춤(`stopped_reason` 설정, outbox는 계속 받음)
  - `Flusher.stopped_reason: str | None`
  - 전송한 줄 중 `runs` end가 있었거나, 최근 600 s 안에 끝난 실행이 있으면 `sink.update_complete`를 그 run_id들로 부른다
  - `Flusher.bad: int` — 노드가 `BadMessage`를 셀 때 쓰는 카운터(노드가 올림)

- [ ] **Step 1: 실패하는 시험 작성** (가짜 sink: `writes` 목록, `down` 플래그, `complete_calls`)

```python
def test_tick_sends_and_marks(tmp_path):
    ob, sink = Outbox(tmp_path/"o"), FakeSink(); ob.add(run_start_row(), 0.); ob.add(step_row(), 0.)
    f = Flusher(ob, sink); assert f.tick(1.) == 2 and ob.pending() == [] and sink.schema_checked
def test_tick_db_down_then_up(tmp_path):
    ob, sink = Outbox(tmp_path/"o"), FakeSink(down=True); ob.add(step_row(attempt=1), 0.)
    f = Flusher(ob, sink, retry_s=5.); assert f.tick(1.) == 0
    ob.add(step_row(attempt=2), 2.); sink.down = False
    assert f.tick(3.) == 0                                 # 재시도 대기 중
    assert f.tick(6.1) == 2 and [r.key[-1] for r in sink.writes[-1]] == [1, 2]   # 순서 유지
def test_schema_mismatch_stops_but_keeps(tmp_path):
    ob, sink = Outbox(tmp_path/"o"), FakeSink(mismatch=True); ob.add(step_row(), 0.)
    f = Flusher(ob, sink); assert f.tick(1.) == 0 and f.stopped_reason and len(ob.pending()) == 1
def test_run_end_triggers_complete(tmp_path):
    ob, sink = Outbox(tmp_path/"o"), FakeSink(); ob.add(run_start_row(), 0.); ob.add(run_end_row(), 0.)
    Flusher(ob, sink).tick(1.); assert sink.complete_calls == [[RUN]]
def test_tick_skips_bad_row(tmp_path):
    ob, sink = Outbox(tmp_path/"o"), FakeSink(reject_key=step_row(attempt=1).key)   # 그 줄만 DB가 거부
    ob.add(step_row(attempt=1), 0.); ob.add(step_row(attempt=2), 0.)
    f = Flusher(ob, sink); f.tick(1.); f.tick(7.)
    assert [r.key[-1] for w in sink.writes for r in w] == [2]   # 하나 때문에 나머지가 막히지 않음
```
   - 마지막 시험의 동작: 묶음 전송이 실패하면 다음 시도에서 한 줄씩 보내 문제 줄을 찾아 `outbox`에 `sent=-1`(포기)로 표시하고 건너뛴다 → `Outbox.mark_failed(ids, now)` 추가(Task 2 파일에), `pending()`은 `sent IS NULL`만

- [ ] **Step 2: 실패 확인** — Run (Isaac PC): `python3 -m pytest collectors/tests/test_flusher.py -q` → FAIL
- [ ] **Step 3: 구현** — 위 Interfaces와 규칙
- [ ] **Step 4: 통과 확인** — `python3 -m pytest collectors/tests -q` → 전부 PASS(sink 시험은 DB 없으면 skip)
- [ ] **Step 5: 커밋** — `git commit -m "feat: collector가 DB가 끊겨도 쌓아 두었다가 다시 보내는 전송 반복을 추가한다"`

---

### Task 5: rclpy 노드, 가짜 실행, 실행법

**Files:**
- Create: `collectors/collector.py`, `collectors/fake_run.py`, `collectors/README.md`
- Modify: `docs/DB_ACCESS.md`(collector 절 링크), `docs/RUNTIME_STRATEGY.md`(데이터 수집: collector 중심으로 바뀐 점과 설계 문서 링크)

**Interfaces:**
- Consumes: `CELL_TOPICS`, `messages.parse`, `Outbox`, `PgSink`, `Flusher`
- Produces:
  - `python3 -m collectors.collector [--outbox PATH] [--schema public] [--period 1.0]` — 기본 outbox `$CELL_DATA_DIR/collector_outbox.sqlite3`(기본 `~/.cn7/collector_outbox.sqlite3`). `CELL_DB_URL` 없으면 outbox에만 쌓고 경고
  - QoS: `/cell/run` reliable + transient local depth 20, 나머지 reliable depth 100(스냅샷 5)
  - 10 s마다 한 줄 상태 로그: 받은 수, 버린 수(BadMessage), outbox 대기 수, 마지막 전송 시각, stopped_reason
  - `python3 -m tools.collector.fake_run [--fail-insert]` — 시퀀서처럼 `/clock`과 로봇 cmd·state, `/amr/state`를 발행해 실행 1회를 흉내(바퀴 4개 × 장착 9단계 + 체결, 캐리지 이동, charging)

- [ ] **Step 1: 노드 구현** — 콜백: `parse` → `outbox.add`(BadMessage면 `bad += 1` 로그), 타이머: `flusher.tick(time.time())`, 하루 1번 `outbox.purge`. 종료(SIGINT) 때 마지막 `tick` 후 `outbox.close`
- [ ] **Step 2: 끝까지 확인** (Isaac PC, 시험 도메인 117, 시험 스키마)

```bash
source /opt/ros/jazzy/setup.bash; set -a; . ./.env; set +a; export ROS_DOMAIN_ID=117
python3 -m collectors.collector --schema cell_e2e --outbox /tmp/co.sqlite3 &   # 터미널 1
python3 -m tools.collector.fake_run                                          # 터미널 2
psql "$CELL_DB_URL" -c "SET search_path TO cell_e2e; SELECT complete, (SELECT count(*) FROM step_results) FROM runs;"
```
Expected: `t | <fake_run이 보낸 단계 수>` (complete=true), `wheel_results` 4줄. 이어서 DB 주소를 틀리게 준 collector로 `fake_run` → outbox 대기 수가 늘고, 올바른 주소로 다시 켜면 같은 결과. 끝나면 `DROP SCHEMA cell_e2e CASCADE`

- [ ] **Step 3: README** — 실행법(위 명령), systemd 예시(`Environment=ROS_DOMAIN_ID=102`, `EnvironmentFile=<저장소>/.env`), 메시지 형식은 설계 문서 4절 링크, psycopg 설치
- [ ] **Step 4: 문서 두 곳 갱신** — `DB_ACCESS.md`에 collector 절, `RUNTIME_STRATEGY.md` 데이터 수집 절 첫머리에 "2026-11-30: collector 중심으로 바뀜(설계 링크)"과 바뀐 표 열
- [ ] **Step 5: 커밋**

```bash
git add tools/collector docs/DB_ACCESS.md docs/RUNTIME_STRATEGY.md
git commit -m "feat: 셀 결과 토픽을 구독해 중앙 DB에 쌓는 collector 노드와 가짜 실행 시험 도구를 추가한다"
```

---

## 이 계획에 없는 것 (다음 계획)

- Isaac 쪽 발행(`/cell/*` 5개, 런타임 sink, 장착 링 버퍼) — 설계 4절 "Isaac 쪽에서 만드는 곳"
- 반복 실행기(`--runs N --mode --seed0`) — 설계 6절
- 대시보드 — 별도 설계
- 관제 PC(10.10.0.4)에 상시 실행(systemd 등록)은 그 PC 권한이 필요해서 사용자와 함께
