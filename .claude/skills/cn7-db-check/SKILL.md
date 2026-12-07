---
name: cn7-db-check
description: 통합 셀 시험 뒤 collector가 PostgreSQL(runs·step_results·wheel_results·events)에 데이터를 제대로 저장했는지 읽기 전용으로 확인한다. "db에 저장되는지", "수집기 확인", 시험 끝난 뒤 기록 검증을 요청받을 때 쓴다.
---

# CN7 DB 저장 확인 (읽기 전용)

collector(pm2 `cell-collector`, 관제 PC 10.10.0.4)가 ROS 토픽에서 표 줄을 만들어 저장한다. 설계는 `collectors/README.md`, 표 정의는 `collectors/schema.sql`.
조회만 한다(INSERT·DELETE·UPDATE 금지). 접속 문자열은 `.env`의 `CELL_DB_URL`이다 — **값을 출력하거나 응답에 쓰지 않는다**.

## 순서

1. collector가 살아 있고 시험과 같은 도메인인지 본다.
   `pm2 jlist` (cell-collector online·ROS_DOMAIN_ID), `pm2 logs cell-collector --lines 5 --nostream`(받음·쓴 줄이 늘어나는지).
   도메인이 다르거나 옛 코드로 떠 있으면(토픽이 `/amr/…`) 다시 띄워야 한다: pm2 delete/start는 사용자에게 먼저 묻는다.
2. 아래 조회를 같은 셸에서 실행한다.

```bash
cd /home/rokey/project/cn7-map && ( set -a; . ./.env; set +a; export PGCONNECT_TIMEOUT=5
q() { psql "$CELL_DB_URL" -X -A -F ' | ' -c "$1" 2>&1 | head -${2:-14}; }
q "select left(run_id::text,8) run, vehicle, order_id, result, started_at at time zone 'Asia/Seoul' kst, ended_at is not null ended from runs order by started_at desc limit 5"
RUN=<run 앞 8자리>
q "select (select count(*) from step_results where run_id::text like '$RUN%') steps, (select count(*) from wheel_results where run_id::text like '$RUN%') wheels, (select count(*) from events where run_id::text like '$RUN%') events, (select counts from runs where run_id::text like '$RUN%') counts"
q "select actor, step, count(*), max(attempt) from step_results where run_id::text like '$RUN%' group by 1,2 order by 1,2" 40
q "select vehicle, wheel, mounted, fastened, retries, total_s from wheel_results where run_id::text like '$RUN%' order by wheel" 8
q "select source, code, count(*) from events where run_id::text like '$RUN%' group by 1,2 order by 1,2" 40 )
```

## 정상 기준 (2026-12-03 `CN7-001` 한 사이클, 실행 aa36cb3b)

- `runs`: `result = ok`, `ended_at` 있음, `order_id = CN7-001`, `counts`와 실제 줄 수가 같다.
- `step_results` 156줄 안팎: `amr`(inbound·cell_work·outbound·return 각 1), 체결 `tighten`·`reload`, 장착 `pick·stage·transfer·align·insert·release·home·judge`, 레일 `P+:move`·체결 `F:move`/`R:move`.
- `wheel_results` 4줄: FL·FR·RL·RR 모두 `mounted = t`, `fastened = t`.
- `events`: AGV 상태(`picked`·`docked`·`undocked`·`placed`·`charging`)와 `work_station`, `safety_*`.
- 알려진 것: 장착 `prepare`가 약 50번 기록되고 전륜 `retries`가 46~50이다(3a 이전에도 같음, 원인은 미조사).

## 판정

- 실행이 `aborted`이거나 `ended_at` 없음 → 시험이 중간에 끝났거나 collector가 `charging`을 못 받았다(토픽 이름·도메인을 의심).
- AGV 이벤트가 없다 → collector가 옛 토픽(`/amr/…`)으로 떠 있다.
- 표 줄 수가 `runs.counts`와 다르다 → 업로드·쓰기 지연 가능, 몇 초 뒤 다시 조회한다.
- 결과는 표 몇 줄과 판정 한두 문장으로 보고한다(조회 출력 전체를 붙이지 않는다).
