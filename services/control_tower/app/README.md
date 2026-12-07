# 관제 실시간 시험판

관리자 메뉴 4개와 개발자 메뉴 8개를 실제 ROS 토픽과 중앙 DB로 움직인다. 머리줄의 "관리자 | 개발자"로 메뉴 묶음을 바꾼다.

| 페이지 | 데이터 | 갱신 |
|---|---|---|
| `index.html` 종합 관제 | ROS 토픽 → `/api/state` | 0.5 s |
| `alarms.html` 장애 관리 | ROS 토픽 → `/api/alarms`(발생·확인·해제 기록은 서버 메모리, 최근 200건) | 1 s |
| `production.html` 생산 실적 | 중앙 DB `runs`·`step_results` → `/api/production?period=today\|7d\|all` | 15 s |
| `quality.html` 품질 관리 | 중앙 DB `wheel_results`·`tire_inspections`·`step_results` → `/api/quality` | 15 s |
| `process.html` 공정 분석 | DB `step_results` → `/api/process/timeline?run=`, `/api/process/stats` (장치별 간트, 병목 경로 추정, 단계 p50·p95와 정체 기준 비교) | 선택 시 |
| `robot.html` 로봇 제어 | 실시간 `<kind>_robot/<side>/joint_states` → `/api/live/joints` (각도·속도·힘, 최근 30 s, 최대값) | 1 s |
| `vision.html` 비전 분석 | DB `tire_inspections`·`step_results`(fail:vision) → `/api/vision`, 실시간 `/cn7_vision/result` → `/api/live/vision` | 2 s |
| `precision.html` 정밀도 분석 | 체결: 실시간 체결 feedback `ctrl` → `/api/live/precision`(허용치는 `common/fasten/config.py` Settings), 도킹: DB `events.work_station`, 장착: 데이터 없음 | 2 s |
| `amr.html` AGV 분석 | DB `events`(amr·safety·work_station) → `/api/amr`, `/api/amr/safety?run=` | 선택 시 |
| `experiment.html` 실험 및 비교 | DB `step_results` 두 실행 → `/api/experiment/compare?a=&b=` | 선택 시 |
| `analysis.html` 데이터 분석 | DB 여러 실행 → `/api/analysis/{trend,causes,stall,failures,quality}`, CSV `/api/analysis/export?kind=runs\|steps\|stall` (사이클 추세, 구성 요소와 사이클의 순위 상관·중앙값 기울기, 정체 기준 p95·p99 제안, 멈춘 곳 순위, 기록 빈 곳 점검) | 선택 시 |
| `diagnostics.html` 시스템 진단 | 구독 토픽 수신 주기 → `/api/live/topics`, DB 상태·ROS 환경 → `/api/diag` | 2 s · 15 s |

실시간 개발자 값(관절·체결 측정·비전 응답·토픽 주기)은 `live.py`가 서버 메모리에 모은다. 서버를 켠 뒤부터만 보인다.

## 페이지 공통 규칙

- 머리줄(메뉴·장애 알림 칩·sim 시각·수신 상태)은 `static/common.js` 한 곳에서 그린다. 새 페이지는 `<header id="top"></header>`와 `CT.start(render)`만 쓴다. 메뉴를 늘릴 때는 `PAGES`에 한 줄 추가한다.
- 색·글꼴은 `static/style.css`의 `:root` 변수만 쓴다. 공용 부품(`.card`, `.kpi`, `.tbl`, `.pill`, `.tabs`, `.empty`)을 먼저 쓰고 페이지 `<style>`에는 배치만 둔다.
- 최소 글자 14px, 1440×900 한 화면. 스크롤은 긴 표 칸 안에서만(`.scroll`).
- 심각도 색은 `CT.SEV_TONE` 하나로 정한다(안전 정지 보라, 작업 중단 빨강, 정체·경고 주황).
- 용어는 [관제 용어집](../GLOSSARY.md)을 따른다.
- 페이지 전용 DB 조회는 `api/<페이지>.py`에 `ROUTES = {"/api/…": 함수}`로 두면 서버가 자동으로 붙인다. DB 접속은 `db.rows()`(읽기 전용)만 쓴다.
- 관제는 셀에 명령을 보내지 않는다. 유일한 POST는 알람 "확인함" 표시(`/api/alarms/<id>/ack`)이고 서버 메모리에만 남는다.

| 파일 | 역할 |
|---|---|
| `server.py` | 수신 전용 ROS 노드 + 웹 서버. 토픽 이름은 `common/contract.py`, `common/amr_topics.py`에서 만든다 |
| `db.py`, `api/` | 중앙 DB 읽기(`CELL_DB_URL` 환경변수로만 접속, 파일에 적지 않는다)와 페이지별 조회 |
| `model.py` | 토픽 → 화면 상태 계산(ROS 모름). 정체 기준 `STALL_LIMIT_S`, 실패 문장 `FAIL_TEXT`가 여기 한 곳에 있다 |
| `static/` | 화면(1440×900 한 화면, 0.5 s마다 `/api/state`) |
| `fake_cell.py` | Isaac 없이 한 사이클을 실제 형식으로 발행하는 가짜 셀(실행 #44 근처 시간) |
| `tests/test_model.py` | 모델 시험(ROS 없음) |

## 받는 토픽 (실제 셀 코드와 대조, 2026-12-03)

| 토픽 | 형식 | 실제 발행 위치 | 화면에서 |
|---|---|---|---|
| `/{mount,fasten}_robot/<side>/cmd`, `/rail/<side>/cmd` | `"FL:pick"`, `"P0:move"` | 시퀀서(`isaac/tools/cell_sequencer.py`), 칸마다 하나씩 보내고 응답을 기다린다 | 단계 시작 |
| `…/state` | `"FL:pick:done"`, `":fail:<사유>"`, `":busy"` | 셀 그래프(`cell_runtime/robots.py`) | 완료·실패. `not_at_pick`·`not_ready`는 재시도라 알람이 아니다 |
| `…/feedback` | JSON 10 Hz: `job`, `busy`, 장착 `rail_x`, 레일 `rail{pos,x,target,moving}`, 체결 `ctrl{state,corner,attached_nuts…}`·`rail{pos,x,moving}` | `cell_runtime/feedback.py` | 실제 job, 캐리지 위치, 체결 캐리지 이동, 너트 수 |
| `/amr_1/feedback` | JSON `{"t", "amrs": [{amr, order, step, x, y, carrying, done, …}]}` | 셀 그래프(`AMR_K = 1`) | 차 위치(차가 AGV와 함께 움직임), AGV 진행 칸 |
| `/amr_1/safety` (latched) | JSON `{"amr", "state": clear/slow/stop, "field", …}` | `cell_runtime/amr.py` | 안전 정지 알람 |
| `/cell/order_state` (latched) | JSON `{active{order_id, stage}, queued, history[…]}` | (주문 디스패처 삭제됨 — 토픽 없음) | 현재 주문, 완료 수, 성공률 |
| `/cell/hold_state` (latched) | JSON `{"state": run/holding/held, …}` | `cell_runtime/runtime.py` | 일시정지 알람 |
| `/clock` | Clock | 셀 그래프 | 경과·정체 판단(sim 시각) |

서버는 `/amr_2/`·`/amr_3/`도 구독하지만 지금 셀은 AGV 1대만 발행한다. 가짜 셀도 실제와 같은 순서(`rail_stages`·`fasten_chain`)와 같은 JSON을 발행한다. 체결 캐리지는 명령 토픽이 없고, 체결 명령이 기다리는 동안 설비가 옮긴다(`plant.fasten_prepare`).

용어(P+·P0·F·R 등)는 [관제 용어집](../GLOSSARY.md).

## 가짜 셀로 시험

다른 팀 셀(도메인 102)과 섞이지 않게 다른 도메인을 쓴다. 터미널 두 개, 둘 다 저장소 루트(`/home/rokey/project/cn7-map`)에서.

```bash
# 터미널 1: 관제 서버
ros_set && export ROS_DOMAIN_ID=103
export CELL_DB_URL=…                           # 생산 실적·품질 관리용(docs/DB_ACCESS.md). 없으면 두 페이지가 "DB를 읽지 못했습니다"를 보인다
python3 -m services.control_tower.app.server            # → http://127.0.0.1:8770/
# 셀이 도는 중에 DB 페이지만 볼 때(토픽을 하나도 만들지 않는다)
python3 -m services.control_tower.app.server --no-ros --port 8771
# 더미 데이터로 모든 화면 보기(ROS 없음, 셀과 섞이지 않음): 가짜 셀 공정·관절·체결 측정·비전 응답을 서버 안에서 만든다
python3 -m services.control_tower.app.server --demo [stall|fail] --demo-speed 6 --port 8771

# 터미널 2: 가짜 셀 (4배속, 반복)
ros_set && export ROS_DOMAIN_ID=103
python3 -m services.control_tower.app.fake_cell --speed 4 --loop            # 정상 사이클
python3 -m services.control_tower.app.fake_cell --speed 4 --loop --stall    # 좌측 체결 캐리지 F→R 정체
python3 -m services.control_tower.app.fake_cell --speed 4 --loop --fail     # 우측 RR 체결 fail:vision
```

## 실제 통합 셀에 붙이기

가짜 셀을 끄고, 셀이 쓰는 도메인(기본 103)으로 서버만 띄운다. 명령은 보내지 않는다.

```bash
ros_set   # ROS_DOMAIN_ID는 Bash 설정(103)을 따른다
python3 -m services.control_tower.app.server
```

## 시험 결과 (2026-12-03, 도메인 103, 가짜 셀 4배속)

- 확인함: 장착·체결 카드 단계와 경과, 캐리지 실제 x와 목표(점선), 작업 중 팔, 바퀴 상태 색(가조립 파랑·체결 초록), 공정 진행 칸, 정체 알림이 "장애 관리" 옆에 뜨고 KPI·카드가 정체색으로 바뀌는 것.
- 장애 관리: `--stall`에서 체결 캐리지 정체 알람 하나(그 뒤 체결 재장전은 같은 원인이라 따로 띄우지 않음), `--fail`에서 RR 체결 작업 중단 알람과 원인·대응·공정 영향, 확인 → 해제 기록. 종합 관제에서 실패 바퀴 카드·진행 칸이 빨강.
- 생산 실적·품질 관리: 중앙 DB(실행 49건, 2026-12-03 10:05까지)로 오늘·전체 조회, 중단 실행의 멈춘 곳(재시도 응답 제외 마지막 실패) 표시. 조회 0.1 s.
- 개발자 DB 페이지(공정 분석·AGV 분석·실험 및 비교·비전 분석의 DB 부분·시스템 진단의 DB 부분): `--no-ros`로 중앙 DB에 붙여 화면 확인. 예: 실행 #48은 셀 작업 191 s 중 AGV 입고 107 s와 타이어 대기 99 s가 병목 경로에 나온다.
- 시험 16건 통과(모델 12, live 4).
- 미검증: 개발자 실시간 칸(로봇 제어 관절, 정밀도 체결 측정, 비전 서비스 ms, 토픽 주기)은 셀이 도는 동안 붙지 않아 화면으로 확인하지 못했다. 실제 Isaac 셀 연결, AGV 안전 정지·일시정지 알림 화면, 브라우저 클릭(기간 탭·확인 버튼)은 화면 캡처로만 확인.

## 알려진 한계

- 사이클 중간에 켜면 그 전 단계(바퀴 상태·진행 칸)를 모른다. 셀 state 토픽이 latched가 아니어서다. 다음 주문부터 맞는다.
- AGV 진행 칸(입고·도킹·출차·출고·충전)은 AGV feedback의 x·carrying으로 추정한다.
- 종합 관제의 완료 사이클·성공률은 `/cell/order_state`의 최근 10건 기준이다. 하루 누적은 생산 실적 페이지(DB)에 있다.
- 알람 이력은 서버를 다시 켜면 사라진다(DB에 알람 표가 없다). `events` 표의 safety·fault 기록은 아직 장애 관리에 붙이지 않았다.
- DB `step_results.metrics`가 비어 있어 체결 위치 오차·장착 정렬 오차 같은 정밀 품질 지표는 품질 관리에 없다.
- 도킹 정밀도는 기록된 정차 pose 기준이라 시뮬레이션에서는 거의 0이다. 장착 정밀도는 장착 feedback에 측정값이 없어 비어 있다.
- 로봇 제어의 각도는 회전 관절로 보고 °로 바꾼다. 힘(effort)이 구동 토크인지는 아직 확인하지 않았다(7.4).
- 시스템 진단에 `/amr_2`, `/amr_3`가 미수신으로 보이는 것은 `amr_topics()`가 3대를 구독하지만 지금 그래프는 1대(`AMR_K = 1`)이기 때문이다.
- 바퀴의 "재전송 평균"은 대부분 타이어가 오기 전 장착 명령을 다시 보낸 횟수(`not_at_pick`)다.
- 정체 기준(`STALL_LIMIT_S`)은 임시값이다. DB `step_results`의 p95로 바꿀 예정.
