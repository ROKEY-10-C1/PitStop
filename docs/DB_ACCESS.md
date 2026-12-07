# 중앙 DB 접속 (PostgreSQL)

공정 실행 결과(`runs`, `step_results` 등, [RUNTIME_STRATEGY](RUNTIME_STRATEGY.md#db-설계-단계별-저장))를 모으는 PostgreSQL 16 서버 접속 정보다.

## 접속 정보

| 항목 | 값 |
|---|---|
| 호스트 | `10.10.0.4` (유선망) / `172.18.0.221` (무선망) |
| 포트 | `5432` |
| DB | `cell` |
| 계정 | `cell_writer` |
| 비밀번호 | `rokey` |

```
postgresql://cell_writer:rokey@10.10.0.4:5432/cell
```

- 접속 허용 대역: `10.10.0.0/24`, `172.18.0.0/24` (그 밖에서는 방화벽·`pg_hba.conf`에서 막힌다).
- 사설망 전용이다. 5432 포트를 외부로 열지 않는다.

## 접속 방법

### psql (터미널)
```bash
sudo apt install -y postgresql-client   # psql 없을 때
psql "postgresql://cell_writer:rokey@10.10.0.4:5432/cell"
```
접속 뒤 `\dt`로 테이블 목록, `\q`로 종료.

### 환경변수 (Isaac writer)
코드는 `CELL_DB_URL`만 읽는다.
```bash
export CELL_DB_URL=postgresql://cell_writer:rokey@10.10.0.4:5432/cell
```
저장소 루트 `.env`(커밋 제외)에 같은 줄을 두고 `set -a; . ./.env; set +a`로 불러도 된다.

### Python (psycopg)
```python
import os, psycopg
with psycopg.connect(os.environ["CELL_DB_URL"], connect_timeout=3) as conn:
    print(conn.execute("SELECT version()").fetchone())
```
Isaac Python에는 `./python.sh -m pip install "psycopg[binary]"`로 설치한다.

### GUI (DBeaver, pgAdmin 등)
새 연결 → PostgreSQL → 위 표의 호스트·포트·DB·계정·비밀번호 입력.

## collector (실행 결과 수집)

이 PC(10.10.0.4)에서 pm2로 상시 실행한다(`cell-collector`, 재부팅 뒤 자동 시작). 운영 셀(10.10.0.2)의 도메인은 `services/collectors/ecosystem.config.js` 한 곳(2026-12-03 기준 103). 실행·시험법은 [collectors](../services/collectors/README.md).

## 실행 번호로 보기 (뷰)

`run_id`(UUID)는 표끼리 잇는 값이라 사람이 보기 어렵다. 사람은 `runs.run_no`(1, 2, 3 … DB가 매김)와 아래 뷰를 쓴다. 뷰는 collector가 연결할 때 `services/collectors/schema.sql`로 만든다.

```sql
SELECT * FROM run_list LIMIT 10;                 -- 최근 실행: 번호, 시작(한국시간), 결과, 소요 s, 단계·실패 수, 장착·체결 바퀴 수
SELECT * FROM step_list  WHERE run_no = 41;      -- 그 실행의 단계(시작 순)
SELECT * FROM wheel_list WHERE run_no = 41;      -- 바퀴 결과
SELECT * FROM event_list WHERE run_no = 41;      -- AGV 상태·허가·셀 이벤트
SELECT * FROM recording_list WHERE run_no = 41;  -- MinIO MCAP 녹화 위치
```

## 안 될 때

| 증상 | 확인 |
|---|---|
| `Connection refused` | 서버 PC에서 `systemctl status postgresql`, `ss -ltn \| grep 5432` (0.0.0.0:5432인지) |
| `timeout` | 같은 대역인지(`ip -4 addr`), 서버 PC `sudo ufw status`에 5432 허용이 있는지 |
| `no pg_hba.conf entry` | 서버 `/etc/postgresql/16/main/pg_hba.conf`에 내 대역이 있는지, 수정 후 `sudo systemctl reload postgresql` |
| `password authentication failed` | 계정 `cell_writer`, 비밀번호 `rokey` 확인 |
