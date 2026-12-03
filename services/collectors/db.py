"""중앙 PostgreSQL. 같은 줄이 다시 와도 중복이 생기지 않는다(ON CONFLICT DO NOTHING). runs만 시작·끝 값을 합친다."""
from pathlib import Path

from .derive import TABLE_KEYS

SCHEMA_SQL = Path(__file__).with_name("schema.sql")


def connect(url, schema="public"):
    """연결하고 표를 맞춘다(없으면 만듦). schema는 시험용으로만 바꾼다."""
    import psycopg
    if not schema.replace("_", "").isalnum():
        raise ValueError("schema name: " + schema)
    conn = psycopg.connect(url, connect_timeout=3)
    with conn.cursor() as cur:
        if schema != "public":
            cur.execute(f"CREATE SCHEMA IF NOT EXISTS {schema}")
        cur.execute(f"SET search_path TO {schema}")
        cur.execute(SCHEMA_SQL.read_text())
    conn.commit()
    return conn


RECORDING_COLS = ("recording_id", "run_id", "vehicle", "actor", "wheel", "step", "attempt", "reason",
                  "bucket", "object_key", "format", "size_bytes", "sha256", "sim_start_s", "sim_end_s",
                  "topics", "created_at")


def insert_recording(conn, recording):
    """MCAP 같은 원본 파일의 메타데이터만 넣는다. 파일 본문은 MinIO에 둔다."""
    from psycopg.types.json import Jsonb
    values = dict(recording)
    cols = [c for c in RECORDING_COLS if c in values]
    if not cols:
        raise ValueError("recording에 넣을 열이 없음")
    row = [Jsonb(values[c]) if isinstance(values[c], (dict, list)) else values[c] for c in cols]
    sql = (f"INSERT INTO recordings ({', '.join(cols)}) VALUES ({', '.join(['%s'] * len(cols))}) "
           "ON CONFLICT (recording_id) DO NOTHING")
    try:
        with conn.cursor() as cur:
            cur.execute(sql, row)
        conn.commit()
    except Exception:
        conn.rollback()
        raise


def insert(conn, rows):
    """한 트랜잭션으로 넣는다. 실패하면 되돌리고 예외를 그대로 낸다."""
    from psycopg.types.json import Jsonb
    try:
        with conn.cursor() as cur:
            for r in sorted(rows, key=lambda r: r.table != "runs"):      # runs 먼저(외래 키)
                cols, keys = list(r.values), TABLE_KEYS[r.table]
                values = [Jsonb(v) if isinstance(v, dict) else v for v in r.values.values()]
                if r.table == "runs" and "host" not in r.values:
                    # 실행 끝 줄: 시작 줄이 이미 있다. INSERT … ON CONFLICT는 합치기 전에 host NOT NULL에 막힌다
                    rest = [c for c in cols if c != "run_id"]
                    cur.execute(f"UPDATE runs SET {', '.join(f'{c} = %s' for c in rest)} WHERE run_id = %s",
                                [v for c, v in zip(cols, values) if c != "run_id"] + [r.values["run_id"]])
                    if cur.rowcount != 1:
                        raise ValueError("실행 끝 줄에 맞는 시작 줄이 없음: %s" % r.values["run_id"])
                    continue
                sql = (f"INSERT INTO {r.table} ({', '.join(cols)}) VALUES ({', '.join(['%s'] * len(cols))}) "
                       f"ON CONFLICT ({', '.join(keys)}) DO NOTHING")
                cur.execute(sql, values)
        conn.commit()
    except Exception:
        conn.rollback()
        raise
