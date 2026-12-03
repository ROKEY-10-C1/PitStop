"""중앙 DB 읽기(관제는 읽기만 한다). 접속 정보는 CELL_DB_URL 환경변수로만 받고 파일에 적지 않는다.

    export CELL_DB_URL=postgresql://…   (docs/DB_ACCESS.md)
"""
import os

RETRY_CODES = ("not_at_pick", "not_ready")      # 실패가 아니라 다시 보내는 응답(model.RETRY_REASONS와 같음)


class NoDatabase(RuntimeError):
    pass


def rows(sql, args=()):
    """SELECT 결과를 dict 목록으로. DB가 없거나 끊기면 예외(서버가 503과 이유를 화면에 준다)."""
    url = os.environ.get("CELL_DB_URL")
    if not url:
        raise NoDatabase("CELL_DB_URL이 없습니다(docs/DB_ACCESS.md)")
    import psycopg
    from psycopg.rows import dict_row
    with psycopg.connect(url, connect_timeout=3, row_factory=dict_row) as conn:
        conn.read_only = True
        return conn.execute(sql, args).fetchall()


def period_clause(period, column="started_at"):
    """화면의 기간 선택(today·7d·all)을 SQL 조건으로."""
    return {"today": f"{column} >= date_trunc('day', now())",
            "7d": f"{column} >= now() - interval '7 days'"}.get(period, "true")
