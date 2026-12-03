"""개발자 페이지 공용: 실행 목록(실행 고르기 상자)."""
from db import rows

RESULT_KO = {"ok": "성공", "aborted": "중단", "fault": "고장", None: "진행 중"}


def runs(q):
    where = {"ok": "result = 'ok'", "ended": "result is not null"}.get(q.get("filter"), "true")
    out = rows(f"""select run_id, run_no, host, started_at, result, total_s, vehicle, order_id from runs
                   where {where} order by started_at desc limit 100""")
    for r in out:
        r["run_id"] = str(r["run_id"])
        r["started_at"] = r["started_at"].isoformat() if r["started_at"] else ""
        r["result_ko"] = RESULT_KO.get(r["result"], r["result"])
    return {"runs": out}


ROUTES = {"/api/runs": runs}
