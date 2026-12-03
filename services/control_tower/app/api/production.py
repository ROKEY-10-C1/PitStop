"""생산 실적: 실행(runs) 단위 생산량·사이클·성공률·이력과 중단 지점."""
from db import RETRY_CODES, period_clause, rows

STEP_KO = {"prepare": "준비", "wait_tire": "타이어 대기", "pick": "파지", "stage": "세워 대기", "transfer": "허브로 이동",
           "align": "정렬", "insert": "삽입", "release": "놓기", "home": "복귀", "judge": "장착 판정",
           "tighten": "체결", "reload": "너트 재장전", "move": "캐리지 이동"}
ACTOR_KO = {"mount_left": "좌측 장착", "mount_right": "우측 장착", "fasten_left": "좌측 체결", "fasten_right": "우측 체결",
            "rail_left": "좌측 장착 캐리지", "rail_right": "우측 장착 캐리지", "fasten_rail_left": "좌측 체결 캐리지",
            "fasten_rail_right": "우측 체결 캐리지", "amr": "AMR"}
RESULT_KO = {"ok": "성공", "aborted": "중단", "fault": "고장", None: "진행 중·기록 없음"}


def _where_stopped(run_ids):
    """중단 실행마다 마지막 실패(재시도 제외), 없으면 마지막으로 기록된 단계. 쿼리 두 번으로 모은다."""
    if not run_ids:
        return {}
    out = {}
    for f in rows("""select distinct on (run_id) run_id, actor, wheel, step, fail_code from step_results
                     where run_id = any(%s) and result = 'fail' and coalesce(fail_code, '') <> all(%s)
                     order by run_id, start_s desc""", (run_ids, list(RETRY_CODES))):
        out[f["run_id"]] = "%s %s %s 실패(%s)" % (ACTOR_KO.get(f["actor"], f["actor"]), f["wheel"] or "",
                                              STEP_KO.get(f["step"], f["step"]), f["fail_code"])
    for x in rows("""select distinct on (run_id) run_id, actor, wheel, step, start_s + coalesce(duration_s, 0) as t
                     from step_results where run_id = any(%s) order by run_id, start_s desc""", (run_ids,)):
        out.setdefault(x["run_id"], "마지막 기록: %s %s %s (sim %.0f s)" % (
            ACTOR_KO.get(x["actor"], x["actor"]), x["wheel"] or "", STEP_KO.get(x["step"], x["step"]), x["t"] or 0))
    return out


def summary(q):
    period = q.get("period", "today")
    where = period_clause(period)
    runs = rows(f"""select run_id, run_no, vehicle, order_id, started_at, ended_at, result, total_s, complete
                    from runs where {where} order by started_at desc limit 200""")
    done = [r for r in runs if r["result"] == "ok"]
    ended = [r for r in runs if r["result"] is not None]
    cycles = [r["total_s"] for r in done if r["total_s"]]
    hours = rows(f"""select extract(hour from started_at)::int as h, count(*) filter (where result = 'ok') as ok,
                     count(*) filter (where result is not null and result <> 'ok') as bad
                     from runs where {where} group by 1 order by 1""")
    stopped = _where_stopped([r["run_id"] for r in runs[:40] if r["result"] not in ("ok", None)])
    history = []
    for r in runs[:40]:
        history.append({"run_no": r["run_no"], "vehicle": r["vehicle"], "order_id": r["order_id"],
                        "started_at": r["started_at"].isoformat() if r["started_at"] else None,
                        "total_s": r["total_s"], "result": RESULT_KO.get(r["result"], r["result"]), "raw": r["result"],
                        "stopped": stopped.get(r["run_id"], "단계 기록 없음") if r["result"] not in ("ok", None) else None})
    return {"period": period, "kpi": {"done": len(done), "stopped": len(ended) - len(done),
                                      "rate": round(100. * len(done) / len(ended), 1) if ended else None,
                                      "mean_cycle_s": round(sum(cycles) / len(cycles), 1) if cycles else None,
                                      "best_cycle_s": min(cycles) if cycles else None,
                                      "last_cycle_s": cycles[0] if cycles else None},
            "hours": hours, "history": history,
            "recent": [{"run_no": r["run_no"], "total_s": r["total_s"], "raw": r["result"]} for r in ended[:20]]}


ROUTES = {"/api/production": summary}
