"""품질 관리: 바퀴별 장착·체결 합격, 재시도, 타이어 판별(배출구 카메라) 결과와 실패 원인."""
from db import RETRY_CODES, period_clause, rows

WHEELS = ("FL", "FR", "RL", "RR")
DECISION_KO = {"pass": "정상", "reject": "불량 배출", "timeout": "판별 시간 초과"}
ACTOR_KO = {"mount_left": "좌측 장착", "mount_right": "우측 장착", "fasten_left": "좌측 체결", "fasten_right": "우측 체결",
            "rail_left": "좌측 장착 캐리지", "rail_right": "우측 장착 캐리지", "fasten_rail_left": "좌측 체결 캐리지",
            "fasten_rail_right": "우측 체결 캐리지", "amr": "AMR"}


def summary(q):
    period = q.get("period", "today")
    runs_in = f"run_id in (select run_id from runs where {period_clause(period)})"
    wheels = {r["wheel"]: r for r in rows(f"""
        select wheel, count(*) as n, count(*) filter (where mounted) as mounted, count(*) filter (where fastened) as fastened,
               coalesce(avg(retries), 0)::float as retries, avg(total_s) filter (where mounted and fastened)::float as mean_s
        from wheel_results where {runs_in} group by wheel""")}
    tires = rows(f"""
        select inspection_id, run_id, tire_id, vehicle, station, attempt, sim_s, ok, decision, score, model, created_at,
               frames, ng_frames from tire_inspections where {period_clause(period, "created_at")}
        order by created_at desc limit 300""")
    fails = rows(f"""
        select actor, wheel, step, fail_code, count(*) as n from step_results
        where {runs_in} and result = 'fail' and coalesce(fail_code, '') <> all(%s)
        group by 1, 2, 3, 4 order by n desc limit 20""", (list(RETRY_CODES),))
    retries = rows(f"""
        select actor, fail_code, count(*) as n from step_results
        where {runs_in} and result = 'fail' and fail_code = any(%s) group by 1, 2 order by n desc""", (list(RETRY_CODES),))

    n = sum(w["n"] for w in wheels.values())
    ok = sum(min(w["mounted"], w["fastened"]) for w in wheels.values())
    decided = [t for t in tires if t["decision"] in ("pass", "reject")]
    rejects = [t for t in decided if t["decision"] == "reject"]
    by_station = {}
    for t in tires:
        s = by_station.setdefault(t["station"], {"pass": 0, "reject": 0, "timeout": 0})
        s[t["decision"]] = s.get(t["decision"], 0) + 1
    return {
        "period": period,
        "kpi": {"wheels": n, "wheel_ok_rate": round(100. * ok / n, 1) if n else None,
                "tires": len(tires), "tire_reject_rate": round(100. * len(rejects) / len(decided), 1) if decided else None,
                "timeouts": sum(1 for t in tires if t["decision"] == "timeout"),
                "hard_fails": sum(f["n"] for f in fails)},
        "wheels": [{"wheel": w, **wheels.get(w, {"n": 0, "mounted": 0, "fastened": 0, "retries": 0, "mean_s": None})} for w in WHEELS],
        "stations": [{"station": w, **by_station.get(w, {"pass": 0, "reject": 0, "timeout": 0})} for w in WHEELS],
        "fails": [{"device": ACTOR_KO.get(f["actor"], f["actor"]), "wheel": f["wheel"], "step": f["step"],
                   "code": f["fail_code"], "n": f["n"]} for f in fails],
        "retries": [{"device": ACTOR_KO.get(r["actor"], r["actor"]), "code": r["fail_code"], "n": r["n"]} for r in retries],
        "tires": [{"at": t["created_at"].isoformat() if t["created_at"] else None, "vehicle": t["vehicle"], "station": t["station"],
                   "attempt": t["attempt"], "decision": DECISION_KO.get(t["decision"], t["decision"]), "raw": t["decision"],
                   "score": t["score"], "model": t["model"], "ng": "%s/%s" % (t["ng_frames"], t["frames"]) if t["frames"] else None}
                  for t in tires[:60]],
    }


ROUTES = {"/api/quality": summary}
