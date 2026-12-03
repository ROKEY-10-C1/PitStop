"""비전 분석(DB): 타이어 판별 점수 분포·NG 프레임, 손목 카메라 비전 실패(fail:vision) 위치."""
from db import period_clause, rows

TIRE_MODEL = "yolo:yolo11s"      # 지금 쓰는 타이어 판별 모델(이 이름으로 시작하는 기록만 분포·모델 표에 쓴다)
ACTOR_KO = {"mount_left": "좌측 장착", "mount_right": "우측 장착", "fasten_left": "좌측 체결", "fasten_right": "우측 체결"}


def summary(q):
    period = q.get("period", "all")
    tires = rows(f"""select decision, score, frames, ng_frames, model from tire_inspections
                     where {period_clause(period, "created_at")} and decision is not null""")
    bins = [{"lo": i / 10, "pass": 0, "reject": 0} for i in range(10)]
    current = [t for t in tires if (t["model"] or "").startswith(TIRE_MODEL)]
    for t in current:
        if t["score"] is None or t["decision"] not in ("pass", "reject"):
            continue
        bins[min(9, max(0, int(t["score"] * 10)))][t["decision"]] += 1
    models = {}
    for t in current:
        m = models.setdefault(t["model"] or "?", {"model": t["model"], "pass": 0, "reject": 0, "timeout": 0})
        m[t["decision"]] = m.get(t["decision"], 0) + 1
    ng = [t["ng_frames"] / t["frames"] for t in current if t["frames"] and t["ng_frames"] is not None and t["decision"] == "reject"]
    fails = rows(f"""select actor, wheel, step, count(*) as n from step_results
                     where fail_code = 'vision' and run_id in (select run_id from runs where {period_clause(period)})
                     group by 1, 2, 3 order by n desc""")
    attempts = rows(f"""select actor, step, count(*) as n, count(*) filter (where result = 'done') as ok from step_results
                        where step in ('pick', 'tighten') and coalesce(fail_code, '') not in ('not_at_pick', 'not_ready')
                        and run_id in (select run_id from runs where {period_clause(period)}) group by 1, 2""")
    return {"bins": bins, "models": list(models.values()), "model_prefix": TIRE_MODEL,
            "kpi": {"tires": len(tires), "timeouts": sum(1 for t in tires if t["decision"] == "timeout"),
                    "ng_ratio": round(100 * sum(ng) / len(ng), 1) if ng else None,
                    "vision_fails": sum(f["n"] for f in fails)},
            "fails": [{"device": ACTOR_KO.get(f["actor"], f["actor"]), "wheel": f["wheel"], "step": f["step"], "n": f["n"]} for f in fails],
            "attempts": [{"device": ACTOR_KO.get(a["actor"], a["actor"]), "step": a["step"], "n": a["n"], "ok": a["ok"]} for a in attempts]}


ROUTES = {"/api/vision": summary}
