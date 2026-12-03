"""데이터 분석: 여러 실행에 걸친 추세·원인 상관·정체 기준 산정·실패 패턴·데이터 품질, CSV 내보내기."""
import csv
import io
import math

from api.amr import _per_run
from api.process import STEP_KO
from api.production import ACTOR_KO
from db import RETRY_CODES, period_clause, rows

MIN_N = 8            # 상관은 성공 실행이 이보다 적으면 '표본 적음'으로 표시
# DB 단계 시간에 재전송 대기가 빠진 단계: 정체 기준은 공급 지연을 감안해 지금 값을 유지한다
KEEP_LIMIT = {"wait_tire": "DB 시간은 재전송(not_at_pick) 대기를 빼고 잰다. 타이어 공급 지연을 감안해 지금 기준 유지",
              "prepare": "타이어가 오기 전 재전송은 따로 센다. 지금 기준 유지"}
FACTORS = [("tire_wait_s", "타이어 대기"), ("drive_s", "AMR 입고 주행"), ("dock_s", "B 도킹 유지"),
           ("mount_s", "장착 작업(한쪽 최대)"), ("fasten_s", "체결·재장전(한쪽 최대)"), ("stop_s", "AMR 안전 정지 시간"),
           ("outbound_s", "출차·출고")]


def _runs(period):
    """끝난 실행마다 사이클과 구성 요소(초). 성공·중단 모두."""
    runs = rows(f"""select run_id, run_no, started_at, result, total_s from runs
                    where {period_clause(period)} and result is not null order by started_at""")
    if not runs:
        return []
    ids = [r["run_id"] for r in runs]
    wait = {r["run_id"]: r["s"] for r in rows("""
        select run_id, max(span) as s from (select run_id, actor, wheel, max(start_s + coalesce(duration_s, 0)) - min(start_s) as span
        from step_results where run_id = any(%s) and fail_code = any(%s) group by 1, 2, 3) x group by 1""", (ids, list(RETRY_CODES)))}
    work = {}
    for r in rows("""select run_id, actor, sum(duration_s) as s from step_results
                     where run_id = any(%s) and result = 'done' and (actor like 'mount%%' or actor like 'fasten\\_l%%' or actor like 'fasten\\_r%%')
                     group by 1, 2""", (ids,)):
        k = "mount_s" if r["actor"].startswith("mount") else "fasten_s"
        w = work.setdefault(r["run_id"], {})
        w[k] = max(w.get(k, 0), r["s"] or 0)
    amr = _per_run(ids)
    out = []
    for r in runs:
        a = amr.get(r["run_id"], {"marks": {}, "stops": []})
        m = a["marks"]
        leg = lambda x, y: (m[y] - m[x]) if x in m and y in m else None
        out.append({"run_id": str(r["run_id"]), "run_no": r["run_no"], "day": r["started_at"].strftime("%m-%d"),
                    "started_at": r["started_at"].isoformat(), "result": r["result"], "cycle_s": r["total_s"],
                    "tire_wait_s": wait.get(r["run_id"]), "drive_s": leg("picked", "docked"), "dock_s": leg("docked", "undocked"),
                    "outbound_s": leg("undocked", "placed"), "stop_s": sum(s["dur"] for s in a["stops"]),
                    **work.get(r["run_id"], {})})
    return out


def _rank(v):
    order = sorted(range(len(v)), key=lambda i: v[i])
    r = [0.] * len(v)
    i = 0
    while i < len(order):                      # 같은 값은 평균 순위
        j = i
        while j + 1 < len(order) and v[order[j + 1]] == v[order[i]]:
            j += 1
        for k in range(i, j + 1):
            r[order[k]] = (i + j) / 2
        i = j + 1
    return r


def _robust(xs, ys):
    """순위 상관(Spearman)과 중앙값 기울기(Theil–Sen). 이상값 하나가 결과를 좌우하지 않게 한다."""
    pts = [(x, y) for x, y in zip(xs, ys) if x is not None and y is not None]
    if len(pts) < 3:
        return None, None, len(pts)
    r, _, _ = _pearson(_rank([p[0] for p in pts]), _rank([p[1] for p in pts]))
    slopes = sorted((b[1] - a[1]) / (b[0] - a[0]) for i, a in enumerate(pts) for b in pts[i + 1:] if b[0] != a[0])
    return r, (slopes[len(slopes) // 2] if slopes else None), len(pts)


def _pearson(xs, ys):
    pts = [(x, y) for x, y in zip(xs, ys) if x is not None and y is not None]
    if len(pts) < 3:
        return None, None, len(pts)
    mx, my = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    if sxx == 0 or syy == 0:
        return None, None, len(pts)
    return sxy / math.sqrt(sxx * syy), sxy / sxx, len(pts)


def trend(q):
    data = _runs(q.get("period", "all"))
    ok = [r for r in data if r["result"] == "ok"]
    days = {}
    for r in data:
        d = days.setdefault(r["day"], {"day": r["day"], "ok": 0, "bad": 0, "cycles": []})
        d["ok" if r["result"] == "ok" else "bad"] += 1
        if r["result"] == "ok" and r["cycle_s"]:
            d["cycles"].append(r["cycle_s"])
    for d in days.values():
        c = d.pop("cycles")
        d["mean_cycle_s"] = round(sum(c) / len(c), 1) if c else None
    return {"runs": data, "days": list(days.values()),
            "kpi": {"runs": len(data), "ok": len(ok), "best": min((r["cycle_s"] for r in ok if r["cycle_s"]), default=None),
                    "first_ok": ok[0]["cycle_s"] if ok else None, "last_ok": ok[-1]["cycle_s"] if ok else None}}


def causes(q):
    """성공 실행의 사이클과 각 구성 요소의 상관(r)과 기울기(구성 요소 1 s당 사이클 s)."""
    ok = [r for r in _runs(q.get("period", "all")) if r["result"] == "ok" and r["cycle_s"]]
    out = []
    for key, name in FACTORS:
        r, slope, n = _robust([x.get(key) for x in ok], [x["cycle_s"] for x in ok])
        vals = [x.get(key) for x in ok if x.get(key) is not None]
        pts = [(x.get(key), x["cycle_s"]) for x in ok if x.get(key) is not None]
        icpt = sorted(y - slope * v for v, y in pts)[len(pts) // 2] if slope is not None and pts else None
        out.append({"key": key, "name": name, "r": r, "slope": slope, "intercept": icpt, "n": n, "few": n < MIN_N,
                    "mean": sum(vals) / len(vals) if vals else None, "max": max(vals) if vals else None})
    out.sort(key=lambda f: (f["few"], -(abs(f["r"]) if f["r"] is not None else -1)))
    return {"factors": out, "points": [{k: x.get(k) for k in ["run_no", "cycle_s"] + [f for f, _ in FACTORS]} for x in ok],
            "mean_cycle_s": sum(x["cycle_s"] for x in ok) / len(ok) if ok else None}


def stall(q):
    """정체 기준 제안: 성공 실행의 단계 시간 p95·p99에서 max(1.5×p99, p95+10 s)를 5 s 단위로 올림."""
    stats = rows(f"""select actor, step, count(*) as n,
                     percentile_cont(0.5) within group (order by duration_s)::float as p50,
                     percentile_cont(0.95) within group (order by duration_s)::float as p95,
                     percentile_cont(0.99) within group (order by duration_s)::float as p99, max(duration_s)::float as max
                     from step_results where result = 'done' and actor <> 'amr'
                     and run_id in (select run_id from runs where result = 'ok' and {period_clause(q.get("period", "all"))})
                     group by 1, 2""")
    try:
        from model import STALL_LIMIT_S
    except ImportError:
        STALL_LIMIT_S = {}
    merged = {}
    for s in stats:
        key = "frail" if s["actor"].startswith("fasten_rail") else "move" if s["actor"].startswith("rail") else s["step"]
        m = merged.setdefault(key, {"key": key, "n": 0, "p50": 0, "p95": 0, "p99": 0, "max": 0})
        m["n"] += s["n"]
        for k in ("p50", "p95", "p99", "max"):
            m[k] = max(m[k], s[k] or 0)
    out = []
    for key, m in merged.items():
        suggest = 5 * math.ceil(max(1.5 * m["p99"], m["p95"] + 10) / 5)
        cur = STALL_LIMIT_S.get(key)
        if key in KEEP_LIMIT:
            suggest, note = cur, KEEP_LIMIT[key]
        else:
            note = None if cur is None else "너무 짧음 · 정상 작업도 알람" if cur < m["p99"] else \
                "여유 큼 · 정체를 늦게 잡음" if cur > 3 * suggest else "적당"
        out.append({**m, "name": {"move": "장착 캐리지 이동", "frail": "체결 캐리지 이동"}.get(key, STEP_KO.get(key, key)),
                    "current": cur, "suggest": suggest, "note": note, "keep": key in KEEP_LIMIT})
    order = list(STALL_LIMIT_S)
    out.sort(key=lambda m: order.index(m["key"]) if m["key"] in order else 99)
    return {"steps": out, "rule": "제안 = max(1.5 × p99, p95 + 10 s), 5 s 단위 올림 · 반영은 services/control_tower/app/model.py STALL_LIMIT_S"}


def failures(q):
    where = period_clause(q.get("period", "all"))
    bad = rows(f"select run_id, run_no, result from runs where {where} and result in ('aborted', 'fault')")
    ids = [r["run_id"] for r in bad]
    stop = {}
    if ids:
        for f in rows("""select distinct on (run_id) run_id, actor, step, fail_code from step_results
                         where run_id = any(%s) and result = 'fail' and coalesce(fail_code, '') <> all(%s)
                         order by run_id, start_s desc""", (ids, list(RETRY_CODES))):
            stop[f["run_id"]] = ("%s %s 실패" % (ACTOR_KO.get(f["actor"], f["actor"]), STEP_KO.get(f["step"], f["step"])), f["fail_code"])
        for x in rows("""select distinct on (run_id) run_id, actor, step from step_results where run_id = any(%s)
                         order by run_id, start_s desc""", (ids,)):
            stop.setdefault(x["run_id"], ("%s %s 뒤 기록 끊김" % (ACTOR_KO.get(x["actor"], x["actor"]), STEP_KO.get(x["step"], x["step"])), "기록 끊김"))
    groups = {}
    for r in bad:
        where_, code = stop.get(r["run_id"], ("단계 기록 없음", "기록 없음"))
        g = groups.setdefault(where_, {"where": where_, "code": code, "n": 0, "runs": []})
        g["n"] += 1
        g["runs"].append(r["run_no"])
    codes = rows(f"""select fail_code, actor, count(*) as n from step_results where result = 'fail'
                     and run_id in (select run_id from runs where {where}) group by 1, 2 order by n desc""")
    ended = rows(f"select count(*) as n from runs where {where} and result is not null")[0]["n"]
    return {"groups": sorted(groups.values(), key=lambda g: -g["n"]), "bad": len(bad), "ended": ended,
            "codes": [{"code": c["fail_code"], "device": ACTOR_KO.get(c["actor"], c["actor"]), "n": c["n"],
                       "retry": c["fail_code"] in RETRY_CODES} for c in codes]}


def quality(q):
    """기록이 빠졌거나 어긋난 곳. 각 줄 = 점검 항목, 건수, 해당 실행, 영향."""
    checks = []

    def add(name, sql, impact, args=()):
        r = rows(sql, args)
        checks.append({"name": name, "n": len(r), "runs": [x.get("run_no") for x in r][:20], "impact": impact})

    add("끝나지 않은 실행(ended_at 없음)", "select run_no from runs where ended_at is null and started_at < now() - interval '1 hour' order by run_no",
        "생산 실적에서 '진행 중'으로 남는다. collector가 중간에 꺼졌을 가능성")
    add("성공인데 complete가 아님", "select run_no from runs where result = 'ok' and complete is not true order by run_no",
        "성공 집계와 완전성 표시가 어긋난다")
    add("단계 기록이 없는 실행", "select run_no from runs r where not exists (select 1 from step_results s where s.run_id = r.run_id) order by run_no",
        "공정 분석·실패 패턴에서 빠진다")
    add("성공 실행인데 바퀴 결과가 4개가 아님", """select r.run_no from runs r left join wheel_results w using (run_id) where r.result = 'ok'
        group by r.run_no having count(w.*) <> 4 order by r.run_no""", "품질 관리 바퀴 합격률이 틀어진다")
    add("짝 없는 응답(orphan_state)", "select distinct r.run_no from events e join runs r using (run_id) where e.code = 'orphan_state' order by r.run_no",
        "명령 없이 온 state. 수집 시작 전 응답이거나 시퀀서·셀 불일치")
    add("타이어 판별 시간 초과", "select distinct r.run_no from tire_inspections t join runs r using (run_id) where t.decision = 'timeout' order by r.run_no",
        "판별 노드가 응답하지 않아 판정 없이 통과")
    m = rows("select count(*) filter (where metrics is null or metrics::text = '{}') as empty, count(*) as n from step_results")[0]
    checks.append({"name": "측정값(metrics)이 빈 단계", "n": m["empty"], "of": m["n"], "runs": [],
                   "impact": "정밀도·비전 정확도를 DB로 볼 수 없다(체결 ctrl 측정값을 step_results.metrics에 실으면 해결)"})
    return {"checks": checks}


def export(q):
    """CSV 내보내기: kind = runs(실행별 구성 요소) | steps(단계 기록) | stall(정체 기준 제안)."""
    kind, period = q.get("kind", "runs"), q.get("period", "all")
    if kind == "steps":
        data = rows(f"""select r.run_no, s.actor, s.wheel, s.step, s.attempt, s.start_s, s.duration_s, s.result, s.fail_code
                        from step_results s join runs r using (run_id) where {period_clause(period, "r.started_at")}
                        and coalesce(s.fail_code, '') <> all(%s) order by r.run_no, s.start_s""", (list(RETRY_CODES),))
    elif kind == "stall":
        data = stall(q)["steps"]
    else:
        data = [{k: v for k, v in r.items() if k != "run_id"} for r in _runs(period)]
    buf = io.StringIO()
    if data:
        w = csv.DictWriter(buf, fieldnames=list(data[0].keys()))
        w.writeheader()
        w.writerows(data)
    return {"_csv": "﻿" + buf.getvalue(), "_name": "cn7_%s_%s.csv" % (kind, period)}


ROUTES = {"/api/analysis/trend": trend, "/api/analysis/causes": causes, "/api/analysis/stall": stall,
          "/api/analysis/failures": failures, "/api/analysis/quality": quality, "/api/analysis/export": export}
