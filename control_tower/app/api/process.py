"""공정 분석: 한 실행의 장치별 시간표(간트), 병목 경로(추정), 단계별 시간 분포(p50·p95)."""
from db import RETRY_CODES, period_clause, rows

LANES = [("amr", "AMR"),
         ("mount_left", "좌측 장착"), ("rail_left", "좌측 장착 캐리지"), ("fasten_left", "좌측 체결"), ("fasten_rail_left", "좌측 체결 캐리지"),
         ("mount_right", "우측 장착"), ("rail_right", "우측 장착 캐리지"), ("fasten_right", "우측 체결"), ("fasten_rail_right", "우측 체결 캐리지")]
STEP_KO = {"prepare": "준비", "wait_tire": "타이어 대기", "pick": "파지", "stage": "세워 대기", "transfer": "허브로 이동",
           "align": "정렬", "insert": "삽입", "release": "놓기", "home": "복귀", "judge": "장착 판정", "tighten": "체결",
           "reload": "너트 재장전", "inbound": "입고", "cell_work": "B 도킹 유지", "outbound": "출차·출고", "return": "충전 복귀",
           "P+:move": "P+ 이동", "P0:move": "P0 이동", "F:move": "F 이동", "R:move": "R 이동", "tire_wait": "타이어 오기 전 재전송",
           "docked_to_picked": "도킹 → 집기(구형 기록)", "undocked_to_picked": "도킹 해제 → 집기(구형 기록)"}
KIND_KO = {"amr": "AMR", "mount": "장착", "rail": "장착 캐리지", "fasten": "체결", "fasten_rail": "체결 캐리지"}
AFTER_CELL = ("outbound", "return")       # 셀 작업이 끝난 뒤의 AMR 이동: 셀 병목 계산에서 뺀다


def _kind(actor):
    for k in ("fasten_rail", "mount", "fasten", "rail", "amr"):
        if actor.startswith(k):
            return k
    return actor


def _critical(bars):
    """마지막에 끝난 셀 작업에서 거꾸로, 시작 직전에 끝난 작업을 이어 붙인다(같은 장치 우선). 기록상 추정."""
    cell = [b for b in bars if not b["fail"] and not (b["lane"] == "amr" and b["step"] in AFTER_CELL)]
    if not cell:
        return []
    cur = max(cell, key=lambda b: b["end"])
    path = [cur]
    while True:
        prev = [b for b in cell if b["end"] <= cur["start"] + 0.3 and b is not cur and b["start"] < cur["start"]]
        if not prev:
            break
        best_end = max(b["end"] for b in prev)
        near = [b for b in prev if b["end"] >= best_end - 0.3]
        cur = next((b for b in near if b["lane"] == cur["lane"]), near[0])
        path.append(cur)
    path.reverse()
    out, t = [], None
    for b in path:
        if t is not None and b["start"] - t > 0.5:
            out.append({"lane": None, "label": "대기(기록 없는 구간)", "start": t, "end": b["start"]})
        out.append({"lane": b["lane"], "label": "%s %s" % (b["wheel"] or "", STEP_KO.get(b["step"], b["step"])), "start": b["start"], "end": b["end"]})
        t = b["end"]
    return out


def timeline(q):
    run_id = q.get("run")
    run = rows("select run_no, result, total_s, started_at from runs where run_id = %s", (run_id,))
    if not run:
        return {"error": "실행을 찾을 수 없습니다"}
    raw = rows("""select actor, wheel, step, attempt, start_s, coalesce(duration_s, 0) as dur, result, fail_code
                  from step_results where run_id = %s order by start_s""", (run_id,))
    bars, waits = [], {}
    for r in raw:
        if r["fail_code"] in RETRY_CODES:        # 재전송 수백 줄 → 장치·바퀴마다 '타이어 대기' 막대 하나
            w = waits.setdefault((r["actor"], r["wheel"]), [r["start_s"], r["start_s"] + r["dur"], 0])
            w[1], w[2] = max(w[1], r["start_s"] + r["dur"]), w[2] + 1
            continue
        bars.append({"lane": r["actor"], "wheel": r["wheel"] if r["wheel"] != "-" else "", "step": r["step"],
                     "start": r["start_s"], "end": r["start_s"] + r["dur"], "fail": r["result"] == "fail",
                     "code": r["fail_code"], "attempt": r["attempt"]})
    for (actor, wheel), (a, b, n) in waits.items():
        bars.append({"lane": actor, "wheel": wheel, "step": "tire_wait", "start": a, "end": b, "fail": False, "code": None,
                     "attempt": n, "wait": True})
    for b in bars:
        b["label"] = STEP_KO.get(b["step"], b["step"])
    cell = [b for b in bars if b["lane"] != "amr" and not b.get("wait")]
    work = [b for b in bars if b["lane"] == "amr" and b["step"] == "cell_work"]
    tire_wait = sum(b["end"] - b["start"] for b in bars if b.get("wait"))
    # 장치별 바쁜 시간(겹침 없음) / 셀 작업 시간
    span = (min(b["start"] for b in cell), max(b["end"] for b in cell)) if cell else (0, 0)
    busy = {}
    for lane, _ in LANES:
        iv = sorted((b["start"], b["end"]) for b in bars if b["lane"] == lane and not b.get("wait")
                    and not (lane == "amr" and b["step"] in AFTER_CELL))
        tot, cs, ce = 0., None, None
        for s, e in iv:
            if ce is None or s > ce:
                if ce is not None:
                    tot += ce - cs
                cs, ce = s, e
            else:
                ce = max(ce, e)
        busy[lane] = round(tot + ((ce - cs) if ce is not None else 0), 1)
    r = run[0]
    return {"run": {"run_no": r["run_no"], "result": r["result"], "total_s": r["total_s"]},
            "lanes": [{"id": k, "name": n, "busy_s": busy[k]} for k, n in LANES], "bars": bars,
            "critical": _critical(bars),
            "kpi": {"cycle_s": r["total_s"], "cell_s": round(span[1] - span[0], 1) if cell else None,
                    "dock_s": round(work[0]["end"] - work[0]["start"], 1) if work else None,
                    "tire_wait_s": round(tire_wait, 1), "fails": sum(1 for b in bars if b["fail"])},
            "end": max((b["end"] for b in bars), default=0)}


def stats(q):
    """성공 실행의 단계별 시간 분포. 정체 기준(model.STALL_LIMIT_S)을 정할 때 쓴다."""
    where = period_clause(q.get("period", "all"))
    out = rows(f"""select actor, step, count(*) as n, avg(duration_s)::float as mean,
                   percentile_cont(0.5) within group (order by duration_s)::float as p50,
                   percentile_cont(0.95) within group (order by duration_s)::float as p95, max(duration_s)::float as max
                   from step_results where result = 'done' and run_id in (select run_id from runs where result = 'ok' and {where})
                   group by 1, 2""")
    merged = {}
    for r in out:                     # 좌우를 합쳐 장치 종류 단위로
        k = (_kind(r["actor"]), r["step"])
        m = merged.setdefault(k, {"kind": KIND_KO.get(k[0], k[0]), "step": STEP_KO.get(k[1], k[1]), "raw_step": k[1], "n": 0,
                                  "mean": 0., "p50": [], "p95": [], "max": 0.})
        m["mean"] = (m["mean"] * m["n"] + r["mean"] * r["n"]) / (m["n"] + r["n"])
        m["n"] += r["n"]
        m["p50"].append(r["p50"]); m["p95"].append(r["p95"]); m["max"] = max(m["max"], r["max"])
    rows_out = []
    for m in merged.values():
        m["p50"], m["p95"] = max(m["p50"]), max(m["p95"])      # 좌우 중 느린 쪽
        rows_out.append(m)
    rows_out.sort(key=lambda m: -m["p95"])
    try:
        from model import STALL_LIMIT_S
    except ImportError:
        STALL_LIMIT_S = {}
    for m in rows_out:
        key = "frail" if m["kind"] == "체결 캐리지" else m["raw_step"]
        key = "move" if m["kind"] == "장착 캐리지" else key
        m["limit"] = STALL_LIMIT_S.get(key)
    return {"steps": rows_out}


ROUTES = {"/api/process/timeline": timeline, "/api/process/stats": stats}
