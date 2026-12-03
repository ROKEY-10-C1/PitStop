"""공정 분석: 한 실행의 장치별 시간표(간트), 병목 경로(추정), 단계별 시간 분포(p50·p95)."""
from db import RETRY_CODES, period_clause, rows

LANES = [("amr", "AMR"),
         ("mount_left", "장착 좌"), ("mount_right", "장착 우"), ("fasten_left", "체결 좌"), ("fasten_right", "체결 우"),
         ("rail_left", "장착 캐리지 좌"), ("rail_right", "장착 캐리지 우"), ("fasten_rail_left", "체결 캐리지 좌"), ("fasten_rail_right", "체결 캐리지 우")]
STEP_KO = {"prepare": "준비", "wait_tire": "타이어 대기", "pick": "파지", "stage": "세워 대기", "transfer": "허브로 이동",
           "align": "정렬", "insert": "삽입", "release": "놓기", "home": "복귀", "judge": "장착 판정", "tighten": "체결",
           "reload": "너트 재장전", "inbound": "입고", "cell_work": "B 도킹 유지", "outbound": "출차·출고", "return": "충전 복귀",
           "P+:move": "P+ 이동", "P0:move": "P0 이동", "F:move": "F 이동", "R:move": "R 이동", "tire_wait": "타이어 오기 전 재전송",
           "docked_to_picked": "도킹 → 집기(구형 기록)", "undocked_to_picked": "도킹 해제 → 집기(구형 기록)",
           "docked_to_fault": "도킹 중 고장", "move": "캐리지 이동"}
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


# 시간표에 보일 작업 묶음: 단계 → (묶음 이름, 색 종류). 같은 장치에서 이어지는 같은 묶음은 막대 하나로 합친다
PHASE = {"prepare": ("파지", "mount"), "wait_tire": ("파지", "mount"), "pick": ("파지", "mount"), "stage": ("파지", "mount"),
         "transfer": ("장착", "mount"), "align": ("장착", "mount"), "insert": ("장착", "mount"), "release": ("장착", "mount"),
         "home": ("장착", "mount"), "judge": ("장착", "mount"),
         "tighten": ("체결", "fasten"), "reload": ("재장전", "reload"),
         "inbound": ("입고", "amr"), "cell_work": ("도킹 유지", "amr"), "outbound": ("출차·출고", "amr"), "return": ("충전 복귀", "amr"),
         "tire_wait": ("타이어 대기", "wait")}
GAP_S = 1.0          # 셀 작업 중 같은 장치의 빈 시간이 이보다 길면 '대기' 막대


def _phases(bars, crit):
    """단계 막대를 작업 묶음으로 합치고, 셀 작업 구간 안의 빈 시간을 '대기'로 채운다."""
    out = {}
    for b in sorted(bars, key=lambda b: b["start"]):
        if b["lane"].startswith(("rail", "fasten_rail")):
            name, kind = b["label"], "rail"
        else:
            name, kind = PHASE.get(b["step"], (b["label"], "mount"))
        if b["fail"]:
            name, kind = name + " 실패", "fail"
        wheel = b["wheel"] or ""
        if kind in ("mount", "fasten") and name in ("장착", "체결") and wheel:
            name = ("전륜 " if wheel.startswith("F") else "후륜 ") + name
        lane = out.setdefault(b["lane"], [])
        last = lane[-1] if lane else None
        is_crit = "%s|%s" % (b["lane"], b["start"]) in crit
        if last and last["name"] == name and last["wheel"] == wheel and kind not in ("fail", "wait") and b["start"] - last["end"] < GAP_S:
            last["end"] = max(last["end"], b["end"])
            last["steps"].append("%s %.1f s" % (b["label"], b["end"] - b["start"]))
            last["crit"] = last["crit"] or is_crit
        else:
            lane.append({"lane": b["lane"], "name": name, "kind": kind, "wheel": wheel, "start": b["start"], "end": b["end"],
                         "steps": ["%s %.1f s" % (b["label"] + (" · " + b["code"] if b["code"] else ""), b["end"] - b["start"])],
                         "crit": is_crit})
    cell = [p for ps in out.values() for p in ps if p["kind"] not in ("amr", "wait")]
    if cell:
        lo, hi = min(p["start"] for p in cell), max(p["end"] for p in cell)
        for lane, ps in out.items():
            if lane == "amr" or lane.startswith(("rail", "fasten_rail")):
                continue
            gaps = []
            work = [p for p in ps if p["kind"] != "wait"]
            for a, b in zip(work, work[1:]):
                if b["start"] - a["end"] > GAP_S and a["end"] >= lo and b["start"] <= hi:
                    gaps.append({"lane": lane, "name": "대기", "kind": "idle", "wheel": "", "start": a["end"], "end": b["start"],
                                 "steps": ["다음 작업 전 빈 시간 %.1f s" % (b["start"] - a["end"])], "crit": False})
            ps.extend(gaps)
    return [p for ps in out.values() for p in ps]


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
    crit_path = _critical(bars)
    return {"run": {"run_no": r["run_no"], "result": r["result"], "total_s": r["total_s"]},
            "lanes": [{"id": k, "name": n, "busy_s": busy[k]} for k, n in LANES], "bars": bars,
            "critical": crit_path, "phases": _phases(bars, {"%s|%s" % (c["lane"], c["start"]) for c in crit_path if c["lane"]}),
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
