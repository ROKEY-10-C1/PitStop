"""AMR 분석: 실행마다 구간 시간(events의 picked·docked·undocked·placed·charging), 안전 정지, 도킹 위치 오차."""
import json
import math
import os
import sys

from db import period_clause, rows

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..")))
from common.cell.layout import LAYOUT  # noqa: E402

LEGS = [("start", "picked", "입고 칸까지 · 차 들기"), ("picked", "docked", "B까지 입고 주행"),
        ("docked", "undocked", "B 도킹 유지(셀 작업)"), ("undocked", "placed", "출차 · 출고 받침대"),
        ("placed", "charging", "충전 칸 복귀")]
DOCK = (LAYOUT.dock_x, 0.0)      # B 도킹 목표(World). y·yaw 목표는 0


def _detail(d):
    if isinstance(d, dict):
        return d
    try:
        return json.loads(d) if d else {}
    except (TypeError, ValueError):
        return {}


def _per_run(run_ids):
    ev = rows("""select run_id, seq, sim_s, source, code, detail from events
                 where run_id = any(%s) order by run_id, seq""", (run_ids,))
    out = {}
    for e in ev:
        r = out.setdefault(e["run_id"], {"marks": {"start": 0.0}, "stops": [], "slow": 0, "nearest": None, "dock": None, "_stop": None})
        code, t, d = e["code"], e["sim_s"], _detail(e["detail"])
        if e["source"] == "amr" and code in ("picked", "docked", "undocked", "placed", "charging"):
            r["marks"].setdefault(code, t)            # 첫 번째만(같은 실행 안에서 다시 오면 무시)
        elif code == "work_station" and r["dock"] is None and d.get("pose"):
            x, y, yaw = (list(d["pose"]) + [0, 0, 0])[:3]
            r["dock"] = {"dx_mm": (x - DOCK[0]) * 1000, "dy_mm": (y - DOCK[1]) * 1000, "dyaw_deg": math.degrees(yaw)}
        elif code == "safety_stop":
            if r["_stop"] is None:
                r["_stop"] = t
            n = d.get("nearest_m")
            if n is not None:
                r["nearest"] = n if r["nearest"] is None else min(r["nearest"], n)
        elif code in ("safety_clear", "safety_slow"):
            if code == "safety_slow":
                r["slow"] += 1
            if r["_stop"] is not None:
                r["stops"].append({"at": r["_stop"], "dur": t - r["_stop"]})
                r["_stop"] = None
    return out


def summary(q):
    where = period_clause(q.get("period", "all"))
    runs = rows(f"""select run_id, run_no, result, total_s, started_at from runs
                    where {where} and result is not null order by started_at desc limit 60""")
    per = _per_run([r["run_id"] for r in runs]) if runs else {}
    table, legs = [], {a + ">" + b: [] for a, b, _ in LEGS}
    docks = []
    for r in runs:
        p = per.get(r["run_id"])
        if not p:
            continue
        m = p["marks"]
        row = {"run_id": str(r["run_id"]), "run_no": r["run_no"], "result": r["result"], "total_s": r["total_s"], "legs": {},
               "stops": len(p["stops"]), "stop_s": round(sum(s["dur"] for s in p["stops"]), 1), "slow": p["slow"],
               "nearest_m": p["nearest"], "dock": p["dock"]}
        for a, b, _ in LEGS:
            if a in m and b in m:
                row["legs"][a + ">" + b] = round(m[b] - m[a], 1)
                if r["result"] == "ok":
                    legs[a + ">" + b].append(m[b] - m[a])
        if p["dock"]:
            docks.append({"run_no": r["run_no"], **p["dock"]})
        table.append(row)
    ok = [t for t in table if t["result"] == "ok"]
    mean = lambda v: round(sum(v) / len(v), 1) if v else None
    return {"legs": [{"key": a + ">" + b, "name": n, "mean": mean(legs[a + ">" + b]),
                      "max": round(max(legs[a + ">" + b]), 1) if legs[a + ">" + b] else None} for a, b, n in LEGS],
            "kpi": {"runs": len(table), "stops_per_run": mean([t["stops"] for t in table]),
                    "stop_s_per_run": mean([t["stop_s"] for t in table]),
                    "nearest_m": min((t["nearest_m"] for t in table if t["nearest_m"] is not None), default=None),
                    "mean_drive_s": mean([t["legs"].get("picked>docked") for t in ok if t["legs"].get("picked>docked")])},
            "runs": table, "docks": docks, "dock_target": {"x": DOCK[0], "y": DOCK[1]}}


def safety(q):
    """한 실행의 안전 상태 변화(clear·slow·stop)와 정지 구간."""
    ev = rows("""select sim_s, code, detail from events where run_id = %s and source in ('safety', 'amr', 'work_station', 'amr_release')
                 order by seq""", (q.get("run"),))
    out = []
    for e in ev:
        d = _detail(e["detail"])
        out.append({"t": e["sim_s"], "code": e["code"], "field": d.get("field"), "nearest_m": d.get("nearest_m")})
    return {"events": out}


ROUTES = {"/api/amr": summary, "/api/amr/safety": safety}
