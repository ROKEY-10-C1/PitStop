"""실험 및 비교: 두 실행(A 기준, B 비교)의 사이클·구간·단계 시간 차이. 원격 파라미터 실험은 관제(수신 전용)에 두지 않는다."""
from api.process import LANES, timeline

LANE_KO = dict(LANES)


def _steps(t):
    out = {}
    for b in t["bars"]:
        if b["fail"]:
            continue
        k = (b["lane"], b["wheel"], b["step"])
        out[k] = out.get(k, 0.) + (b["end"] - b["start"])
    return out


def compare(q):
    a, b = timeline({"run": q.get("a")}), timeline({"run": q.get("b")})
    if "error" in a or "error" in b:
        return {"error": a.get("error") or b.get("error")}
    sa, sb = _steps(a), _steps(b)
    rows = []
    both = lambda k: k in sa and k in sb          # 한쪽에만 있는 단계(중단 실행 등)는 차이를 세지 않고 뒤로
    for k in sorted(set(sa) | set(sb), key=lambda k: (not both(k), -abs(sb.get(k, 0) - sa.get(k, 0)))):
        lane, wheel, step = k
        label = next((x["label"] for x in a["bars"] + b["bars"] if (x["lane"], x["wheel"], x["step"]) == k), step)
        rows.append({"device": LANE_KO.get(lane, lane), "wheel": wheel, "step": label,
                     "a": round(sa[k], 1) if k in sa else None, "b": round(sb[k], 1) if k in sb else None,
                     "diff": round(sb[k] - sa[k], 1) if both(k) else None})
    kpi = [{"name": n, "a": a["kpi"][key], "b": b["kpi"][key]} for key, n in
           (("cycle_s", "사이클"), ("cell_s", "셀 작업"), ("dock_s", "B 도킹 유지"), ("tire_wait_s", "타이어 대기"))]
    busy = [{"name": la["name"], "a": la["busy_s"], "b": lb["busy_s"]} for la, lb in zip(a["lanes"], b["lanes"])]
    return {"a": a["run"], "b": b["run"], "kpi": kpi, "busy": busy, "steps": rows[:60]}


ROUTES = {"/api/experiment/compare": compare}
