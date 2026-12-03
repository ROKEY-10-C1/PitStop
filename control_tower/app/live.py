"""개발자 페이지용 실시간 모음(ROS 모름): 토픽 수신 주기, 관절 상태, 체결 정밀도, 비전 서비스 응답.

server.py가 콜백에서 넣고, /api/live/<이름>이 꺼낸다. 셀에는 아무것도 보내지 않는다.
"""
import json
import time
from collections import deque

try:                                   # 체결 허용치는 체결 코드 한 곳(wheel_fasten_sim/config.py Settings)에서 읽는다
    from wheel_fasten_sim.config import Settings as _S
    _s = _S()
    TOL = {"seat_error_mm": _s.seat_error * 1000, "position_error_mm": _s.entry_error * 1000, "axis_error_deg": _s.axis_error_deg,
           "pattern_error_deg": _s.pattern_error_deg, "wheel_gap_mm": _s.wheel_gap * 1000, "wheel_tilt_deg": _s.wheel_tilt_deg,
           "min_stud_protrusion_mm": -_s.stud_protrusion * 1000, "nut_drift_mm": _s.seat_error * 1000}
except Exception:                      # noqa: BLE001  체결 코드를 못 읽으면 허용치 칸만 비운다
    TOL = {}
METRIC_KO = {"seat_error_mm": ("너트 안착 위치 오차", "mm"), "nut_drift_mm": ("체결 뒤 너트 밀림", "mm"),
             "position_error_mm": ("진입 위치 오차", "mm"), "axis_error_deg": ("공구 축 기울기", "°"),
             "pattern_error_deg": ("너트 패턴 위상 오차", "°"), "wheel_gap_mm": ("휠-허브 틈", "mm"),
             "wheel_tilt_deg": ("휠 기울기", "°"), "min_stud_protrusion_mm": ("스터드 최소 돌출", "mm")}
JOINT_HZ_KEEP = 5          # 관절 기록은 50 Hz를 5 Hz로 솎아 30 s만 둔다
JOINT_KEEP_S = 30


class Live:
    def __init__(self):
        self.topics = {}                           # topic -> {"n", "first", "last", "stamps": deque}
        self.joints = {}                           # arm -> {"names", "pos", "vel", "eff", "max_vel", "max_eff", "hist", "t"}
        self.fasten = deque(maxlen=200)            # 체결 완료 1건 = 바퀴 하나의 측정값
        self._fasten_seen = set()
        self.vision = deque(maxlen=300)
        self.started = time.time()

    # ------------------------------------------------------------ 수신 주기(모든 구독 토픽)
    def seen(self, topic):
        now = time.time()
        s = self.topics.setdefault(topic, {"n": 0, "first": now, "last": now, "stamps": deque(maxlen=60)})
        s["n"] += 1
        s["last"] = now
        s["stamps"].append(now)

    def topic_view(self, expected=None):
        now, out = time.time(), []
        names = set(self.topics) | set(expected or {})
        for t in sorted(names):
            s = self.topics.get(t)
            if not s:
                out.append({"topic": t, "n": 0, "hz": None, "age_s": None, "expect_hz": (expected or {}).get(t)})
                continue
            st = [x for x in s["stamps"] if now - x < 10]
            hz = (len(st) - 1) / (st[-1] - st[0]) if len(st) > 2 and st[-1] > st[0] else None
            out.append({"topic": t, "n": s["n"], "hz": round(hz, 1) if hz else None, "age_s": round(now - s["last"], 1),
                        "expect_hz": (expected or {}).get(t)})
        return out

    # ------------------------------------------------------------ 관절
    def on_joint(self, arm, names, pos, vel, eff, t):
        j = self.joints.get(arm)
        if j is None or j["names"] != list(names):
            j = self.joints[arm] = {"names": list(names), "max_vel": [0.] * len(names), "max_eff": [0.] * len(names),
                                    "hist": deque(maxlen=JOINT_HZ_KEEP * JOINT_KEEP_S), "last_keep": 0.}
        j.update(pos=list(pos), vel=list(vel), eff=list(eff), t=t, wall=time.time())
        for i in range(len(names)):
            if i < len(vel):
                j["max_vel"][i] = max(j["max_vel"][i], abs(vel[i]))
            if i < len(eff):
                j["max_eff"][i] = max(j["max_eff"][i], abs(eff[i]))
        if time.time() - j["last_keep"] >= 1. / JOINT_HZ_KEEP:
            j["last_keep"] = time.time()
            j["hist"].append({"t": t, "pos": [round(p, 4) for p in pos], "eff": [round(e, 2) for e in eff]})

    def joint_view(self):
        arms = []
        for arm, j in sorted(self.joints.items()):
            arms.append({"arm": arm, "names": j["names"], "pos": j["pos"], "vel": j["vel"], "eff": j["eff"],
                         "max_vel": j["max_vel"], "max_eff": j["max_eff"], "age_s": round(time.time() - j["wall"], 1),
                         "hist": list(j["hist"])})
        return {"arms": arms, "keep_s": JOINT_KEEP_S}

    def reset_joint_peaks(self):
        for j in self.joints.values():
            j["max_vel"] = [0.] * len(j["names"])
            j["max_eff"] = [0.] * len(j["names"])

    # ------------------------------------------------------------ 체결 정밀도(feedback ctrl)
    def on_fasten_feedback(self, slot, data, order_id, sim_t):
        c = data.get("ctrl") if isinstance(data, dict) else None
        if not isinstance(c, dict) or c.get("operation") != "fasten" or c.get("state") not in ("DONE", "FAILED"):
            return
        key = (order_id, slot, c.get("corner"), c.get("state"))
        if key in self._fasten_seen:
            return
        self._fasten_seen.add(key)
        m = {k: c.get(k) for k in METRIC_KO if isinstance(c.get(k), (int, float))}
        self.fasten.append({"order": order_id, "slot": slot, "wheel": c.get("corner"), "state": c.get("state"),
                            "message": c.get("message"), "t": sim_t, "wall": time.time(), "m": m})

    def precision_view(self):
        rows = list(self.fasten)[::-1]
        stats = {}
        for k, (name, unit) in METRIC_KO.items():
            v = [r["m"][k] for r in rows if k in r["m"]]
            tol = TOL.get(k)
            if tol is not None and tol < 0:          # 최소값 기준(돌출): 값이 -tol 이상이어야 한다
                over = sum(1 for x in v if x < -tol)
            else:
                over = sum(1 for x in v if tol is not None and abs(x) > tol)
            stats[k] = {"name": name, "unit": unit, "n": len(v), "tol": abs(tol) if tol is not None else None,
                        "min_rule": tol is not None and tol < 0,
                        "mean": sum(v) / len(v) if v else None, "max": max(v, key=abs) if v else None, "over": over}
        return {"rows": rows, "stats": stats}

    # ------------------------------------------------------------ 비전 서비스 응답
    def on_vision(self, text):
        try:
            d = json.loads(text)
        except ValueError:
            return
        self.vision.append({"wall": time.time(), "fn": d.get("fn"), "ok": bool(d.get("ok")), "ms": d.get("compute_ms"),
                            "node": d.get("node"), "error": d.get("error")})

    def vision_view(self):
        by = {}
        for v in self.vision:
            f = by.setdefault(v["fn"] or "?", {"fn": v["fn"], "n": 0, "ok": 0, "ms": []})
            f["n"] += 1
            f["ok"] += v["ok"]
            if isinstance(v["ms"], (int, float)):
                f["ms"].append(v["ms"])
        out = []
        for f in by.values():
            ms = sorted(f.pop("ms"))
            f.update(p50=ms[len(ms) // 2] if ms else None, p95=ms[int(len(ms) * .95) - 1 if len(ms) > 1 else 0] if ms else None,
                     max=ms[-1] if ms else None)
            out.append(f)
        return {"fns": out, "recent": list(self.vision)[::-1][:40]}
