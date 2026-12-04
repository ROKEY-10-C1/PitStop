"""종합 관제 상태 모델: 토픽 문자열을 받아 화면에 그릴 상태(JSON)를 만든다.

ROS를 모른다(server.py가 받아 넣는다). 그래서 Isaac·ROS 없이 시험할 수 있다(tests/test_model.py).
토픽 이름은 common.contract / common.amr_topics, 위치는 common.cell.process에서 가져온다.
"""
import json
import time

from common.cell import process as P
from common.cell.fitment import BODY_LENGTH, BODY_WIDTH
from common.cell.layout import LAYOUT
from common.contract import SIDE_WHEELS, robot_slots

# 정체 기준(sim s): 명령을 보낸 뒤 이 시간 안에 응답이 없으면 정체. 값은 이 한 곳에서만 고친다.
STALL_LIMIT_S = {
    "prepare": 15, "wait_tire": 120, "pick": 30, "stage": 30, "transfer": 20, "align": 50, "insert": 20,
    "release": 15, "home": 15, "judge": 10, "tighten": 90, "reload": 60, "move": 45, "frail": 30,
}
STALL_DEFAULT_S = 60
# 실패가 아니라 "아직 아님"이라 시퀀서가 다시 보내는 응답(isaac/tools/cell_sequencer.py on_state)
RETRY_REASONS = {"not_at_pick": "타이어 판별 통과 대기", "not_ready": "설비 준비 대기"}
SILENT_S = 5.0          # feedback이 이만큼 안 오면 미수신

STEP_KO = {"prepare": "준비", "wait_tire": "타이어 대기", "pick": "파지", "stage": "세워 대기", "transfer": "허브로 이동",
           "align": "정렬", "insert": "삽입", "release": "놓기", "home": "복귀", "judge": "장착 판정",
           "tighten": "체결", "reload": "너트 재장전", "move": "캐리지 이동"}
SLOT_KO = {"mount_left": "좌측 장착", "mount_right": "우측 장착", "fasten_left": "좌측 체결", "fasten_right": "우측 체결",
           "rail_left": "좌측 장착 캐리지", "rail_right": "우측 장착 캐리지",
           "frail_left": "좌측 체결 캐리지", "frail_right": "우측 체결 캐리지"}
# 실패 사유 → (심각도, 원인 문장, 대응). README 7.2절과 같은 표.
FAIL_TEXT = {
    "vision": ("작업 중단", "손목 카메라가 대상을 찾지 못함", "비전 분석에서 시도 영상 확인, 인식 PC 응답 확인"),
    "not_at_pick": ("경고", "집을 위치에 타이어가 없음", "공급 벨트·불량 교체 확인"),
    "not_at_hub": ("작업 중단", "장착 로봇이 허브 작업 위치에 없음", "장착 캐리지 위치 확인"),
    "not_docked": ("작업 중단", "차가 B에 도킹되지 않음", "AMR 상태·도킹 확인"),
    "not_mounted": ("작업 중단", "가조립되지 않은 바퀴에 체결 요청", "장착 결과(판정) 확인"),
    "not_ready": ("경고", "설비가 아직 준비되지 않음", "반복되면 셀 준비 상태 확인"),
    "order": ("작업 중단", "장착 단계 순서 위반", "시퀀서 명령 순서 확인"),
    "fault": ("작업 중단", "장치 내부 고장", "해당 장치 로그 확인"),
}
EVENT_WARN = ("jam_retry", "jam_backed", "stud_unconfirmed", "vision_failed", "failed")
AMR_FAULT_KO = {"dock_failed": "도킹 실패", "timeout": "시간 초과", "estop": "비상정지", "canceled": "취소",
                "interrupted": "ROS 종료"}
SEVERITY_RANK = {"안전 정지": 3, "작업 중단": 2, "경고": 1}

CARRIAGE_X = {**P.MOUNT_CARRIAGE_X, **P.FASTEN_CARRIAGE_X}
GEOMETRY = {"dock_x": LAYOUT.dock_x, "front_hub_x": P.FASTEN_HUB_X, "rear_hub_x": P.MOUNT_HUB_X,
            "body_length": BODY_LENGTH, "body_width": BODY_WIDTH, "carriage_x": CARRIAGE_X}
FRONT_HUB = P.FASTEN_HUB_X


def _axle(wheel):
    return "전륜" if wheel in ("FL", "FR") else "후륜"


class CellModel:
    def __init__(self, clock=time.monotonic):
        self.wall = clock
        self.slots = {name: self._blank() for name in list(robot_slots()) + ["frail_left", "frail_right"]}
        self.topic_slot = {}
        for name, (cmd, state) in robot_slots().items():
            self.topic_slot["/" + cmd] = (name, "cmd")
            self.topic_slot["/" + state] = (name, "state")
            self.topic_slot["/" + state.rsplit("/", 1)[0] + "/feedback"] = (name, "feedback")
        self.carriage = {}           # slot -> {x, pos, target, moving, t}
        self.wheels = {w: "none" for w in ("FL", "FR", "RL", "RR")}
        self.milestones = set()
        self.amrs = {}
        self.amr_status = {}         # amr_k -> mission.py status JSON
        self.order = None
        self.order_id = None
        self.hold = "run"
        self.safety = {}
        self.events = []             # 사람이 읽는 최근 사건(최신 앞)
        self.done_cycles = []        # 완료 주문 (order_id, code)
        self.sim_t = None
        self.last_rx = None
        self.fasten = {}
        self.alarms = {}             # key -> 알람 기록(발생·확인·해제). snapshot마다 alerts와 맞춘다
        self.alarm_seq = 0

    @staticmethod
    def _blank():
        return {"cmd": None, "wheel": None, "step": None, "status": "idle", "since": None, "reason": None,
                "fb_t": None, "last_done": None, "retry": None}

    # ------------------------------------------------------------------ 입력
    def now(self):
        return self.sim_t if self.sim_t is not None else self.wall()

    def on_clock(self, sec):
        if self.sim_t is None:       # 첫 /clock 전에 벽시계로 적은 시작 시각을 sim 시각으로 바꾼다
            for s in self.slots.values():
                if s["since"] is not None:
                    s["since"] = float(sec)
        elif sec + 1.0 < self.sim_t:  # 셀(또는 가짜 발행기)이 다시 시작: sim 시각이 되돌아감
            # 이전 실행의 장치 상태(실패·진행 중)를 두면 새 실행에서 시각만 새로 시작해 가짜 '작업 중단'·'응답 지연'으로 보인다
            # (2026-12-04: 새 작업인데 이전 실행 마지막의 FL 체결 not_mounted와 RR 체결 대기가 그대로 떴다).
            # 주문·AMR·안전은 AMR 쪽 노드가 계속 돌고 있어 그대로 둔다.
            self.slots = {name: self._blank() for name in self.slots}
            self.carriage, self.wheels = {}, {w: "none" for w in self.wheels}
            self.milestones, self.fasten = set(), {}
            self._event("정보", None, "셀 다시 시작 감지: 장치 상태 초기화")
        self.sim_t = float(sec)

    def ingest(self, topic, text):
        """String 토픽 하나. 모르는 토픽은 무시한다."""
        self.last_rx = self.wall()
        if topic in self.topic_slot:
            name, kind = self.topic_slot[topic]
            return getattr(self, "_on_" + kind)(name, text)
        if topic == "/cell/order_state":
            return self._on_order(text)
        if topic == "/cell/hold_state":           # {"state": run|holding|held, "active": [...], "deferred": n}
            self.hold = _json(text, {}).get("state") or text.strip() or "run"
            return None
        parts = topic.strip("/").split("/")
        if len(parts) == 2 and parts[0].startswith("amr_"):
            k = parts[0]
            if parts[1] == "feedback":
                return self._on_amr(text)
            if parts[1] == "status":
                return self._on_amr_status(k, text)
            if parts[1] == "safety":             # {"amr", "state": clear|slow|stop, "field", "hold", ...}
                self.safety[k] = _json(text, {}).get("state") or text.strip()
        return None

    def _on_cmd(self, name, text):
        s = self.slots[name]
        bits = text.split(":")
        wheel, step = (bits[0], bits[1]) if len(bits) >= 2 else (None, bits[0])
        if name.startswith("rail"):
            wheel, step = bits[0], "move"
        if s["status"] == "running" and s["wheel"] == wheel and s["step"] == step:
            return                       # 시퀀서가 다시 보낸 같은 명령(busy·not_at_pick 뒤): 시작 시각 유지
        s.update(cmd=text, wheel=wheel, step=step, status="running", since=self.now(), reason=None, retry=None)

    def _on_state(self, name, text):
        s = self.slots[name]
        bits = text.split(":")
        if len(bits) < 3:
            return
        what, result = bits[0], bits[2]
        step = "move" if name.startswith("rail") else bits[1]
        if result == "busy":
            return                       # 받지 않은 명령: 하던 일은 그대로
        current = s["step"] == step and (name.startswith("rail") or s["wheel"] == what)
        if result == "done":
            self._milestone(name, what, step)
            if current or s["status"] != "running":   # 다른 토픽이라 앞 단계 done이 다음 cmd보다 늦게 올 수 있다
                s.update(status="done", reason=None, last_done=text, since=self.now(), wheel=what, step=step)
        elif result == "fail" and len(bits) > 3 and bits[3] in RETRY_REASONS:
            s["retry"] = RETRY_REASONS[bits[3]]          # 실패 아님: 시퀀서가 1 s 뒤 다시 보낸다
        elif result == "fail":
            reason = bits[3] if len(bits) > 3 else "fault"
            s.update(status="fail", reason=reason, since=self.now())
            sev, why, _ = FAIL_TEXT.get(reason, FAIL_TEXT["fault"])
            self._event(sev, name, "%s %s 실패 — %s" % (what, STEP_KO.get(step, step), why))

    def _on_feedback(self, name, text):
        try:
            d = json.loads(text)
        except ValueError:
            return
        s = self.slots[name]
        s["fb_t"] = self.wall()
        job = d.get("job")                 # 설비가 실제로 맡은 일 "wheel:step"(없으면 쉼). cmd보다 이것이 사실이다
        if job and job != "%s:%s" % (s["wheel"], s["step"]) and not name.startswith("rail"):
            w, st = job.split(":", 1)
            s.update(wheel=w, step=st, status="running", since=self.now(), reason=None, cmd=job, retry=None)
        for e in d.get("events") or []:        # 장착 핵심 이벤트(걸림·스터드 위상·실패): 한 번씩만 온다
            text = self._arm_event_text(e)
            if text:
                self._event("경고" if e.get("code") in EVENT_WARN else "정보", name, text)
        rail = d.get("rail")
        if name.startswith("rail") and rail:
            self.carriage[name] = dict(rail, t=self.wall())
        elif name.startswith("mount") and "rail_x" in d:
            self.carriage.setdefault("rail_" + name.split("_")[1], {})["x"] = d["rail_x"]
        elif name.startswith("fasten"):
            side = name.split("_")[1]
            if rail:
                prev = self.carriage.get("frail_" + side, {})
                f = self.slots["frail_" + side]
                if rail.get("moving") and not prev.get("moving"):
                    f.update(step="frail", wheel=None, status="running", since=self.now(),
                             cmd="%s → %s" % (rail.get("pos"), {"F": "R", "R": "F"}.get(rail.get("pos"), "?")))
                if prev.get("moving") and not rail.get("moving"):
                    f.update(status="done", since=self.now())
                    self.milestones.add(("frail", side, rail.get("pos")))
                f["fb_t"] = self.wall()
                self.carriage["frail_" + side] = dict(rail, t=self.wall())
            if d.get("ctrl"):
                self.fasten[side] = d["ctrl"]

    def _on_amr(self, text):
        try:
            d = json.loads(text)
        except ValueError:
            return
        for row in d.get("amrs", []):
            self.amrs[row.get("amr")] = dict(row, t=self.wall())

    @staticmethod
    def _arm_event_text(e):
        w, c = e.get("wheel") or "", e.get("code")
        found = "찾음" if e.get("found") else "못 찾음"
        return {"jam_retry": "%s 삽입 걸림, 재시도 %s회" % (w, e.get("attempt")),
                "jam_backed": "%s 걸림 후 %s mm 물러남" % (w, e.get("backed_mm")),
                "stud_search": "%s 스터드 탐색 %s (%s장)" % (w, found, e.get("shots")),
                "stud_phase": "%s 스터드 위상 %s (%s장)" % (w, found, e.get("shots")),
                "stud_unconfirmed": "%s 스터드 위상 확인 안 됨, 되돌려 재탐색" % w,
                "vision_failed": "%s 손목 카메라 인식 실패: %s" % (w, e.get("reason") or "-"),
                "failed": "%s 장착 중단: %s" % (w, e.get("message") or e.get("reason") or "-"),
                "inserted": "%s 삽입 완료" % w}.get(c)

    def _on_amr_status(self, k, text):
        """mission.py가 내는 실제 진행(stage·leg·leg_index·leg_count·phase). Isaac feedback의 step은 ROS 구동 때 plan[0]
        '입고 칸 진입'에서 움직이지 않아(2026-12-04) 화면 단계는 이 값을 쓴다."""
        try:
            d = json.loads(text)
        except ValueError:
            return
        if isinstance(d, dict):
            self.amr_status[k] = d

    def _amr_step(self, row):
        st = self.amr_status.get(row.get("amr"))
        if not st:
            return row.get("step")
        if st.get("stage") == "running" and st.get("leg"):
            return "[%d/%d] %s" % (int(st.get("leg_index") or 0) + 1, int(st.get("leg_count") or 0), st["leg"])
        return {"idle": "대기", "done": "완료", "fault": "멈춤"}.get(st.get("stage"), st.get("stage") or row.get("step"))

    def _on_order(self, text):
        try:
            d = json.loads(text)
        except ValueError:
            return
        if not isinstance(d, dict):       # 리스트 등 예상 밖 형식이 오면 수신 콜백이 죽어 프로세스가 재시작된다
            return
        self.order = d
        active = d.get("active")
        active = active.get("order_id") if isinstance(active, dict) else None
        if active and active != self.order_id:
            self.order_id = active
            self.wheels = {w: "none" for w in self.wheels}
            self.milestones = set()
            self._event("정보", None, "주문 %s 시작" % active)
        hist = d.get("history")
        hist = [h for h in hist if isinstance(h, dict)] if isinstance(hist, list) else []
        self.done_cycles = [(h.get("order_id"), h.get("code")) for h in hist]

    def _milestone(self, name, what, step):
        kind, side = name.split("_")
        if kind == "mount" and what in self.wheels:
            if step in ("pick", "stage"):
                self.wheels[what] = max(self.wheels[what], "picked", key=_wheel_rank)
            elif step in ("release", "judge"):
                self.wheels[what] = max(self.wheels[what], "mounted", key=_wheel_rank)
        if kind == "fasten" and step == "tighten" and what in self.wheels:
            self.wheels[what] = "fastened"
        if kind == "rail" and what == "P0":       # 시작 때의 P+ 이동은 "복귀"가 아니다
            self.milestones.discard(("rail", side, "P+", "move"))
        self.milestones.add((kind, side, what, step))

    def _event(self, severity, slot, text):
        self.events.insert(0, {"t": self.sim_t, "wall": time.time(), "severity": severity, "slot": SLOT_KO.get(slot, slot), "text": text})
        del self.events[200:]

    # ------------------------------------------------------------------ 출력
    def alerts(self):
        out, now = [], self.now()
        for name, s in self.slots.items():
            if s["status"] == "fail":
                sev, why, todo = FAIL_TEXT.get(s["reason"], FAIL_TEXT["fault"])
                out.append(self._alert(sev, name, s, why, todo, now))
            elif s["status"] == "running" and s["since"] is not None:
                side = name.split("_")[-1]
                if name.startswith("fasten") and self.slots["frail_" + side]["status"] == "running":
                    continue                 # 체결 캐리지가 아직 가는 중: 원인은 캐리지 쪽 알람 하나로 보인다
                limit = STALL_LIMIT_S.get(s["step"], STALL_DEFAULT_S)
                if now - s["since"] > limit:
                    out.append(self._alert("경고", name, s, "%s 응답이 기준 %d s를 넘음" % (STEP_KO.get(s["step"], s["step"]) if s["step"] != "frail" else "캐리지 이동", limit),
                                           "해당 장치 상태와 기다리는 조건 확인", now, stall=True))
        for k, st in self.amr_status.items():
            f = st.get("fault") if isinstance(st, dict) else None
            if st.get("estop"):
                out.append({"severity": "안전 정지", "device": k.upper().replace("_", " "), "task": "주행",
                            "cause": "비상정지(/cell/estop)", "todo": "현장 확인 후 해제", "elapsed": None, "stall": False})
            elif f:
                code = f.get("code") if isinstance(f, dict) else str(f)
                out.append({"severity": "작업 중단", "device": k.upper().replace("_", " "),
                            "task": st.get("leg") or "주행", "cause": "AMR 멈춤: %s" % AMR_FAULT_KO.get(code, code),
                            "todo": "AMR 터미널 로그 확인 후 같은 명령으로 이어서 실행", "elapsed": None, "stall": False})
        for k, v in self.safety.items():
            if v == "stop":
                out.append({"severity": "안전 정지", "device": k.upper().replace("_", " "), "task": "주행",
                            "cause": "라이다 보호 구역 침범", "todo": "통로 장애물 확인, 해제 대기", "elapsed": None, "stall": False})
        if self.hold in ("holding", "held"):
            out.append({"severity": "경고", "device": "셀", "task": "일시정지", "cause": "외부 일시정지(%s)" % self.hold,
                        "todo": "정지 사유 확인 후 해제", "elapsed": None, "stall": False})
        out.sort(key=lambda a: -SEVERITY_RANK.get(a["severity"], 0))
        return out

    def _alert(self, sev, name, s, why, todo, now, stall=False):
        task = ("%s %s" % (s["wheel"] or "", STEP_KO.get(s["step"], s["step"] or ""))).strip()
        if s["step"] == "frail":
            task = "%s 이동" % (s["cmd"] or "")
        return {"severity": "정체" if stall else sev, "device": SLOT_KO.get(name, name), "task": task, "cause": why,
                "todo": todo, "elapsed": round(now - s["since"], 1) if s["since"] is not None else None, "stall": stall}

    def side_card(self, kind, side):
        name = "%s_%s" % (kind, side)
        s = self.slots[name]
        now = self.now()
        car = self.carriage.get(("rail_" if kind == "mount" else "frail_") + side, {})
        pos = car.get("pos") or "-"
        fresh = s["fb_t"] is not None and self.wall() - s["fb_t"] < SILENT_S
        f = self.slots["frail_" + side] if kind == "fasten" else None
        if kind == "fasten" and f["status"] == "running":
            s = f
        stalled = s["status"] == "running" and s["since"] is not None and \
            now - s["since"] > STALL_LIMIT_S.get(s["step"], STALL_DEFAULT_S)
        if s["status"] == "fail":
            state, tone = "%s %s 실패" % (s["wheel"] or "", STEP_KO.get(s["step"], s["step"])), "fault"
        elif s["status"] == "running":
            label = "캐리지 %s → %s 이동" % (car.get("pos"), {"F": "R", "R": "F"}.get(car.get("pos"), "?")) if s["step"] == "frail" else \
                "%s %s" % (s["wheel"] or "", STEP_KO.get(s["step"], s["step"]))
            state, tone = (label + (" 지연" if stalled else " 중")), ("stall" if stalled else "ok")
            ctrl = self.fasten.get(side) or {}
            if kind == "fasten" and s["step"] == "tighten" and ctrl.get("state") in ("IDLE", "DONE", "FAILED", None):
                state, tone = "%s 체결 · 선행 작업 대기" % s["wheel"], ("stall" if stalled else "wait")   # 장착 놓기·캐리지 이동 기다림
            if s.get("retry"):
                label, tone = "%s %s" % (s["wheel"], s["retry"]), ("stall" if stalled else "wait")
                state = label + (" 지연" if stalled else "")
            if s["step"] == "wait_tire" and not stalled:
                tone = "wait"
        elif s["status"] == "done":
            state, tone = "%s %s 완료" % (s["wheel"] or "", STEP_KO.get(s["step"], s["step"])), "wait"
        else:
            state, tone = "대기", "wait"
        if not fresh and kind == "mount" and s["fb_t"] is None and self.last_rx is None:
            tone = "none"
        detail = "캐리지 %s" % pos
        if kind == "fasten" and self.fasten.get(side):
            m = self.fasten[side]
            nuts = m.get("attached_nuts")
            if nuts is not None:
                detail = "너트 %s/5 · %s" % (nuts, detail)
        limit = STALL_LIMIT_S.get(s["step"], STALL_DEFAULT_S) if s["status"] == "running" else None
        return {"name": SLOT_KO[name], "state": state.strip(), "tone": tone, "detail": detail,
                "elapsed": round(now - s["since"], 1) if s["since"] is not None else None, "limit": limit,
                "fresh": fresh}

    def chips(self, alerts):
        m, w = self.milestones, self.wheels
        both = lambda kind, wheels, step: all((kind, s, wh, step) in m for wh in wheels for s in ("left", "right")
                                              if wh in SIDE_WHEELS[s])
        frail_at = lambda pos: all(("frail", s, pos) in m for s in ("left", "right"))
        front_mount = both("mount", ("FL", "FR"), "judge")
        rear_mount = both("mount", ("RL", "RR"), "judge")
        mount = [("전륜 파지 ‖ 도킹", both("mount", ("FL", "FR"), "pick")), ("전륜 장착", front_mount),
                 ("후륜 파지", both("mount", ("RL", "RR"), "pick")),
                 ("P0 이동", any(("mount", s, "P0", "move") in m or ("rail", s, "P0", "move") in m for s in ("left", "right"))),
                 ("후륜 장착", rear_mount), ("복귀", rear_mount and all(("rail", s, "P0", "move") in m and ("rail", s, "P+", "move") in m
                                              for s in ("left", "right")))]
        fasten = [("전륜 체결", all(w[x] == "fastened" for x in ("FL", "FR"))),
                  ("재장전", any(("fasten", s, wh, "reload") in m for s in ("left", "right") for wh in ("FL", "FR", "RL", "RR"))),
                  ("R 이동", frail_at("R")), ("후륜 체결", all(w[x] == "fastened" for x in ("RL", "RR"))),
                  ("완료 확인", all(v == "fastened" for v in w.values())), ("복귀", all(v == "fastened" for v in w.values()) and frail_at("F"))]
        stall_slots = {a["device"] for a in alerts if a["stall"]}
        fault_slots = {a["device"] for a in alerts if a["severity"] in ("작업 중단", "안전 정지")}
        tone = lambda word, amr=False: ("fault" if any((word in d) for d in fault_slots) else
                                        "stall" if any((word in d) for d in stall_slots) else "now")
        return {"장착": _chip_states(mount, tone("장착")), "체결": _chip_states(fasten, tone("체결")),
                "AMR": _chip_states(self._amr_chips(), tone("AMR"))}

    def _amr_chips(self):
        a = self._active_amr()
        if not a:
            return [(n, False) for n in ("입고", "B 도킹 유지", "출차", "출고", "충전")]
        x, carrying = a.get("x", -99), a.get("carrying", True)
        docked = abs(x - LAYOUT.dock_x) < 0.05 and a.get("speed", 1) < 0.02
        passed = x > LAYOUT.dock_x + 0.1
        return [("입고", docked or passed or not carrying), ("B 도킹 유지", passed or not carrying),
                ("출차", x >= LAYOUT.exit_x or not carrying), ("출고", not carrying), ("충전", a.get("done", False))]

    def _active_amr(self):
        rows = [r for r in self.amrs.values() if r.get("order") or r.get("in_cell")]
        return rows[0] if rows else (next(iter(self.amrs.values()), None))

    # ------------------------------------------------------------------ 알람 수명
    def _impact(self, a):
        order = self.order_id or "현재 차량"
        dev = a["device"]
        if dev.startswith("AMR"):
            return "AMR 정지 · %s 이동 지연" % order
        if dev == "셀":
            return "셀 전체 새 동작 멈춤"
        if "장착" in dev and "캐리지" not in dev:
            return "%s 장착 지연 · 같은 쪽 체결 대기 · %s 출차 지연" % (a["task"].split()[0] if a["task"] else "", order)
        if "체결" in dev and "캐리지" not in dev:
            return "%s 체결 지연 · %s 출차 지연" % (a["task"].split()[0] if a["task"] else "", order)
        return "같은 레일 작업 대기 · %s 출차 지연" % order

    def sync_alarms(self):
        """지금 알림(alerts)과 알람 기록을 맞춘다: 새로 생기면 발생, 사라지면 해제."""
        now_sim, now_wall = self.now(), time.time()
        live = {}
        for a in self.alerts():
            key = "%s|%s|%s" % ("정체" if a["stall"] else a["severity"], a["device"], a["task"])
            live[key] = a
            rec = self.alarms.get(key)
            if rec is None or rec["state"] == "해제":
                self.alarm_seq += 1
                rec = {"id": self.alarm_seq, "key": key, "state": "발생", "start_sim": now_sim, "start_wall": now_wall,
                       "end_sim": None, "end_wall": None, "ack_wall": None, "order": self.order_id}
                self.alarms[key] = rec
                self._event(a["severity"], None, "알람 발생 · %s %s — %s" % (a["device"], a["task"], a["cause"]))
            rec.update({k: a[k] for k in ("severity", "device", "task", "cause", "todo", "stall")}, impact=self._impact(a),
                       elapsed=a["elapsed"] if a["elapsed"] is not None else round(now_sim - rec["start_sim"], 1))
        for key, rec in self.alarms.items():
            if key not in live and rec["state"] != "해제":
                rec.update(state="해제", end_sim=now_sim, end_wall=now_wall)
                self._event("정보", None, "알람 해제 · %s %s (%s)" % (rec["device"], rec["task"], _dur(now_sim - rec["start_sim"])))
        old = sorted((r for r in self.alarms.values() if r["state"] == "해제"), key=lambda r: r["end_wall"])
        for r in old[:-200]:
            self.alarms.pop(r["key"], None)

    def ack(self, alarm_id):
        """관리자가 확인함(화면 안의 기록일 뿐, 셀에 명령을 보내지 않는다)."""
        for rec in self.alarms.values():
            if rec["id"] == alarm_id and rec["state"] == "발생":
                rec.update(state="확인", ack_wall=time.time())
                self._event("정보", None, "알람 확인 · %s %s" % (rec["device"], rec["task"]))
                return True
        return False

    def alarm_view(self):
        self.sync_alarms()
        recs = sorted(self.alarms.values(), key=lambda r: -r["id"])
        active = [r for r in recs if r["state"] != "해제"]
        active.sort(key=lambda r: (-SEVERITY_RANK.get(r["severity"], 0), r["id"]))
        cleared = [r for r in recs if r["state"] == "해제"]
        day0 = time.time() - (time.time() - time.timezone) % 86400
        today = [r for r in recs if r["start_wall"] >= day0]
        durs = [r["end_sim"] - r["start_sim"] for r in cleared if r["end_sim"] is not None]
        return {"active": active, "history": recs[:100], "events": self.events,
                "kpi": {"active": len(active), "unacked": sum(1 for r in active if r["state"] == "발생"),
                        "today": len(today), "mean_clear_s": round(sum(durs) / len(durs), 1) if durs else None},
                "table": [{"code": "fail:" + k, "severity": v[0], "cause": v[1], "todo": v[2]} for k, v in FAIL_TEXT.items()]
                + [{"code": "fail:" + k, "severity": "재시도", "cause": v, "todo": "알람 아님 · 기준 시간을 넘으면 정체"} for k, v in RETRY_REASONS.items()]
                + [{"code": "응답 없음(기준 초과)", "severity": "정체", "cause": "명령 응답이 정체 기준을 넘음", "todo": "기다리는 조건·장치 상태 확인"},
                   {"code": "/amr_<k>/safety stop", "severity": "안전 정지", "cause": "라이다 보호 구역 침범", "todo": "통로 장애물 확인, 해제 대기"},
                   {"code": "/cell/hold_state held", "severity": "경고", "cause": "외부 일시정지", "todo": "정지 사유 확인 후 해제"}],
                "limits": STALL_LIMIT_S}

    def snapshot(self):
        self.sync_alarms()
        alerts = self.alerts()
        a = self._active_amr()
        ok = sum(1 for _, c in self.done_cycles if c == "done")
        total = len(self.done_cycles)
        top = alerts[0] if alerts else None
        overall = ("고장" if top and top["severity"] in ("작업 중단", "안전 정지") else "정체" if top else
                   "가동 중" if any(s["status"] == "running" for s in self.slots.values()) else "대기")
        return {
            "t": self.now(), "received": self.last_rx is not None and self.wall() - self.last_rx < SILENT_S,
            "overall": overall, "order": self.order_id, "order_stage": ((self.order or {}).get("active") or {}).get("stage"),
            "kpi": {"done": ok, "total": total, "rate": round(100. * ok / total, 1) if total else None,
                    "alerts": len(alerts)},
            "alerts": alerts, "events": self.events[:8],
            "cards": {k: self.side_card(*k.split("_")) for k in ("mount_left", "fasten_left", "mount_right", "fasten_right")},
            "carriages": {k: {"x": v.get("x"), "pos": v.get("pos"), "target": v.get("target"), "moving": v.get("moving")}
                          for k, v in self.carriage.items()},
            "working": {k: s["wheel"] for k, s in self.slots.items()
                        if s["status"] == "running" and k.split("_")[0] in ("mount", "fasten") and s["step"] not in ("wait_tire", "prepare", "home", "reload", "judge")},
            "wheels": self.wheels, "chips": self.chips(alerts),
            "amrs": [dict({k: r.get(k) for k in ("amr", "order", "step", "x", "y", "in_cell", "carrying", "safety")},
                          step=self._amr_step(r))
                     for r in sorted(self.amrs.values(), key=lambda r: r.get("amr") or "")],
            "active_amr": a.get("amr") if a else None, "hold": self.hold, "geometry": GEOMETRY,
        }


_RANK = ("none", "picked", "mounted", "fastened")


def _wheel_rank(v):
    return _RANK.index(v)


def _chip_states(items, current="now"):
    out, now_set = [], False
    for label, done in items:
        if done:
            out.append({"label": label, "state": "done"})
        elif not now_set:
            out.append({"label": label, "state": current})
            now_set = True
        else:
            out.append({"label": label, "state": "todo"})
    return out


def _json(text, default):
    try:
        v = json.loads(text)
        return v if isinstance(v, dict) else default
    except ValueError:
        return default


def _dur(sec):
    sec = max(0, int(sec))
    return "%d:%02d" % (sec // 60, sec % 60)
