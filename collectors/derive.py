"""레일 셀이 이미 내는 토픽에서 표 줄을 만든다 (설계 4.1절).

로봇 칸 cmd("FL:pick", 레일 "P+:move")를 받으면 대기, 같은 칸 state("<cmd>:done" / "<cmd>:fail:<이유>")가 오면
step_results 1줄. 실행은 /clock이 1 s 넘게 뒤로 가면 새로 시작하고, /amr_<k>/state charging(ok)·fault에서 끝난다(AMR k=1~3, 2026-12-02).
ROS·DB를 모른다: collector 노드가 받은 문자열과 시각을 넣고, 나온 Row를 DB에 넣는다.
"""
import json
import re
import uuid
from collections import Counter
from datetime import datetime, timezone
from typing import NamedTuple

from cn7_common.amr_topics import amr_topics, split_amr_topic
from cn7_common.contract import WHEELS, robot_slots

# 표별 기본 키 (schema.sql과 같은 순서)
TABLE_KEYS = {
    "runs": ("run_id",),
    "step_results": ("run_id", "vehicle", "actor", "wheel", "step", "attempt"),
    "wheel_results": ("run_id", "vehicle", "wheel"),
    "events": ("run_id", "seq"),
}


class Row(NamedTuple):
    table: str
    key: tuple
    values: dict          # 열 이름 → 값 (JSONB 열은 dict, 시각은 datetime)


def row(table, values):
    return Row(table, tuple(values[k] for k in TABLE_KEYS[table]), dict(values))

# 차 번호: Play(/clock 되감기) 안에서 실행(입고 → 충전 칸)이 끝날 때마다 1 → 2 → 3. 앞 실행부터 이어 받았으면 complete.
RESET_S = 1.                                 # /clock이 이만큼 뒤로 가면 새 실행(Stop → Play)
FROM_START_S = 2.                            # 실행 첫 메시지가 sim 이 시각 안이면 처음부터 받은 것
OTHER_TOPICS = (*amr_topics("state"), *amr_topics("work_station"), "/wheel_cell/amr_release", "/wheel_cell/events")
# 바뀔 때만 오는 JSON 상태(안전 정지·일시정지) → events "<접두>_<state>". 실행 밖에서 오면 새 실행을 만들지 않는다.
STATUS_TOPICS = {**{t: "safety" for t in amr_topics("safety")}, "/cell/hold_state": "hold"}
# 체결 캐리지(F/R)는 셀이 명령 토픽 없이 스스로 옮긴다. 체결 로봇 feedback JSON의 rail.moving 변화로 이동 1줄을 만든다.
FASTEN_FEEDBACK = {"/fasten_robot/%s/feedback" % side: "fasten_rail_%s" % side for side in ("left", "right")}
_WHEEL_CMD = re.compile(r"^(FL|FR|RL|RR):([a-z_]+)$")
_RAIL_CMD = re.compile(r"^(P\+|P0):(move)$")
# AMR 구간: 앞 상태 → 이 상태 = step_results 1줄 (actor "amr", wheel "-")
AMR_LEGS = {("picked", "docked"): "inbound", ("docked", "undocked"): "cell_work",
            ("undocked", "placed"): "outbound", ("placed", "charging"): "return"}


def _utc(wall):
    return datetime.fromtimestamp(wall, timezone.utc)


class _Run:
    def __init__(self, run_id, t0, wall, from_start, vehicle, chained):
        self.id, self.t0, self.wall0, self.from_start = run_id, t0, wall, from_start
        self.vehicle, self.chained = vehicle, chained    # chained: 같은 Play의 앞 실행 끝부터 이어 받음
        self.order = None                    # /amr_<k>/work_station의 order
        self.pending = {}                    # 칸 → (wheel, step, start_s)
        self.attempts = Counter()            # (칸, wheel, step) → 지금까지 답 받은 수
        self.wheels = {}                     # wheel → dict(first, last, judge, tighten, retries)
        self.steps = 0
        self.seq = 0
        self.amr = None                      # (마지막 AMR 상태, 그 시각)


class Deriver:
    def __init__(self, host="10.10.0.2", new_id=uuid.uuid4):
        self.host = host
        self._new_id = new_id
        self._sim = None                     # 마지막 /clock (s)
        self._wall_ref = None                # /clock을 못 받을 때 시각 기준
        self.run = None
        self._vehicle, self._chain = 1, False          # 다음 실행의 차 번호, 앞 실행부터 이어 받는 중인가
        self._frail = {}                     # 체결 캐리지 칸 → (moving, pos, 이동 시작 시각)
        slots = robot_slots()
        self._cmd = {"/" + cmd: name for name, (cmd, _) in slots.items()}
        self._state = {"/" + state: name for name, (_, state) in slots.items()}

    def topics(self):
        return list(self._cmd) + list(self._state) + list(OTHER_TOPICS) + list(STATUS_TOPICS) + list(FASTEN_FEEDBACK)

    # ---- 시각
    def now(self, wall):
        """지금 시각(derive 기준: /clock sim 초, 없으면 wall 상대 초). 녹화기가 같은 기준을 쓴다."""
        return self._t(wall)

    def rewinds(self, sim_s):
        """이 /clock이 새 실행으로 되감기는가(on_clock 전에 본다)."""
        return self._sim is not None and sim_s < self._sim - RESET_S

    def _t(self, wall):
        if self._sim is not None:
            return self._sim
        if self._wall_ref is None:
            self._wall_ref = wall
        return wall - self._wall_ref

    def on_clock(self, sim_s, wall):
        out = []
        if self._sim is not None and sim_s < self._sim - RESET_S:
            if self.run is not None:
                out += self._end("aborted", wall)
            self._vehicle, self._chain, self._frail = 1, False, {}
        if self._sim is None and self._wall_ref is not None and self.run is not None:
            self._rebase(float(sim_s) - (wall - self._wall_ref))
        self._sim = float(sim_s)
        return out

    def _rebase(self, offset):
        """첫 /clock 전에 wall 상대 초로 적은 실행 시각을 sim 초로 옮긴다(셀이 /clock보다 먼저 메시지를 낸 경우)."""
        run = self.run
        run.t0 += offset
        run.from_start = run.chained or run.t0 <= FROM_START_S
        run.pending = {k: (w, s, t + offset) for k, (w, s, t) in run.pending.items()}
        for w in run.wheels.values():
            w["first"] += offset
            w["last"] += offset
        if run.amr is not None:
            run.amr = (run.amr[0], run.amr[1] + offset)

    # ---- 실행 시작·끝
    def _start(self, wall):
        t = self._t(wall)
        self.run = _Run(str(self._new_id()), t, wall, self._chain or t <= FROM_START_S, self._vehicle, self._chain)
        return row("runs", dict(run_id=self.run.id, host=self.host, started_at=_utc(wall), vehicle=self._vehicle))

    def _end(self, result, wall):
        run, t = self.run, self._t(wall)
        wheel_rows = []
        for wheel in WHEELS:
            w = run.wheels.get(wheel)
            if w is None:
                continue
            wheel_rows.append(row("wheel_results", dict(
                run_id=run.id, vehicle=run.vehicle, wheel=wheel, mounted=w["judge"] == "done",
                fastened=w["tighten"] == "done", retries=w["retries"], total_s=round(w["last"] - w["first"], 3))))
        counts = {"step_results": run.steps, "wheel_results": len(wheel_rows), "events": run.seq}
        end = row("runs", dict(run_id=run.id, ended_at=_utc(wall), result=result, total_s=round(t - run.t0, 3),
                               counts=counts, complete=run.from_start and result == "ok", order_id=run.order))
        self.run = None
        self._vehicle, self._chain = run.vehicle + 1, True      # 다음 메시지부터는 다음 차
        return wheel_rows + [end]

    def close(self, wall):
        out = self._end("aborted", wall) if self.run is not None else []
        self._chain = False
        return out

    # ---- 메시지
    def _event(self, source, code, detail, t):
        self.run.seq += 1
        return row("events", dict(run_id=self.run.id, seq=self.run.seq, sim_s=t, source=source, code=code,
                                  detail=detail))

    @staticmethod
    def _parse_cmd(slot, text):
        """(wheel, step) 또는 None. 레일 칸은 wheel '-', step 'P+:move'."""
        m = (_RAIL_CMD if slot.startswith("rail") else _WHEEL_CMD).match(text or "")
        if not m:
            return None
        return ("-", text) if slot.startswith("rail") else (m.group(1), m.group(2))

    def on_message(self, topic, text, wall):
        out = []
        if topic in FASTEN_FEEDBACK:
            return self._fasten_rail(FASTEN_FEEDBACK[topic], text, wall)
        if self.run is None:
            if topic in STATUS_TOPICS:
                return out
            out.append(self._start(wall))
        t = self._t(wall)
        amr = split_amr_topic(topic)          # (k, 이름) 또는 None
        name = amr[1] if amr else None
        if topic in self._cmd:
            slot = self._cmd[topic]
            cmd = self._parse_cmd(slot, text)
            if cmd is None:
                out.append(self._event(slot, "bad_message", text, t))
            else:
                self.run.pending[slot] = (cmd[0], cmd[1], t)
        elif topic in self._state:
            out += self._on_state(self._state[topic], text or "", t)
        elif name == "state":
            out.append(self._event("amr", text, None, t))
            out += self._amr_leg(text, t)
            if text in ("charging", "fault"):
                out += self._end("ok" if text == "charging" else "fault", wall)
        elif name == "work_station":
            out.append(self._event("work_station", "work_station", text, t))
            try:
                self.run.order = json.loads(text).get("order") or self.run.order
            except (ValueError, AttributeError):
                pass
        elif topic == "/wheel_cell/events":
            try:
                code = str(json.loads(text).get("code") or "cell_event")
            except (ValueError, AttributeError):
                code = "bad_message"
            out.append(self._event("wheel_cell", code, text, t))
        elif topic in STATUS_TOPICS:
            prefix = STATUS_TOPICS[topic]
            try:
                code = "%s_%s" % (prefix, json.loads(text)["state"])
            except (ValueError, TypeError, KeyError):
                code = "bad_message"
            out.append(self._event(prefix, code, text, t))
        else:
            out.append(self._event(topic.rsplit("/", 1)[-1], topic.rsplit("/", 1)[-1], text, t))
        return out

    def _fasten_rail(self, slot, text, wall):
        """체결 캐리지 이동: rail.moving False→True에서 시작, True→False(도착 pos)에서 step_results 1줄 "R:move"."""
        try:
            rail = json.loads(text).get("rail")
            moving, pos = bool(rail["moving"]), str(rail["pos"])
        except (ValueError, AttributeError, TypeError, KeyError):
            return []                        # 설비가 아직 준비 전(plant 상태만 옴) 등
        t = self._t(wall)
        prev = self._frail.get(slot)
        self._frail[slot] = (moving, pos, prev[2] if prev and prev[0] and moving else t)
        if prev is None or not prev[0] or moving or self.run is None:
            return []
        step = "%s:move" % pos
        key = (slot, "-", step)
        self.run.attempts[key] += 1
        self.run.steps += 1
        return [row("step_results", dict(
            run_id=self.run.id, vehicle=self.run.vehicle, actor=slot, wheel="-", step=step,
            attempt=self.run.attempts[key], start_s=prev[2], duration_s=round(t - prev[2], 3), result="done",
            fail_code=None, metrics={"from": prev[1]}))]

    def _amr_leg(self, state, t):
        """앞 AMR 상태에서 이 상태까지를 한 구간으로 남긴다. fault로 끝난 구간은 fail."""
        prev, self.run.amr = self.run.amr, (state, t)
        if prev is None:
            return []
        step = AMR_LEGS.get((prev[0], state), "%s_to_%s" % (prev[0], state))
        key = ("amr", "-", step)
        self.run.attempts[key] += 1
        self.run.steps += 1
        failed = state == "fault"
        return [row("step_results", dict(
            run_id=self.run.id, vehicle=self.run.vehicle, actor="amr", wheel="-", step=step, attempt=self.run.attempts[key],
            start_s=prev[1], duration_s=round(t - prev[1], 3), result="fail" if failed else "done",
            fail_code="fault" if failed else None))]

    def _on_state(self, slot, text, t):
        parts = text.split(":")
        cmd = self._parse_cmd(slot, ":".join(parts[:2])) if len(parts) >= 3 else None
        if cmd is None or parts[2] not in ("done", "fail", "busy"):
            return [self._event(slot, "bad_message", text, t)]
        if parts[2] == "busy":
            return []                        # 바빠서 거절: 시퀀서가 같은 명령을 다시 보낸다
        pend = self.run.pending.get(slot)
        if pend is None or pend[:2] != cmd:
            return [self._event(slot, "orphan_state", text, t)]
        del self.run.pending[slot]
        wheel, step, start = pend
        key = (slot, wheel, step)
        self.run.attempts[key] += 1
        attempt = self.run.attempts[key]
        result = "done" if parts[2] == "done" else "fail"
        fail_code = (":".join(parts[3:]) or None) if result == "fail" else None
        self.run.steps += 1
        if wheel != "-":
            w = self.run.wheels.setdefault(wheel, dict(first=start, last=t, judge=None, tighten=None, retries=0))
            w["first"], w["last"] = min(w["first"], start), max(w["last"], t)
            w["retries"] += attempt > 1
            if step in ("judge", "tighten"):
                w[step] = result
        return [row("step_results", dict(
            run_id=self.run.id, vehicle=self.run.vehicle, actor=slot, wheel=wheel, step=step, attempt=attempt,
            start_s=start, duration_s=round(t - start, 3), result=result, fail_code=fail_code))]
