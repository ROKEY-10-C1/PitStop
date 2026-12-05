"""배출구 타이어 판별의 ROS2 규약과 순수 상태기계(Isaac·ROS 없이 시험 가능).

흐름 (2026-12-01: 타이어가 센서 구간에 있는 동안만 연속 촬영)
    Isaac(배출구 카메라) --/tire_inspection/image (Image 512x512 모델 입력, frame_id="car1/FL#0@3")--> 판별 노드
    Isaac                --/tire_inspection/event {"event": "inspect_end", "tire_id", "frames"}-->     판별 노드
    판별 노드            --/tire_inspection/verdict (String JSON)-->                                   Isaac, collector
    Isaac                --/tire_inspection/event (inspect/inspect_end/pass/reject/replace/timeout)--> 관제·수집

판정 JSON: {"tire_id": "car1/FL#0", "ok": false, "score": 0.83, "model": "yolo:yolo11n_all8", "stamp": 12.3,
           "frames": 13, "ng_frames": 4, "frame": 6,   # frame: 점수가 가장 높은 장
           "box": [0.41, 0.12, 0.55, 0.20]}             # 불량일 때만: 그 장의 문제 부분 [x0, y0, x1, y1] (0~1)
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field

IMAGE_TOPIC = "/tire_inspection/image"
VERDICT_TOPIC = "/tire_inspection/verdict"
EVENT_TOPIC = "/tire_inspection/event"


def tire_id(station: str, attempt: int, car: int | str = 1) -> str:
    """타이어 한 개의 이름. 교체될 때마다 attempt가 1씩 늘어난다(예: car1/FL#0 -> car1/FL#1)."""
    return f"car{car}/{station}#{attempt}"


def parse_tire_id(value: str):
    car, rest = value.split("/", 1)
    station, attempt = rest.split("#", 1)
    return car.removeprefix("car"), station, int(attempt)


def verdict_json(tid: str, ok: bool, score: float | None = None, model: str = "", stamp: float = 0.0) -> str:
    return json.dumps({"tire_id": tid, "ok": bool(ok), "score": None if score is None else float(score),
                       "model": model, "stamp": float(stamp)}, ensure_ascii=False)


def parse_verdict(text: str) -> dict:
    data = json.loads(text)
    if "tire_id" not in data or "ok" not in data:
        raise ValueError(f"판정 JSON에 tire_id/ok가 없다: {text}")
    data["ok"] = bool(data["ok"])
    return data


def frame_id(tid: str, index: int) -> str:
    """이미지 한 장의 이름: 타이어 + 몇 번째 장."""
    return f"{tid}@{index}"


def parse_frame_id(value: str):
    """car1/FL#0@3 -> ("car1/FL#0", 3). 장 번호가 없으면 0."""
    tid, _, index = value.partition("@")
    return tid, int(index) if index else 0


@dataclass
class OutletInspector:
    """배출구 판별 상태기계.

    update()에 타이어별 벨트 진행 좌표(x, 배출구에서 -x로 흐름)를 주면, 타이어 중심이 센서 구간
    [zone_x0, zone_x1]에 있는 동안 hz마다 "frame"을 낸다(구간에 처음 들어올 때 바로 한 장). 구간을 벗어나거나
    사라지면 "end"를 내고 판정을 기다린다. on_verdict()가 불량이면 "reject"(숨김)와 "replace"(같은 자리 타이어
    한 개 더 배출)를 낸다. end 뒤 timeout_s 안에 판정이 없으면 timeout_policy("pass"|"reject")를 따른다.
    한 타이어는 한 번만 촬영한다. 장 번호는 frames[tid]-1이다.
    """

    zone_x0: float
    zone_x1: float
    timeout_s: float = 3.0
    timeout_policy: str = "pass"
    hz: float = 10.0
    max_frames: int = 0     # 0이면 구간을 나갈 때까지 찍는다. n이면 n장 뒤 다음 촬영 차례에 end(판별 노드가 바로 판정)
    streaming: dict = field(default_factory=dict)  # tire_id -> 마지막 장을 낸 시각
    frames: dict = field(default_factory=dict)     # tire_id -> 낸 장 수
    pending: dict = field(default_factory=dict)    # tire_id -> end 시각(판정 대기)
    seen: set = field(default_factory=set)
    results: dict = field(default_factory=dict)    # tire_id -> "pass" | "reject"

    def __post_init__(self):
        if self.zone_x0 > self.zone_x1:
            self.zone_x0, self.zone_x1 = self.zone_x1, self.zone_x0
        if self.timeout_policy not in ("pass", "reject"):
            raise ValueError("timeout_policy는 pass 또는 reject")
        if self.hz <= 0:
            raise ValueError("hz는 0보다 커야 한다")

    def in_zone(self, x) -> bool:
        return x is not None and self.zone_x0 <= x <= self.zone_x1

    def update(self, now: float, positions: dict[str, float]):
        actions, entered = [], set()
        for tid, x in positions.items():
            if tid in self.seen or not self.in_zone(x):
                continue
            self.seen.add(tid)                      # 구간에 처음 들어옴: 바로 한 장
            entered.add(tid)
            self.streaming[tid] = now
            self.frames[tid] = 1
            actions.append(("frame", tid))
        for tid, last in list(self.streaming.items()):
            if tid in entered:
                continue
            if not self.in_zone(positions.get(tid)):
                del self.streaming[tid]
                self.pending[tid] = now
                actions.append(("end", tid))
            elif now - last >= 1.0 / self.hz - 1e-9 and self.max_frames and self.frames[tid] >= self.max_frames:
                # n장을 다 보냈다: 한 촬영 간격을 더 기다린 뒤 end를 낸다(마지막 영상이 판별 노드에 먼저 닿게)
                del self.streaming[tid]
                self.pending[tid] = now
                actions.append(("end", tid))
            elif now - last >= 1.0 / self.hz - 1e-9:
                self.streaming[tid] = now
                self.frames[tid] += 1
                actions.append(("frame", tid))
        for tid, t0 in list(self.pending.items()):
            if now - t0 > self.timeout_s:
                del self.pending[tid]
                actions.append(("timeout", tid))
                actions += self._decide(tid, self.timeout_policy == "pass")
        return actions

    def on_verdict(self, tid: str, ok: bool):
        if tid in self.streaming:                   # 판별 노드가 먼저 끝냈다: 촬영도 멈춘다
            del self.streaming[tid]
        elif tid not in self.pending:
            return []       # 이미 시간 초과로 처리했거나 모르는 타이어
        else:
            del self.pending[tid]
        return self._decide(tid, ok)

    def _decide(self, tid: str, ok: bool):
        if ok:
            self.results[tid] = "pass"
            return [("pass", tid)]
        self.results[tid] = "reject"
        car, station, attempt = parse_tire_id(tid)
        return [("reject", tid), ("replace", tire_id(station, attempt + 1, car))]
