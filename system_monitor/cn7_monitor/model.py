"""ROS-independent configuration, field mapping and observable state."""
from __future__ import annotations
from collections import deque
from dataclasses import asdict, dataclass, field as dataclass_field
from datetime import datetime, timezone
from pathlib import Path
import json
import math
import re
import time

CONTEXT_IDS = ("cycle_id", "vehicle_id")
PHASES = [
    ("WAITING", "대기", "장치 준비와 공정 시작"),
    ("ZONE1", "구역 1", "좌우 앞바퀴 장착 · 해제 · 후퇴"),
    ("ZONE2", "구역 2", "앞바퀴 체결 + 뒷바퀴 장착 병행"),
    ("ZONE3", "구역 3", "좌우 뒷바퀴 체결 · 후퇴"),
    ("EXIT", "출고", "완성구역 이동"),
    ("COMPLETE", "완료", "차체 작업 종료"),
]

def field_at(data, path):
    """Resolve dotted fields and nonnegative list indices; never evaluate code."""
    if not path:
        return data
    current = data
    for segment in path.split("."):
        match = re.fullmatch(r"([A-Za-z_]\w*)?((?:\[\d+\])*)", segment)
        if not match or not any(match.groups()):
            raise ValueError(f"잘못된 필드 경로: {path}")
        name, indices = match.groups()
        if name:
            if not isinstance(current, dict) or name not in current:
                raise KeyError(path)
            current = current[name]
        for index in re.findall(r"\[(\d+)\]", indices):
            if not isinstance(current, (list, tuple)):
                raise TypeError(path)
            current = current[int(index)]
    return current

def leaves(value, prefix=""):
    if isinstance(value, dict):
        for key, child in value.items():
            yield from leaves(child, f"{prefix}.{key}" if prefix else key)
    elif isinstance(value, list):
        for index, child in enumerate(value[:50]):
            yield from leaves(child, f"{prefix}[{index}]")
    else:
        yield prefix, value

def strict_equal(left, right):
    # bools must not silently match integers 0/1.
    if isinstance(left, bool) or isinstance(right, bool):
        return type(left) is type(right) and left == right
    return left == right

@dataclass
class Binding:
    id: str
    label: str
    group: str
    topic: str = ""
    message_type: str = ""
    field: str = "data"
    mode: str = "bool"
    expected: object = True
    filters: dict = dataclass_field(default_factory=dict)
    stale_after: float = 5.0
    latch: bool = False
    reliability: str = "best_effort"
    durability: str = "volatile"
    depth: int = 10
    value_map: dict = dataclass_field(default_factory=dict)
    json_payload: bool = False
    enabled: bool = True

    @property
    def configured(self):
        return self.enabled and bool(self.topic and self.message_type)

    def validate(self):
        if not all(isinstance(x, str) for x in
                   (self.id, self.label, self.group, self.topic, self.message_type, self.field)):
            raise ValueError("식별자·토픽·타입·필드는 문자열이어야 합니다.")
        if bool(self.topic) != bool(self.message_type):
            raise ValueError(f"{self.label}: 토픽명과 메시지 타입을 함께 입력하세요.")
        if self.topic and not self.topic.startswith("/"):
            raise ValueError(f"{self.label}: 절대 토픽명 /... 을 사용하세요.")
        if self.message_type and not re.fullmatch(r"[A-Za-z]\w*/msg/[A-Za-z]\w*", self.message_type):
            raise ValueError("메시지 타입 형식: package/msg/Type")
        if self.mode not in ("bool", "text"):
            raise ValueError("판정 방식은 bool 또는 text입니다.")
        if not math.isfinite(float(self.stale_after)) or self.stale_after <= 0:
            raise ValueError("수신 만료 시간은 0보다 큰 유한값이어야 합니다.")
        if self.reliability not in ("best_effort", "reliable") or self.durability not in ("volatile", "transient_local"):
            raise ValueError("지원하지 않는 QoS 설정입니다.")
        if not isinstance(self.filters, dict) or not isinstance(self.value_map, dict):
            raise ValueError("조건과 값 변환은 JSON 객체여야 합니다.")
        if isinstance(self.depth, bool) or not isinstance(self.depth, int) or not 1 <= self.depth <= 1000:
            raise ValueError("QoS depth는 1~1000 정수입니다.")
        if self.id in CONTEXT_IDS and (self.mode != "text" or self.latch or self.filters):
            raise ValueError("공정/차체 ID는 text, 비고정, 조건 없음으로 설정하세요.")
        for value in self.filters.values():
            if isinstance(value, str) and value.startswith("$") and value[1:] not in CONTEXT_IDS:
                raise ValueError("$cycle_id와 $vehicle_id만 참조할 수 있습니다.")
        if self.latch:
            refs = set(v for v in self.filters.values() if isinstance(v, str))
            if not {"$cycle_id", "$vehicle_id"}.issubset(refs):
                raise ValueError("완료 이벤트 고정은 cycle_id와 vehicle_id 조건이 모두 필요합니다.")
            if self.durability != "volatile":
                raise ValueError("완료 이벤트 고정은 과거 재전달을 피하도록 volatile만 지원합니다.")

@dataclass
class Observation:
    value: object = None
    matched: bool | None = None
    received: float | None = None
    count: int = 0
    error: str = ""
    reason: str = ""

class Store:
    def __init__(self, bindings):
        self.bindings = list(bindings)
        self.by_id = {b.id: b for b in self.bindings}
        self.states = {b.id: Observation() for b in self.bindings}
        self.events = deque(maxlen=500)
        self._context_valid = False

    def event(self, level, source, message):
        item = {"time": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "level": level, "source": source, "message": message}
        self.events.appendleft(item)
        return item

    def status(self, key, now=None):
        b = self.by_id.get(key)
        if b is None or not b.configured:
            return "UNBOUND", "미연결"
        s = self.states[key]
        if s.error:
            return "ERROR", "필드/타입 오류"
        if s.received is None:
            return "UNKNOWN", s.reason or "미수신"
        now = time.monotonic() if now is None else now
        if now - s.received > b.stale_after and not b.latch:
            return "STALE", "수신 만료"
        if b.mode == "text":
            return "VALUE", str(s.value)
        return ("TRUE", "충족") if s.matched else ("FALSE", "미충족")

    def context(self, key, now):
        status, _ = self.status(key, now)
        return self.states[key].value if status == "VALUE" else None

    def expire_context(self, now):
        valid = all(self.context(k, now) not in (None, "") for k in CONTEXT_IDS)
        if self._context_valid and not valid:
            self.invalidate("작업 식별 정보 수신 만료")
        self._context_valid = valid

    def invalidate(self, reason):
        for b in self.bindings:
            if b.id not in CONTEXT_IDS:
                old = self.states[b.id]
                self.states[b.id] = Observation(count=old.count, reason=reason)

    def apply(self, topic, message_type, payload, now=None):
        now = time.monotonic() if now is None else now
        self.expire_context(now)
        # Update identities first even if they share a topic with work results.
        selected = sorted(
            (b for b in self.bindings if b.configured and b.topic == topic and b.message_type == message_type),
            key=lambda b: b.id not in CONTEXT_IDS)
        for b in selected:
            s = self.states[b.id]
            try:
                data = payload
                if b.json_payload:
                    if not isinstance(payload, dict) or not isinstance(payload.get("data"), str):
                        raise ValueError("JSON payload는 문자열 data 필드가 필요합니다.")
                    data = json.loads(payload["data"])
                accept = True
                for path, expected in b.filters.items():
                    if isinstance(expected, str) and expected.startswith("$"):
                        expected = self.context(expected[1:], now)
                        if expected in (None, ""):
                            accept = False
                            break
                    if not strict_equal(field_at(data, path), expected):
                        accept = False
                        break
                if not accept:
                    if s.received is None:
                        s.reason = "차체/작업 조건 대기"
                    continue
                value = field_at(data, b.field)
                if isinstance(value, (dict, list)):
                    raise ValueError("표시/판정 필드에는 단일 값을 선택하세요.")
                mapped = b.value_map.get(str(value), value)
                if isinstance(mapped, float) and not math.isfinite(mapped):
                    raise ValueError("유효하지 않은 숫자입니다.")
                matched = strict_equal(mapped, b.expected) if b.mode == "bool" else None
                if b.id in CONTEXT_IDS and value in (None, ""):
                    raise ValueError("빈 작업 식별 정보입니다.")
                if b.id in CONTEXT_IDS and value != s.value:
                    self.invalidate("차체/공정 ID 변경")
                    self._context_valid = False
                changed = s.received is None or s.value != mapped or s.matched != matched or bool(s.error)
                self.states[b.id] = Observation(mapped, matched, now, s.count + 1)
                if changed:
                    self.event("RX", b.label, f"{mapped!s}"[:240])
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                detail = f"{b.field}: {type(exc).__name__}: {exc}"[:250]
                if s.error != detail:
                    self.event("ERROR", b.label, detail)
                self.states[b.id] = Observation(count=s.count, error=detail)
        valid = all(self.context(k, now) not in (None, "") for k in CONTEXT_IDS)
        if self._context_valid and not valid:
            self.invalidate("작업 식별 정보 오류")
        self._context_valid = valid

def defaults():
    rows = [
        ("cycle_id", "공정 실행 ID", "중앙", "text"),
        ("vehicle_id", "차체 ID", "중앙", "text"),
        ("phase", "현재 공정 단계", "중앙", "text"),
        ("central.work_state", "현재 단계 작업 상태", "중앙", "text"),
        ("central.detail", "현재 상태 설명·대기 이유", "중앙", "text"),
        ("central.ready", "중앙 제어 준비", "중앙", "bool"),
        ("central.move_allowed", "AGV 이동 허가", "중앙", "bool"),
        ("central.error", "중앙 오류", "중앙", "text"),
        ("agv.zone", "AGV 현재 구역", "AGV", "text"),
        ("agv.moving", "AGV 이동 중", "AGV", "bool"),
    ]
    for zone in (1, 2, 3):
        rows.append((f"agv.arrived{zone}", f"구역 {zone} 정차 완료", "AGV", "bool"))
    rows.append(("agv.exited", "완성구역 도착", "AGV", "bool"))
    for key, name in (("ml", "좌측 장착"), ("mr", "우측 장착"),
                      ("fl", "좌측 체결"), ("fr", "우측 체결")):
        rows.extend((f"{key}.{suffix}", f"{name} {label}", name, mode)
                    for suffix, label, mode in (
                        ("ready", "준비", "bool"), ("task", "현재 작업", "text"),
                        ("clear", "안전 후퇴", "bool"), ("error", "오류", "text")))
        if key.startswith("m"):
            rows.append((f"{key}.released", f"{name} 파지 해제", name, "bool"))
        for axle, label in (("front", "앞바퀴"), ("rear", "뒷바퀴")):
            rows.append((f"{key}.{axle}", f"{name} {label} 작업 완료", name, "bool"))
    for key, name in (("conv.left", "좌측 컨베이어"), ("conv.right", "우측 컨베이어")):
        rows.append((key, name + " 상태", "컨베이어", "text"))
    rows.extend([("sim.state", "시뮬레이션 상태", "시스템", "text"),
                 ("sim.time", "시뮬레이션 시간", "시스템", "text"),
                 ("sim.rtf", "실시간 배율", "시스템", "text")])
    for side, name in (("left", "좌측 레일"), ("right", "우측 레일")):
        for suffix, title in (("position", "확인 위치"), ("target", "목적지"), ("state", "상태")):
            rows.append((f"rail.{side}.{suffix}", name+" "+title, name, "text"))
    for key in ("ml", "mr", "fl", "fr"):
        rows.append((key+".state", key+" 작업 상태", "장치", "text"))
    from .rail_observer import wire_bindings
    return [Binding(id=i, label=l, group=g, mode=m) for i,l,g,m in rows] + wire_bindings()

def load_config(path):
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if raw.get("version") not in (1,2):
        raise ValueError("지원하지 않는 설정 버전입니다.")
    bindings = [Binding(**x) for x in raw["bindings"]]
    if len({b.id for b in bindings}) != len(bindings):
        raise ValueError("신호 ID가 중복됩니다.")
    required = {b.id for b in defaults()}
    optional = {'central.work_state', 'central.detail'} | {b.id for b in defaults() if b.id.startswith(('wire.', 'rail.')) or b.id in ('ml.state','mr.state','fl.state','fr.state')}
    if raw['version']==2:
        if any(not b.id.startswith('wire.') or b.id not in required for b in bindings):
            raise ValueError('현재 설정에는 wire.* 공정 신호만 저장합니다.')
    elif not required-optional <= {b.id for b in bindings} <= required:
        raise ValueError("기본 신호 ID 목록을 유지하세요.")
    bindings.extend(b for b in defaults() if b.id not in {x.id for x in bindings})
    if raw['version']==2:
        for b in bindings:
            if not b.id.startswith('wire.'):b.enabled=False
    groups = {}
    for b in bindings:
        b.validate()
        if b.configured:
            key = (b.topic, b.message_type)
            qos = b.reliability, b.durability, b.depth
            if key in groups and groups[key] != qos:
                raise ValueError(f"{b.topic}: 같은 토픽/타입의 QoS는 동일해야 합니다.")
            groups[key] = qos
    return bindings

def save_config(path, bindings):
    for b in bindings:
        b.validate()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps({"version":1, "bindings":[asdict(b) for b in bindings]},
                               ensure_ascii=False, indent=2), encoding="utf-8")
    # Validate complete file before replacing a working configuration.
    load_config(temp)
    temp.replace(path)
