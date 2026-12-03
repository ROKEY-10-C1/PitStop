"""셀 그래프 공정 경로(common/cell/plan.make_plan) → mission.py 단계. rclpy·Isaac 없이 import 가능.

경로는 한 곳(plan.py)에서만 정한다(제어 로직 단일화, docs/RUNTIME_STRATEGY.md). mission.py는 빌더가 쓴
isaac/scene/cell_runtime.json의 route를 읽어 같은 단계를 레인 추종으로 몬다(2026-12-01).

단계 {"name", "target": [x, y, yaw], "kind": follow|dock|release|lift, "slow", "field", "lift", "pre", "post"}
동작 문자열: "lift:<이름>", "report:<상태>", "station:B", "wait:B"
"""
import json
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)

from common.cell.plan import make_plan  # noqa: E402

PRE_REPORTS = {"undocked"}                     # 리프트를 내리기 전에 알림(셀이 비기 시작, Isaac이 물리 설비에서 나옴)


def load_route(config_path):
    with open(config_path, encoding="utf-8") as handle:
        return json.load(handle)["route"]


def mission_steps(route, task, slot=1, out_slot=None, charge_slot=None):
    """task "bring": 처음 ~ B 도킹, "discharge": B 대기 ~ 충전 칸. 출고·충전 칸 기본값은 입고 칸 번호."""
    plan = make_plan(route, slot, out_slot, charge_slot)
    out = []
    prev_target = tuple(route["start"]) if route.get("start") else None
    prev_lift = "entry"
    for s in plan:
        target = [float(v) for v in s["target"]]
        lift = s["lift"]
        report = s.get("report")
        pre, post = [], []
        if s.get("wait"):
            kind = "release"
            post.append("wait:%s" % s["wait"])
        elif report == "docked":
            kind = "dock"
            post += ["lift:%s" % lift, "station:B"]
        else:
            same = prev_target is not None and all(abs(a - b) < 1e-9 for a, b in zip(target, prev_target))
            kind = "lift" if same else "follow"
            if lift != prev_lift:
                post.append("lift:%s" % lift)
        if report and report != "docked":
            (pre if report in PRE_REPORTS else post).append("report:%s" % report)
            if report in PRE_REPORTS:
                pre.insert(0, pre.pop())
        out.append({"name": s["name"], "target": target, "kind": kind, "slow": s.get("field") == "near",
                    "field": s.get("field", "full"), "lift": lift, "pre": pre, "post": post,
                    "fine": bool(s.get("fine")), "world": bool(s.get("world"))})
        prev_target, prev_lift = tuple(target), lift
    split = next(i for i, x in enumerate(out) if x["kind"] == "release")
    if task == "bring":
        return out[:split]
    if task == "discharge":
        return out[split:]
    raise ValueError("task: bring | discharge")
