"""OmniGraph ScriptNode가 부르는 셀 런타임 패키지.

ScriptNode 본문(isaac/scripts/node.py)은 이 패키지를 import해 tick()/receive()/cleanup()만 부른다.
Runtime은 그래프 경로마다 하나, builtins에 둔다(모듈을 다시 읽어도 이전 Runtime을 닫을 수 있게).
빌드 VERSION이 바뀌면 이전 Runtime을 닫고 새로 만든다.
"""
import builtins
import json
import os
import sys

# 공용 패키지(control)는 저장소 루트에 있다. 그래프 진입점(node.py)은 isaac/만 sys.path에 넣는다.
_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _REPO not in sys.path:
    sys.path.insert(0, _REPO)

BUILD = None                                                  # node.py가 빌드 VERSION을 기록
REGISTRY = builtins.__dict__.setdefault("_cn7_runtime", {})   # graph → (version, Runtime)


def _graph(db):
    return db.node.get_graph().get_path_to_graph()


def get_runtime(db, version, config_path):
    """하위 모듈 runtime.py를 import하면 패키지 속성 runtime이 모듈로 덮이므로 이름을 달리한다."""
    from .runtime import Runtime
    graph = _graph(db)
    entry = REGISTRY.get(graph)
    if entry is None or entry[0] != version:
        if entry is not None:
            entry[1].close()
        with open(config_path, encoding="utf-8") as handle:
            config = json.load(handle)
        REGISTRY[graph] = (version, Runtime(graph, config))
    return REGISTRY[graph][1]


def tick(db, version, config_path):
    import omni.graph.core as og
    rt = get_runtime(db, version, config_path)
    fire = rt.step(float(db.inputs.deltaSeconds))
    for node in rt.config["tx_nodes"]:
        setattr(db.outputs, "tx_" + node, node in fire)     # Gate_<노드>(Branch)가 보고 발행
    db.outputs.execOut = og.ExecutionAttributeState.ENABLED


def receive(db, version, config_path, name):
    rt = get_runtime(db, version, config_path)
    from control.amr_topics import split_amr_node
    if split_amr_node(name)[0] == "CmdVel":                 # CmdVel(AMR 1), CmdVel_2, …
        lin = rt.io.get(name, "outputs:linearVelocity")
        ang = rt.io.get(name, "outputs:angularVelocity")
        if lin is not None and ang is not None:
            rt.receive(name, (float(lin[0]), float(lin[1]), float(ang[2])))
        return
    value = rt.io.get(name, "outputs:data")
    if value is not None:
        rt.receive(name, value)


def cleanup(db):
    entry = REGISTRY.pop(_graph(db), None)
    if entry is not None:
        entry[1].close()
