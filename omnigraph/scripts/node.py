"""cell_runtime 진입점 — ScriptNode 본문. 빌더가 @...@를 채운다.

role이 "tick"이면 물리 스텝마다 런타임을 진행하고, 아니면 그 이름의 구독 노드가 받은 메시지를 넘긴다.
빌드 VERSION이 바뀌면 cell_runtime 모듈을 새로 읽는다(코드 수정 반영).

주의: Isaac 5.1 ScriptNode는 모든 ScriptNode 스크립트를 같은 전역 이름공간에서 실행한다.
모듈 전역 상수(ROLE 등)는 마지막에 컴파일된 노드 값으로 덮이므로, 노드별 값은 함수 기본값에 묶는다.
"""
import os
import shutil
import sys


def _cn7_load(omnigraph_dir, version):
    if omnigraph_dir not in sys.path:
        sys.path.insert(0, omnigraph_dir)
    module = sys.modules.get("cell_runtime")
    if module is None or getattr(module, "BUILD", None) != version:
        for name in [n for n in sys.modules if n == "cell_runtime" or n.startswith("cell_runtime.")]:
            del sys.modules[name]
        # Isaac의 파이썬은 소스가 바뀌어도 예전 __pycache__를 그대로 읽는다 → 지우고, 새로 쓰지도 않는다
        shutil.rmtree(os.path.join(omnigraph_dir, "cell_runtime", "__pycache__"), ignore_errors=True)
        before, sys.dont_write_bytecode = sys.dont_write_bytecode, True
        try:
            import cell_runtime
        finally:
            sys.dont_write_bytecode = before
        cell_runtime.BUILD = version
        module = cell_runtime
    return module


def compute(db, role="@ROLE@", version="@VERSION@", config="@CONFIG@", omnigraph_dir="@OMNIGRAPH_DIR@"):
    rt = _cn7_load(omnigraph_dir, version)
    if role == "tick":
        rt.tick(db, version, config)
    else:
        rt.receive(db, version, config, role)
    return True


def cleanup(db):
    module = sys.modules.get("cell_runtime")
    if module is not None:
        module.cleanup(db)
