"""체결 로봇 제어 연결: wheel_fasten_sim/fastening.py(FastenController, FastenTask)를 그대로 쓴다.

fastening.py는 담당자 폴더에 둔다. 이 모듈은 그 파일을 불러 같은 모듈 객체로 돌려준다:
    from cn7_common import fasten
    fasten.FastenController(...)
"""
import importlib.util
import sys

from .paths import FASTEN_DIR

# sys.path에 담당 폴더를 넣지 않고 파일을 바로 읽는다. 이름은 "fastening"으로 등록해 예전 `import fastening`과 같은 객체.
_module = sys.modules.get("fastening")
if _module is None:
    _spec = importlib.util.spec_from_file_location("fastening", FASTEN_DIR/"fastening.py")
    _module = importlib.util.module_from_spec(_spec)
    sys.modules["fastening"] = _module
    try:
        _spec.loader.exec_module(_module)
    except BaseException:
        del sys.modules["fastening"]
        raise
sys.modules[__name__] = _module
