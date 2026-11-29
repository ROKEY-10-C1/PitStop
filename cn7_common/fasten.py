"""체결 로봇 제어 연결: wheel_fasten_sim/fastening.py(FastenController, FastenTask)를 그대로 쓴다.

fastening.py는 담당자 폴더에 둔다. 이 모듈은 그 파일을 불러 같은 모듈 객체로 돌려준다:
    from cn7_common import fasten
    fasten.FastenController(...)
"""
import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[1]
for _sub in ("wheel_fasten_sim", "wheel_cell"):      # fastening.py의 `import conveyor` 등은 wheel_cell 호환 연결로 간다
    if str(_REPO/_sub) not in sys.path:
        sys.path.append(str(_REPO/_sub))
import fastening as _module  # noqa: E402

sys.modules[__name__] = _module
