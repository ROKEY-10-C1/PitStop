"""호환용 연결: 이 모듈은 cn7_common/cell/physical_data.py로 옮겼다(2026-11-29).

예전 실행기와 다른 폴더 코드의 `import physical_data`이 그대로 동작하도록 같은 모듈 객체를 돌려준다. 새 코드는
`from cn7_common.cell import physical_data`을 쓴다.
"""
import sys
from pathlib import Path

_REPO = str(Path(__file__).resolve().parents[1])
if _REPO not in sys.path:
    sys.path.append(_REPO)
if __name__ == "__main__":
    import runpy
    runpy.run_module("cn7_common.cell.physical_data", run_name="__main__", alter_sys=True)
else:
    from cn7_common.cell import physical_data as _module
    sys.modules[__name__] = _module
