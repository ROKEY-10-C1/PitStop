"""호환용 연결: 장착 제어 라이브러리는 cn7_common/mount/mount_control.py로 옮겼다(2026-11-29).

`import mount_control`은 같은 모듈 객체를 돌려준다. 새 코드는 `from cn7_common.mount import mount_control`을 쓴다.
단독 반복 시험 실행기(mount_bench.py)는 2026-12-01 통합 셀로 합치면서 지웠다. 차 전체 공정은 ./omnigraph/run_fabric.sh.
"""
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE.parent) not in sys.path:
    sys.path.append(str(_HERE.parent))
from cn7_common.mount import mount_control as _module  # noqa: E402
sys.modules[__name__] = _module
