"""호환용 연결: 장착 제어 라이브러리는 cn7_common/mount/mount_control.py로 옮겼다(2026-11-29).

`import mount_control`은 같은 모듈 객체를 돌려준다. `python.sh wheel_mount_sim/mount_control.py ...`는 단독 시험
실행기(mount_bench.py)를 부른다. 새 코드는 `from cn7_common.mount import mount_control`을 쓴다.
"""
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE.parent) not in sys.path:
    sys.path.append(str(_HERE.parent))
if __name__ == "__main__":
    sys.path.insert(0, str(_HERE))
    import mount_bench
    mount_bench.main()
else:
    from cn7_common.mount import mount_control as _module
    sys.modules[__name__] = _module
