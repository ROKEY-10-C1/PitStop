"""체결 로봇 제어(2026-12-02 옛 wheel_fasten_sim 코드, 2026-12-03 control/fasten으로 정리): fastening(상태 머신·모션), config, vision(촬영·프레임 합의),
vision_geometry, pose_estimator, vision_session(손목 D455·브래킷 장착).

    from control import fasten
    fasten.FastenController(...)

예전 코드가 `import fastening`으로 같은 모듈을 쓰므로 sys.modules["fastening"]에도 등록한다.
"""
import sys

from . import fastening as _fastening

sys.modules.setdefault("fastening", _fastening)
from .fastening import *  # noqa: F401,F403,E402
