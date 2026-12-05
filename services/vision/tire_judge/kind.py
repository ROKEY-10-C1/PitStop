"""맵 불량 사진 이름 -> 빌드가 붙인 결함 종류(eval_map.py의 종류 정답)."""
from __future__ import annotations

import re

NAME_RE = re.compile(r"^car(\d+)_([FR][LR])_(\d+)_")


def kind_of_name(name: str):
    """맵 불량 사진 이름(car1_FR_0_4_p4.png) -> 빌드가 붙인 결함 종류. 리플레이 맵과 같은 규칙(타이어 ID crc32)."""
    m = NAME_RE.match(name)
    if not m:
        return None
    import zlib
    tid = f"car{m.group(1)}/{m.group(2)}#{m.group(3)}"
    outlet = ("scratch", "hole", "wrong_material", "wheel_scratch", "wheel_hole")   # isaac/scene_build/visuals.OUTLET_DEFECTS 순서
    return outlet[zlib.crc32(tid.encode()) % len(outlet)]
