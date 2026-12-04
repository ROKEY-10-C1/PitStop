"""실행 중인 Isaac에서 ROS2 브리지를 켠다 — Isaac을 ROS 환경 없이 띄운 경우용.

LD_LIBRARY_PATH는 프로세스 시작 때만 링커가 읽으므로 나중에 바꿔도 dlopen 의존성 검색에 안 쓰인다.
대신 브리지 내장 Jazzy 라이브러리(exts/isaacsim.ros2.bridge/jazzy/lib)를 의존 순서대로 RTLD_GLOBAL로
미리 올려 둔다. 이미 올라간 soname은 다시 찾지 않으므로 브리지가 dlopen할 때 성공한다.
rmw 구현 이름 검색(rcpputils)은 실행 중 getenv를 쓰므로 환경 변수도 함께 맞춘다.
/opt/ros 라이브러리는 섞지 않는다(버전이 달라 충돌 위험).
"""
import ctypes
import glob
import os

import omni.graph.core as og
import omni.kit.app

BRIDGE = "isaacsim.ros2.bridge"


def bridge_ok():
    node_type = og.get_node_type(BRIDGE + ".ROS2Context")
    return bool(node_type) and node_type.is_valid()


def preload(lib_dir):
    """의존성이 풀릴 때까지 반복해서 올린다. (올린 수, 못 올린 이름 목록)."""
    pending = sorted(glob.glob(os.path.join(lib_dir, "*.so*")))
    loaded = 0
    while pending:
        failed = []
        for path in pending:
            try:
                ctypes.CDLL(path, mode=ctypes.RTLD_GLOBAL)
                loaded += 1
            except OSError:
                failed.append(path)
        if len(failed) == len(pending):
            break
        pending = failed
    return loaded, [os.path.basename(p) for p in pending]


def ensure_bridge(distro="jazzy", rmw="rmw_fastrtps_cpp"):
    manager = omni.kit.app.get_app().get_extension_manager()
    if manager.is_extension_enabled(BRIDGE) and bridge_ok():
        return "already"
    found = [e.get("path") for e in manager.get_extensions() if e.get("name") == BRIDGE and e.get("path")]
    root = found[0] if found else os.path.join(os.environ.get("ISAAC_SIM") or os.environ.get("ISAAC_SIM_ROOT") or os.path.expanduser("~/isaacsim"), "exts", BRIDGE)
    lib_dir = os.path.join(root, distro, "lib")
    os.environ.setdefault("ROS_DISTRO", distro)
    os.environ.setdefault("RMW_IMPLEMENTATION", rmw)
    paths = [p for p in os.environ.get("LD_LIBRARY_PATH", "").split(":") if p]
    if lib_dir not in paths:
        os.environ["LD_LIBRARY_PATH"] = ":".join(paths + [lib_dir])
    # 체결 장면(cell_scene.usda)과 함께 쓰면 첫 렌더 프레임에 Isaac이 죽는다(2026-11-29 확인) → isaac/run.sh 사용
    import carb
    carb.log_warn("ROS2 브리지 lib를 실행 중에 미리 올림 — 체결 장면을 열면 죽을 수 있음. isaac/run.sh로 띄우세요.")
    loaded, missing = preload(lib_dir)
    manager.set_extension_enabled_immediate(BRIDGE, True)
    if not bridge_ok():
        raise RuntimeError("ROS2 브리지를 못 켬 (내장 lib %d개 올림, 실패 %s)" % (loaded, missing[:5]))
    return "preloaded %d libs" % loaded
