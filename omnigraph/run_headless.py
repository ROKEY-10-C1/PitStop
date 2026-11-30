"""OmniGraph 셀을 standalone으로 띄운다 — 같은 cell_scene.usda·같은 그래프·같은 ROS2 토픽.

GUI에서 Play하는 것과 그래프·런타임 코드가 같다. 차이는 시계를 이 스크립트 루프가 돌린다는 것뿐이다
(헤드리스 반복 시험, 자동 종료, 결과 출력). ROS2 송수신은 그래프의 C++ 노드가 맡는다(rclpy 없음).

실행은 launcher로 한다 (ROS2 브리지 라이브러리 경로를 프로세스 시작 전에 맞춤):
    ./omnigraph/run.sh                     # 헤드리스, 필요하면 장면 빌드, 바로 Play
    ./omnigraph/run.sh --build             # 장면·그래프 다시 빌드
    ./omnigraph/run.sh --gui               # 창 띄우고 Play 버튼은 사람이 누름 (--play면 바로 시작)
    CN7_AUTO_RELEASE=none ./omnigraph/run.sh --build   # 외부 허가(/wheel_cell/amr_release)만 기다림
다른 터미널에서 시퀀서:  ./omnigraph/tools/cell_sequencer.sh

끝나는 조건(헤드리스): AMR 경로 끝, 설비 오류, --t-max(물리 시간) 초과. 결과는 RESULT 줄(JSON).
"""
import argparse
import builtins
import json
import os
import runpy
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
SCENE = os.path.join(os.environ.get("CN7_SCENE_DIR") or os.path.join(REPO, "scene"), "cell_scene.usda")

ap = argparse.ArgumentParser(description="OmniGraph 셀 standalone 실행")
ap.add_argument("--gui", action="store_true", help="창을 띄운다 (Play는 직접, --play면 바로)")
ap.add_argument("--play", action="store_true", help="--gui에서도 바로 Play")
ap.add_argument("--build", action="store_true", help="장면·그래프를 다시 빌드한다")
ap.add_argument("--t-max", type=float, default=400., help="물리 시간 상한(s), 헤드리스")
ap.add_argument("--until-placed", action="store_true", help="출고 칸에 차를 내려놓으면 끝(빈 AMR 복귀 생략)")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": not args.gui, "multi_gpu": False,
                     "width": 1600, "height": 900})

import carb  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

lib = os.path.join("isaacsim.ros2.bridge", "jazzy", "lib")
if lib not in os.environ.get("LD_LIBRARY_PATH", ""):
    carb.log_warn("LD_LIBRARY_PATH에 ROS2 브리지 lib가 없음 → omnigraph/run.sh로 실행하세요")
for name in ("isaacsim.ros2.bridge", "omni.graph.scriptnode"):
    enable_extension(name)
carb.settings.get_settings().set("/app/omni.graph.scriptnode/opt_in", True)
app.update()

ctx = omni.usd.get_context()
if args.build or not os.path.exists(SCENE):
    runpy.run_path(os.path.join(HERE, "build_cell_graph.py"), run_name="builder")   # 끝나면 장면을 연다
else:
    ctx.open_stage(SCENE)
for _ in range(10):
    app.update()
while ctx.get_stage_loading_status()[2]:
    app.update()
print("SCENE", ctx.get_stage().GetRootLayer().identifier, flush=True)

if os.environ.get("CN7_FABRIC") == "1":
    # PhysX → Fabric(omni.physx.fabric): 몸체 자세를 USD에 쓰지 않고 Fabric에만 쓴다. 화면은 Fabric을 그린다.
    # 제어 코드는 자세를 PhysX에서 직접 읽는다(USD 자세를 읽는 곳은 진단 로그뿐). omnigraph/run_fabric.sh
    enable_extension("omni.physx.fabric")
    s = carb.settings.get_settings()
    for key in ("/physics/updateToUsd", "/physics/updateVelocitiesToUsd", "/physics/updateParticlesToUsd",
                "/physics/updateResidualsToUsd"):
        s.set_bool(key, False)
    app.update()
    print("FABRIC on: PhysX → Fabric, USD writeback off", flush=True)

timeline = omni.timeline.get_timeline_interface()
if not args.gui or args.play:
    timeline.play()


def runtime():
    entry = builtins.__dict__.get("_cn7_runtime", {}).get("/World/CellGraph")
    return entry[1] if entry else None


def result(rt, reason):
    out = {"end": reason, "sim_s": round(timeline.get_current_time(), 2)}
    if rt is not None:
        amr = rt.amr
        out["amr_step"] = amr.plan[min(amr.index, len(amr.plan) - 1)]["name"]
        out["amr_done"] = amr.index >= len(amr.plan)
        plant = rt.plant
        if plant is not None:
            out["plant_state"] = plant.state
            out["phase"] = plant.phase
            out["fault"] = plant.fault
            if plant.state == "bound":
                out["wheels"] = {w: plant.result(w) for w in ("FL", "FR", "RL", "RR")}
                out["fasten"] = {f.task.corner: {k: v for k, v in f.result().items()
                                                 if k in ("state", "operation", "message", "seat_error_mm",
                                                          "attached_nuts", "loaded_nuts")}
                                 for f in plant.fasten.values()}
    return out


wall0, last = time.perf_counter(), 0.
reason = "closed"
try:
    while app.is_running():
        app.update()
        if args.gui:
            continue
        sim = timeline.get_current_time()
        rt = runtime()
        if rt is not None and rt.amr.index >= len(rt.amr.plan):
            reason = "route_done"
            break
        if args.until_placed and rt is not None and any(
                s.get("report") == "placed" for s in rt.amr.plan[:rt.amr.index]):
            reason = "route_done"                   # 출고 칸에 내려놓음 (복귀 생략)
            break
        if rt is not None and rt.plant is not None and rt.plant.fault:
            reason = "fault"
            break
        if sim >= args.t_max:
            reason = "t_max"
            break
        if sim - last >= 10.:
            last = sim
            wall = time.perf_counter() - wall0
            print("SPEED sim %.1f s wall %.1f s x%.2f" % (sim, wall, sim / max(wall, 1e-9)), flush=True)
except KeyboardInterrupt:
    reason = "interrupted"

out = result(runtime(), reason)
out["wall_s"] = round(time.perf_counter() - wall0, 1)
print("RESULT", json.dumps(out, ensure_ascii=False, default=str), flush=True)
code = 0 if reason == "route_done" and not out.get("fault") else 1
timeline.stop()
app.update()
sys.stdout.flush()
os._exit(code)          # SimulationApp.close()는 종료 코드를 0으로 덮는다
