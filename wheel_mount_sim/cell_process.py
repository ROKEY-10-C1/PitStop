"""Main process in the team cell map with the current mount control (mount_control.py, fixed cell by default).

The AMR brings the car from the gate and docks at A (floor clamps, lift up); both mount robots mount the front
wheels; the AMR indexes 2.720 m to B with the front wheels hanging on the studs; the fastening robots
(wheel_fasten_sim) run the front nuts while the mount robots mount the rear wheels; the AMR moves on to C (rear
wheels held to their hubs during the move), the fastening robots reload and run the rear nuts; the AMR leaves.

Mount robots: mount_control.MountSide (taught points, laser alignment, web pusher with MOUNT_FIXED=1).
Process steps: as cell_mount_run.py --process (kept unchanged as the earlier record).
PhysX results go to Fabric (no USD write-back); the fastening controllers read body poses from PhysX.

Usage:  ~/isaacsim/python.sh wheel_mount_sim/cell_process.py [--seed N] [--gui] [--video] [--out DIR]
                                                            [--random-cell] [--no-fasten] [--keep-going]
--random-cell: the earlier cell (hub tolerances, random tire spin, vision) instead of the fixed cell.
Writes <out>/summary.json, events.jsonl, replay.npz (mount_control.CellEnv.finish).
"""
import argparse
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent

ap = argparse.ArgumentParser()
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--gui", action="store_true", help="Isaac Sim window, played at real time (stays open at the end)")
ap.add_argument("--video", action="store_true", help="record the mount_control cameras to GIF/MP4 (slow)")
ap.add_argument("--out", default=None)
ap.add_argument("--t-max", type=float, default=300., help="simulated seconds before giving up")
ap.add_argument("--basic", action="store_true", help="slow commissioning profile")
ap.add_argument("--speed", type=float, default=None)
ap.add_argument("--transfer-speed", type=float, default=None)
ap.add_argument("--random-cell", action="store_true",
                help="hub tolerances, random tire spin and vision instead of the fixed cell (MOUNT_FIXED=0)")
ap.add_argument("--no-fasten", action="store_true", help="no fastening robots (completion signals are probed)")
ap.add_argument("--until-rear", action="store_true",
                help="mounting test: front wheels at A, index to B, rear wheels, then stop; no fastening robots")
ap.add_argument("--keep-going", action="store_true", help="go on to B, C and the exit even when a wheel is not seated")
ap.add_argument("--trace-car", type=float, default=None, metavar="T0",
                help="from simulated time T0: car, AMR deck, lift and clamp poses every 0.05 s (car_trace.jsonl)")
ap.add_argument("--no-dock-lock", action="store_true",
                help="clamps only: no dock lock (locating pins) and no lift brake (before/after comparison)")
ap.add_argument("--replay-frames", default=None, metavar="RUN_DIR",
                help="render RUN_DIR/replay.npz (no physics) through the comparison cameras to RUN_DIR/frames_<cam>/")
ap.add_argument("--t0", type=float, default=0.)
ap.add_argument("--t1", type=float, default=None)
ap.add_argument("--usd-writeback", action="store_true", help="write physics poses to USD every step (slow)")
args = ap.parse_args()

# Fixed cell unless asked otherwise: read by mount_control and cell_layout at import, by wheel_cell via CELL_CONFIG.
os.environ.setdefault("MOUNT_FIXED", "0" if args.random_cell else "1")
if os.environ["MOUNT_FIXED"] == "1":
    os.environ.setdefault("CELL_CONFIG", str(HERE/"config"/"fixed.json"))
sys.path.insert(0, str(HERE))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": not args.gui, "width": 1600 if args.gui else 960,
                     "height": 900 if args.gui else 540, "renderer": "RayTracedLighting", "anti_aliasing": 1,
                     "multi_gpu": False})

import mount_control as MC  # noqa: E402

FASTEN = not (args.no_fasten or args.until_rear)
FASTEN_USD = HERE.parent/"wheel_fasten_sim"/"wheel_fasten.usda"
HANG_GAP = .010    # m: the process goes on while each wheel still hangs on the pilot (12 mm) and the studs
                   # (cell_mount_run.py); each unit's own result keeps the params.MOUNTED limit.


class ProcessEnv(MC.CellEnv):
    """CellEnv with the car left at the gate for the AMR (no parking) and the fastening robots referenced in."""

    def _park_car_at_dock(self):
        stage = self.stage
        if FASTEN:
            # the fastening robots and nut magazines of wheel_fasten_sim at the same /World paths; the keyframe
            # ones of the scene are hidden (as cell_mount_run.py)
            sys.path.insert(0, str(FASTEN_USD.parent))
            for label in ("Left", "Right"):
                for name in (f"{label}FastenRobot", f"{label}NutMagazine"):
                    stage.DefinePrim(f"/World/{name}").GetReferences().AddReference(str(FASTEN_USD), f"/World/{name}")
                    old = stage.GetPrimAtPath(f"/World/Factory/{name}")
                    if old:
                        MC.UsdGeom.Imageable(old).MakeInvisible()

    def set_car_reference(self, dx):
        """Docked: the car stands where the teach assumed (dock A + dx). car_offset_mm() reports from here."""
        self.car_dx = dx
        r = self.cell.api.get_rigidbody_transformation(self.ROOT+"/CN7")
        self._car0 = np.array(r["position"], float)-np.array([dx, 0., 0.])


APPROACH_RAMP = (.10, .25, .50, .75)   # speed fractions of the insertion approach start
APPROACH_RAMP_LEN = .0015              # m per ramp segment (6 mm in all, ~0.15 s at 100 mm/s)
HUB_CHECK_MM = .15     # hub displacement from the taught pose that stops the insertion (dock displacement sensor)


class ProcessMountSide(MC.MountSide):
    """mount_control.MountSide with a hub check right before the insertion: with no vision the wheel goes to the
    taught hub, so a car pushed on the AMR (or the AMR in its clamps) stops the robot with the reason instead of
    jamming. In a real cell a displacement sensor at the dock gives this value."""

    def insert(self):
        if MC.PERCEPTION == "teach":
            R, o = self.hub_pose()
            Rh, oh = self.pose(self.station.hub_path)
            d = (oh-o)*1000
            n = float(np.linalg.norm(d))
            self.event("hub_check", d_mm=[round(float(v), 3) for v in d], d_norm_mm=round(n, 3))
            if n > HUB_CHECK_MM:
                raise MC.StopSide(f"hub {n:.2f} mm from the taught pose before insertion", "hub")
        yield from super().insert()

    def move_line(self, R_G, o0, o1, speed, stop=None):
        """As MountSide.move_line. In the insertion approach the move starts with a speed ramp: started at full
        speed from rest in one step, the tool and wheel (~40 kg) read a 480 N inertial spike on the flange F/T
        and the 400 N collision stop ended the approach at its first step (RR, seed 1, 2026-11-29). The stop
        stays armed all the way; a stop is logged with the force it saw."""
        if stop is None or self.phase != "insert":
            yield from super().move_line(R_G, o0, o1, speed, stop)
            return
        tare = self.tare_free
        hit = [False]

        def logged_stop():
            if stop():
                if not hit[0]:
                    f = self.ft_world()-tare
                    self.event("approach_stop", dF_N=[round(float(v), 1) for v in f])
                hit[0] = True
                return True
            return False
        o0, o1 = np.asarray(o0, float), np.asarray(o1, float)
        L = float(np.linalg.norm(o1-o0))
        u = (o1-o0)/L if L > 1e-9 else np.zeros(3)
        a = o0
        for frac in APPROACH_RAMP:                           # (speed fraction, length) segments, then full speed
            seg = min(APPROACH_RAMP_LEN, L-float((a-o0)@u))
            if seg <= 0:
                break
            b = a+u*seg
            yield from super().move_line(R_G, a, b, speed*frac, logged_stop)
            if hit[0]:
                return
            a = b
        if float((o1-a)@u) > 1e-6:
            yield from super().move_line(R_G, a, o1, speed, logged_stop)


if args.replay_frames:
    os.environ["MOUNT_CAMS"] = "none"              # only the comparison cameras below
env = ProcessEnv(app, args.seed, gui=args.gui, video=args.video or bool(args.replay_frames),
                 out=args.out or (str(Path(args.replay_frames)/"_replay_tmp") if args.replay_frames else None),
                 usd_writeback=args.usd_writeback, replay=bool(args.replay_frames), car_dynamic=True)


def replay_frames(run_dir, t0, t1):
    """Comparison cameras at the B mount station (rear-left hub), as the 2026-11-28 clamp issue: 'hub' looks at
    the hub from the front-left outside at hub height (50 mm); 'corner' looks along -y at the AMR's rear-left
    corner at floor height (200 mm telephoto, ~0.12 m wide) so a 1 mm chassis shift shows against the floor."""
    from PIL import Image
    import omni.replicator.core as rep
    st = [s for s in env.cell.stations if s.hub[0] > 0 and s.side > 0][0]
    hx, hy, hz = MC.process.DOCK_X+st.hub[0], abs(st.hub[1]), MC.process.HUB_Z
    ax = MC.process.DOCK_X+MC.process.WHEELBASE-1.0+.03      # AMR rear end at B (2.0 m deck) + 30 mm
    views = {"hub": (MC.UsdGeom, (hx+.54, hy+.27, hz), (hx, hy, hz), 50.),
             "corner": (MC.UsdGeom, (ax, 1.5, .20), (ax, .40, .20), 200.)}
    env.writers.clear()
    for k, (_, eye, tgt, focal) in views.items():
        path = env._camera(f"/World/CompareCams/{k}", eye, tgt, focal)
        rp = rep.create.render_product(path, (960, 540))
        a = rep.AnnotatorRegistry.get_annotator("rgb")
        a.attach(rp)
        env.writers[k] = (a, [])
    env.rep = rep
    MC.replay_video(env, run_dir, t0, t1, tag="cmp")
    for k, (_, frames) in env.writers.items():
        d = Path(run_dir)/f"frames_{k}"
        d.mkdir(exist_ok=True)
        for i, fr in enumerate(frames):
            Image.fromarray(fr).save(d/f"{i:04d}.jpg", quality=90)
        print("FRAMES", d, len(frames), flush=True)


if args.replay_frames:
    replay_frames(args.replay_frames, args.t0, args.t1)
    env.cell.close()
    app.close()
    sys.exit(0)
cell = env.cell
cell.carrier.locks_enabled = not args.no_dock_lock
prof = MC.Profile(args.basic, args.speed, args.transfer_speed)
front = env.stations(front=True)
units = [ProcessMountSide(env, lab, info, front[info["side"]], prof) for lab, info in cell.mount_arms.items()]
for u in units:
    u.command()
env.warmup()

FC = {}                                # side letter -> FastenController
proc = dict(result="incomplete")


class StopProcess(Exception):
    pass


def proc_event(name, **kv):
    env.log_event(dict(t=round(env.t, 3), side="AMR", event=name, **kv))


def amr_x():
    return round(float(cell.api.get_rigidbody_transformation(cell.carrier.path)["position"][0]), 4)


def fasten_tick():
    for f in FC.values():
        before = f.state
        if f.update(env.DT) == "FAILED":
            raise StopProcess(f"fasten {f.task.corner}: {f.message}")
        if f.state != before:
            print("FASTEN", round(env.t, 2), f.task.corner, f.operation, f.state, flush=True)


def wait_fasten(tag):
    while not all(f.state == "DONE" for f in FC.values()):
        yield
    for f in FC.values():
        proc_event(f"{tag}_{f.task.corner}", **{k: v for k, v in f.result().items() if k != "state"})


TRIM_TOL = .00005      # m: hub height within 0.05 mm of the taught one
TRIM_SETTLE = .4       # s after each lift correction (servo and car on its pads)
TRIM_TRIES = 6


def trim_height(stations, dx):
    """AMR lift aligns the hub height to the taught pose (the lift stops within 6 mm by itself, carrier.ready;
    the fixed cell has no vision). The height comes from a sensor at the dock in a real cell; here the hub pose."""
    keys = [f"{st.name}:hub:dx{dx:.3f}" for st in stations]
    if MC.PERCEPTION != "teach" or not all(k in env.teach for k in keys):
        return
    c = cell.carrier
    c.lock_lift(cell.api, False)                  # brake off while the lift corrects
    for i in range(TRIM_TRIES):
        for _ in range(int(TRIM_SETTLE/env.DT)):
            yield
        dz = float(np.mean([env.pose(st.hub_path)[1][2]-env.teach[k]["o"][2] for st, k in zip(stations, keys)]))
        proc_event("lift_trim", step=i, hub_dz_mm=round(dz*1000, 3), trim_mm=round(c.lift_trim*1000, 3))
        if abs(dz) < TRIM_TOL:
            c.lock_lift(cell.api, True)               # lift brake: the insertion press does not move the car
            return
        c.lift_trim -= dz
        c.lift_drive.Set(c.lift_target+c.lift_trim+c.lift_load/c.stiffness)
    raise StopProcess(f"lift trim: hub still {dz*1000:.2f} mm from the taught height")


def mount(stations):
    """Both robots: one wheel each on the given stations (taught hub pose at the current car_dx)."""
    for u in units:
        u.station = stations[u.side]
        u.result, u.fail_reason = "incomplete", None
        R, o = u.hub_pose() if MC.PERCEPTION == "teach" else (None, None)
        if o is not None:                           # how far the AMR-placed hub is from the taught one
            Rh, oh = u.pose(u.station.hub_path)
            d = (oh-o)*1000
            u.event("hub_vs_teach", d_mm=[round(float(v), 3) for v in d], d_norm_mm=round(float(np.linalg.norm(d)), 3),
                    axis_deg=round(float(np.degrees(np.arccos(np.clip(Rh[:, 2]@R[:, 2], -1, 1)))), 4))
        u.load(u.guarded(u.run_cycle()))
    while any(u.busy() for u in units):
        yield


def hung(tag):
    for u in units:
        if u.result != "mounted" and u.result.startswith("stopped"):
            if args.keep_going:
                proc_event(f"{tag}_skipped_{u.label}", reason=u.result)
                continue
            raise StopProcess(f"{tag} {u.label}: {u.result}")
        rel, _ = u.seat()
        if rel[2] > HANG_GAP and not args.keep_going:
            raise StopProcess(f"{tag} {u.label}: wheel off the hub, gap {rel[2]*1000:.1f} mm")


def carried(tag, stations):
    """Hung wheels after an AMR move: still on the studs (gap, radial offset and tilt to the hub)."""
    for st in stations:
        Rh, oh = env.pose(st.hub_path)
        Rw, ow = env.pose(st.wheel)
        rel = Rh.T@(ow-oh)
        tilt = float(np.degrees(np.arccos(np.clip(Rh[:, 2]@Rw[:, 2], -1, 1))))
        env.log_event(dict(t=round(env.t, 3), side=st.name, event=tag, gap_mm=round(float(rel[2])*1000, 3),
                           tilt_deg=round(tilt, 3), radial_mm=round(float(np.hypot(rel[0], rel[1]))*1000, 3)))


def index(completed, tag):
    proc_event(f"index_{tag}", amr_x=amr_x())
    while not cell.advance_amr(completed=completed, robots_clear=True, load_secured=True):
        if env.t > args.t_max-1:
            c = cell.carrier
            faults = [(u.name, u.phase) for u in cell.stations if u.phase in MC.process.__dict__.get("INTERLOCK_FAULTS", ())]
            raise StopProcess(f"index to {tag} refused (stop {cell.amr_stop}, interference {cell.interference[:1]}, "
                              f"ready {c.ready}, arrived {c.index_arrived}, clamps {len(c.clamp_contacts)}/{len(c.clamps)}, "
                              f"pending {cell.amr_index_pending}, buffer {cell.buffer_active}, faults {faults[:2]}, "
                              f"phases {sorted(set(u.phase for u in cell.stations))})")
        yield
    while cell.amr_index_pending:
        yield
    proc_event(f"stopped_{tag}", amr_x=amr_x(), stop=cell.amr_stop)


def transport_holds(on):
    """Rear wheels hung on the studs, held to their hubs for the B -> C move (as cell_mount_run.py)."""
    from fastening import FastenController
    reader = FC["L"].task
    cache = MC.UsdGeom.XformCache()
    for corner in ("RL", "RR"):
        path = f"/World/TransportHolds/{corner}"
        if on:
            frame, wheel = (reader.get_world_pose(f"{env.ROOT}/{corner}/{part}", cache) for part in ("Hub", "Wheel"))
            FastenController.fixed_joint(env.stage, path, f"{env.ROOT}/{corner}/Hub", f"{env.ROOT}/{corner}/Wheel",
                                         frame, wheel).Set(True)
        else:
            MC.UsdPhysics.FixedJoint.Get(env.stage, path).GetJointEnabledAttr().Set(False)


def process():
    try:
        if FASTEN:
            from fastening import FastenController, FastenTask
            for side in ("L", "R"):
                FC[side] = FastenController(FastenTask(env.stage, "F"+side), autostart=False, return_to_park=False)
        while not cell.carrier.ready:              # gate -> dock A, clamps closed, lift at the work height
            yield
        proc_event("docked_A", amr_x=amr_x())
        yield from trim_height(list(env.stations(front=True).values()), 0.)
        env.set_car_reference(0.)
        yield from mount(env.stations(front=True))
        hung("front")
        yield from index({"front_mounted"}, "B")
        env.car_dx = MC.process.WHEELBASE          # nominal index, reference still at A: AMR index error
        car_mm, yaw = env.car_offset_mm()
        proc_event("car_at_B", index_error_mm=car_mm, yaw_deg=yaw)
        yield from trim_height(list(env.stations(front=False).values()), MC.process.WHEELBASE)
        env.set_car_reference(MC.process.WHEELBASE)
        carried("carried_to_B", env.stations(front=True).values())
        for side, f in FC.items():                 # B: front nuts in parallel with the rear mounting
            f.request_fasten("F"+side)
        yield from mount(env.stations(front=False))
        hung("rear")
        if args.until_rear:
            proc["result"] = "done (until rear)"
            return
        yield from wait_fasten("fastened")
        if FC:
            transport_holds(True)
            for f in FC.values():                  # reload at the magazines while the AMR moves to C
                f.request_reload()
        yield from index({"front_fastened", "rear_mounted"}, "C")
        carried("carried_to_C", list(env.stations(front=True).values())+list(env.stations(front=False).values()))
        if FC:
            yield from wait_fasten("reloaded")
            transport_holds(False)
            for side, f in FC.items():
                f.request_fasten("R"+side)
            yield from wait_fasten("fastened")
        yield from index({"rear_fastened"}, "exit")
        carried("carried_to_exit", list(env.stations(front=True).values())+list(env.stations(front=False).values()))
        proc["result"] = "done"
    except (StopProcess, MC.StopSide) as exc:
        proc["result"] = f"stopped: {exc}"
        print("ERROR process", exc, flush=True)
    for f in FC.values():
        proc_event(f"fasten_state_{f.task.corner}", **f.result())


seq = process()
seq_done = [False]


TRACE = []


def trace_tick():
    """--trace-car: where the car moves when it shifts during mounting (car on the pads, AMR in the clamps)."""
    if args.trace_car is None or env.t < args.trace_car or env.step_i % int(.05/env.DT):
        return
    api, c = cell.api, cell.carrier
    row = dict(t=round(env.t, 3))
    for name, path in (("car", env.ROOT+"/CN7"), ("deck", c.path), ("lift", c.lift_path)):
        r = api.get_rigidbody_transformation(path)
        R = MC._quat_R(r["rotation"])
        row[name] = [round(float(v)*1000, 3) for v in r["position"]]+[round(float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), 5)]
    for x, clamps in c.stop_clamps.items():
        if abs(x-row["deck"][0]/1000) < .5:
            row["clamps"] = [[round(float(v)*1000, 3) for v in api.get_rigidbody_transformation(path)["position"][:2]]
                             for path, _, _ in clamps]
    row["phase"] = {u.label: u.phase for u in units}
    row["fasten"] = {k: f.state for k, f in FC.items()}
    TRACE.append(row)


def seq_tick():
    if not seq_done[0]:
        try:
            next(seq)
        except StopIteration:
            seq_done[0] = True


try:
    while env.t < args.t_max and not seq_done[0]:
        env.tick([seq_tick, fasten_tick, trace_tick]+[u.tick for u in units])
    if not seq_done[0]:
        proc["result"] = f"timeout at {env.t:.1f} s"
except Exception as exc:
    proc["result"] = f"error: {exc}"
    print("ERROR", exc, flush=True)
    import traceback
    traceback.print_exc()
if TRACE:
    import json
    (env.out/"car_trace.jsonl").write_text("".join(json.dumps(r)+"\n" for r in TRACE))
env.finish(dict(process=proc["result"], fixed=MC.FIXED, perception=MC.PERCEPTION, laser=MC.LASER,
                wheels={k: v for u in units for k, v in u.results.items()}))
print("PROCESS", proc["result"], flush=True)
if args.gui:
    while app.is_running():
        app.update()
cell.close()
app.close()
