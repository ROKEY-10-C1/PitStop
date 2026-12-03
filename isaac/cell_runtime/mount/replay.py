"""장착 셀 리플레이와 리플레이 영상 (isaac/cell_runtime/mount/mount_control.py에서 나눔, 2026-11-30)."""
from .control_base import *  # noqa: F401,F403
from .control_base import register


def replay(env, run_dir):
    """Play a finished run (its replay.npz) in the window at exactly real time, no physics."""
    app, stage, xc = env.app, env.stage, env.xc
    data = np.load(Path(run_dir)/"replay.npz", allow_pickle=False)
    times, poses, paths = data["t"], data["pose"], [str(x) for x in data["paths"]]
    xc.Clear()
    tracked = set(paths)
    setters = []
    for i, path in enumerate(paths):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        parent = prim.GetParent()
        while parent.GetPath().pathString != "/" and parent.GetPath().pathString not in tracked:
            parent = parent.GetParent()
        moving_parent = paths.index(parent.GetPath().pathString) if parent.GetPath().pathString in tracked else None
        static_parent = xc.GetLocalToWorldTransform(prim.GetParent())
        scale = Gf.Transform(xc.GetLocalTransformation(prim)[0]).GetScale()
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        setters.append((i, moving_parent, static_parent, Gf.Matrix4d().SetScale(scale), xf.AddTransformOp()))

    def world(row):
        x, y, z, w = row[3:]
        return Gf.Matrix4d(Gf.Rotation(Gf.Quatd(float(w), float(x), float(y), float(z))),
                           Gf.Vec3d(*(float(v) for v in row[:3])))

    def show(k):
        with Sdf.ChangeBlock():
            for i, mp, sp, S_, op in setters:
                if np.isnan(poses[k, i, 6]):
                    continue
                parent_w = world(poses[k, mp]) if mp is not None else sp
                op.Set(S_*world(poses[k, i])*parent_w.GetInverse())

    show(0)
    from omni.kit.viewport.utility import get_active_viewport
    cam = env.cams.get(os.environ.get("REPLAY_CAM", "overview"), env.cams["overview"])
    for _ in range(30):
        get_active_viewport().camera_path = cam              # after the stage settled (set earlier it reverted)
        app.update()
    print("REPLAY camera", get_active_viewport().camera_path, flush=True)
    print(f"REPLAY {run_dir}: {times[-1]:.1f} s at real time", flush=True)
    while app.is_running():
        wall0 = time.perf_counter()
        k = -1
        while app.is_running():
            k_now = int(np.searchsorted(times, time.perf_counter()-wall0, side="right"))-1
            if k_now >= len(times)-1:
                show(len(times)-1)
                break
            if k_now != k:
                k = k_now
                show(k)
            app.update()
        if os.environ.get("REPLAY_ONCE"):
            break
        t_end = time.perf_counter()+3.
        while app.is_running() and time.perf_counter() < t_end:
            app.update()


def replay_video(env, run_dir, t0=0., t1=None, fps=15, tag="video"):
    """Render a finished run's replay.npz headless through the env cameras (no physics): <run>/<tag>_<cam>.gif/.mp4
    and a mid-frame PNG. Same poses as the computing run, so it never changes results."""
    from PIL import Image
    stage, xc = env.stage, env.xc
    data = np.load(Path(run_dir)/"replay.npz", allow_pickle=False)
    times, poses, paths = data["t"], data["pose"], [str(x) for x in data["paths"]]
    xc.Clear()
    tracked = set(paths)
    setters = []
    for i, path in enumerate(paths):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        parent = prim.GetParent()
        while parent.GetPath().pathString != "/" and parent.GetPath().pathString not in tracked:
            parent = parent.GetParent()
        mp = paths.index(parent.GetPath().pathString) if parent.GetPath().pathString in tracked else None
        sp = xc.GetLocalToWorldTransform(prim.GetParent())
        scale = Gf.Transform(xc.GetLocalTransformation(prim)[0]).GetScale()
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        setters.append((i, mp, sp, Gf.Matrix4d().SetScale(scale), xf.AddTransformOp()))

    def world(row):
        x, y, z, w = row[3:]
        return Gf.Matrix4d(Gf.Rotation(Gf.Quatd(float(w), float(x), float(y), float(z))),
                           Gf.Vec3d(*(float(v) for v in row[:3])))

    def show(k):
        with Sdf.ChangeBlock():
            for i, mp, sp, S_, op in setters:
                if np.isnan(poses[k, i, 6]):
                    continue
                parent_w = world(poses[k, mp]) if mp is not None else sp
                op.Set(S_*world(poses[k, i])*parent_w.GetInverse())
    t1 = times[-1] if t1 is None else t1
    ks = [int(np.searchsorted(times, t)) for t in np.arange(t0, t1, 1./fps)]
    ks = [min(k, len(times)-1) for k in ks]
    show(ks[0])
    for _ in range(20):
        env.app.update()
    for _ in range(3):
        env.render()
    for _, frames in env.writers.values():
        frames.clear()
    stamps = []
    for k in ks:
        show(k)
        env.render()
        stamps.append(float(times[k]))
    out = Path(run_dir)
    for cam, (_, frames) in env.writers.items():
        if not frames:
            continue
        try:
            import imageio.v2 as imageio
            imageio.mimwrite(out/f"{tag}_{cam}.mp4", frames, fps=fps, quality=7)
        except Exception as exc:
            print("mp4 skipped:", exc)
        small = [Image.fromarray(fr).resize((480, 270)).quantize(128) for fr in frames[::2]]
        small[0].save(out/f"{tag}_{cam}.gif", save_all=True, append_images=small[1:], duration=int(2000/fps),
                      loop=0, optimize=True)
        Image.fromarray(frames[len(frames)//2]).save(out/f"{tag}_{cam}_mid.png")
        print("VIDEO", out/f"{tag}_{cam}.gif", len(frames), "frames", f"{t0:.1f}-{t1:.1f} s", flush=True)


register(globals())
