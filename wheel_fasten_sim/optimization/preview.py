"""Open or capture a static overview of the same GridCloner trial fixtures."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(HERE.parent), str(REPO / "wheel_cell"), str(REPO)]


def preview(app, count, config_path, output, gui):
    import carb
    import omni.usd
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

    from bench import build_batch, build_template, layout_position

    template, baseline = build_template()
    config = baseline
    if config_path:
        saved = json.loads(config_path.read_text())
        config = dict(baseline, **saved.get("candidate", saved))
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    roots = build_batch(stage, template, [config] * count, baseline)
    # Readable viewport materials for the record images. The experiment stage is separate.
    def preview_material(name, color, visible_light):
        path = "/World/PreviewMaterials/" + name
        material = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*visible_light))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.65)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return material

    floor = preview_material("Floor", (.34, .39, .43), (.18, .22, .26))
    hardware = preview_material("Hardware", (.42, .46, .52), (.24, .29, .35))
    for root in roots:
        for suffix, material in (("/Floor", floor), ("/RailLeft/Beam_0", hardware),
                                 ("/RailLeft/Beam_1", hardware), ("/LeftNutMagazine/Stand", hardware),
                                 ("/LeftNutMagazine/Cassette", hardware)):
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(root + suffix)).Bind(material)
    centers = [layout_position(stage, path + "/Floor") for path in roots]
    low = [min(point[i] for point in centers) for i in range(2)]
    high = [max(point[i] for point in centers) for i in range(2)]
    center = Gf.Vec3d(*((a+b)/2 for a, b in zip(low, high)), .7)
    width = max(high[0]-low[0]+12., (high[1]-low[1]+8.)*16./9.)
    radius = width * .65

    UsdLux.DomeLight.Define(stage, "/World/PreviewFill").CreateIntensityAttr(650.)
    sun = UsdLux.DistantLight.Define(stage, "/World/PreviewKey")
    sun.CreateIntensityAttr(1600.)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(25., -25., -15.))

    # Size the perspective frustum to fit the entire grid, even the fixtures nearest the camera.
    bounds = [Gf.Vec3d(center_x + dx, center_y + dy, z)
              for center_x, center_y, _ in centers
              for dx in (-8., 6.) for dy in (-4., 4.) for z in (0., 2.6)]
    aspect = 16. / 9.

    def camera(name, eye, up):
        view = Gf.Matrix4d().SetLookAt(eye, center, up)
        corners = [view.Transform(point) for point in bounds]
        half_angle = max(max(abs(x), abs(y)*aspect) / -z for x, y, z in corners)
        cam = UsdGeom.Camera.Define(stage, "/World/" + name)
        cam.AddTransformOp().Set(view.GetInverse())
        cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        cam.CreateHorizontalApertureAttr(30.)
        cam.CreateVerticalApertureAttr(30. / aspect)
        cam.CreateFocalLengthAttr(15. / (1.08 * half_angle))
        cam.CreateClippingRangeAttr(Gf.Vec2f(.1, radius*5.))
        return cam.GetPath()

    cameras = {
        "top": camera("GridTop", center + Gf.Vec3d(0., 0., radius), Gf.Vec3d(0., 1., 0.)),
        "overview": camera("GridOverview", center + Gf.Vec3d(-.65*radius, -.85*radius, radius),
                           Gf.Vec3d(0., 0., 1.)),
    }
    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("No Isaac Sim viewport is available")
    viewport.set_texture_resolution((1920, 1080))
    viewport.camera_path = cameras["overview"]
    settings = carb.settings.get_settings()
    guide_keys = ["/app/viewport/grid/enabled", "/app/viewport/axis/enabled",
                  f"/persistent/app/viewport/{viewport.id}/guide/grid/visible",
                  f"/persistent/app/viewport/{viewport.id}/guide/axis/visible"]
    physics_play = "/app/player/playSimulations"
    saved = {key: settings.get(key) for key in (*guide_keys, physics_play)}
    try:
        # In the RTX real-time viewport, orthographic projection with grid guides
        # produced alternating stripes on otherwise static geometry.
        for key in guide_keys:
            settings.set_bool(key, False)
        # This layout preview has no trial controllers to advance the cloned fixtures.
        settings.set_bool(physics_play, False)
        show_preview(app, viewport, cameras, count, output, gui, capture_viewport_to_file)
    finally:
        for key, value in saved.items():
            if value is None:
                settings.destroy_item(key)
            else:
                settings.set_bool(key, value)


def show_preview(app, viewport, cameras, count, output, gui, capture_viewport_to_file):
    if output:
        output.mkdir(parents=True, exist_ok=True)
        for label, path in cameras.items():
            output_path = output / f"gridcloner_{count}_{label}.png"
            if output_path.exists():
                raise FileExistsError(output_path)
            viewport.camera_path = path
            for _ in range(100):
                app.update()
            capture = capture_viewport_to_file(viewport, str(output_path))
            for _ in range(480):
                app.update()
                if output_path.exists() and output_path.stat().st_size:
                    break
            else:
                raise RuntimeError(f"Viewport capture did not write {output_path}")
            print("CAPTURED", output_path, flush=True)
    if gui:
        viewport.camera_path = cameras["overview"]
        while app.is_running():
            app.update()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--envs", type=int, choices=(2, 4, 8, 16), default=4)
    parser.add_argument("--config", type=Path, help="Show the selected configuration in each cell")
    parser.add_argument("--capture-dir", type=Path)
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()
    if not (args.capture_dir or args.gui):
        parser.error("Specify --gui or --capture-dir")

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "width": 1920, "height": 1080,
                         "multi_gpu": False, "renderer": "RayTracedLighting"})
    try:
        preview(app, args.envs, args.config, args.capture_dir, args.gui)
    except Exception:
        import traceback
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
