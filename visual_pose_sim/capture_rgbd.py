"""Run from the Isaac Sim Script Editor with wrist_d455.usda open."""

import asyncio
from pathlib import Path
from tempfile import mkdtemp

import numpy as np
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from PIL import Image
from pxr import UsdGeom

CAMERA_PATH = "/World/LeftFastenRobot/link_6/WristD455Mount/D455/ColorOptics"
RESOLUTION = (1280, 720)
OUTPUT_ROOT = Path("/tmp")


async def capture_rgbd():
    stage = omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath(CAMERA_PATH).IsA(UsdGeom.Camera):
        raise RuntimeError(f"Open wrist_d455.usda and check the camera at {CAMERA_PATH}.")

    if omni.timeline.get_timeline_interface().is_playing():
        raise RuntimeError("Pause the timeline at the desired hub-facing pose before capturing.")

    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    depth_annotator = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    product = rep.create.render_product(CAMERA_PATH, RESOLUTION, force_new=True)
    attached = []
    try:
        for annotator in (rgb_annotator, depth_annotator):
            annotator.attach([product])
            attached.append(annotator)

        await rep.orchestrator.step_async(rt_subframes=4, delta_time=0.0)
        rgb = np.asarray(rgb_annotator.get_data())
        depth = np.asarray(depth_annotator.get_data(), dtype=np.float32)
        width, height = RESOLUTION
        if rgb.shape != (height, width, 4) or depth.shape != (height, width):
            raise RuntimeError(f"Unexpected capture shapes: RGB {rgb.shape}, depth {depth.shape}")
        if not np.any(np.isfinite(depth) & (depth > 0)):
            raise RuntimeError("The capture contains no finite positive depth values.")

        output = Path(mkdtemp(prefix="wrist_d455_rgbd_", dir=OUTPUT_ROOT))
        Image.fromarray(rgb[:, :, :3]).save(output / "rgb.png")
        np.save(output / "depth_m.npy", depth)
        print(f"Saved RGB-D capture to {output}")
    finally:
        for annotator in attached:
            annotator.detach([product])
        product.destroy()


asyncio.ensure_future(capture_rgbd())
