"""Save an ALIGN hub trajectory and synchronized raw D455 samples."""

import json
from pathlib import Path
from tempfile import mkdtemp

import numpy as np


class Recording:
    duration_s = 15
    sample_hz = 5

    def __init__(self, output, resolution, intrinsics, camera, joints, duration_s=None, **scene):
        if duration_s is not None:
            self.duration_s = duration_s
        output = Path(output).expanduser().resolve()
        output.mkdir(parents=True, exist_ok=True)
        self.path = Path(mkdtemp(prefix="hub-", dir=output))
        self.frames = []
        self.trajectory = []
        self.saved_count = 0
        self.metadata = {
            "resolution": resolution, "sample_hz": self.sample_hz,
            "duration_s": self.duration_s, "intrinsics": intrinsics.tolist(),
            "camera_axes": "OpenCV: right, down, forward", "depth_unit": "m",
            "initial_camera_world": camera, "initial_joint_rad": joints.tolist(), **scene,
        }

    def save_sample(self, time_s, hub, camera, studs, rgb, depth):
        self.trajectory.append({"sim_time_s": time_s, "hub_world": hub})
        if time_s >= self.duration_s:
            return
        frame_id = min(int(time_s * self.sample_hz + 1e-8), self.duration_s * self.sample_hz - 1)
        if frame_id < len(self.frames):
            return
        self.mark_missing_until(frame_id)
        row = {"frame_id": frame_id, "sim_time_s": time_s, "camera_world": camera,
               "hub_world": hub, "studs_world_m": studs, "data": None}
        if rgb is not None and depth is not None:
            name = f"frame-{frame_id:03d}.npz"
            np.savez(self.path / name, rgb=rgb, depth_m=depth)
            row["data"] = name
            self.saved_count += 1
        else:
            row["missing_reason"] = "invalid_rgbd"
        self.frames.append(row)

    def mark_missing_until(self, end):
        while len(self.frames) < end:
            index = len(self.frames)
            self.frames.append({"frame_id": index, "scheduled_sim_time_s": index / self.sample_hz,
                                "data": None, "missing_reason": "not_sampled"})

    def finish(self, complete):
        if complete:
            self.mark_missing_until(self.duration_s * self.sample_hz)
        manifest = dict(self.metadata, complete=complete, frames=self.frames,
                        hub_trajectory=self.trajectory)
        path = self.path / "recording.json"
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        temporary.replace(path)
        return path
