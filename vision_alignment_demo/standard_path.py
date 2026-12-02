"""Write the standard hub path for vision comparisons, replayable with main.py --replay.

The path starts from a recorded frontal hub pose and moves the stud pattern around its own
center: lateral shift, tilt, phase rotation, then a fast combined move and return. Every
segment is labeled (static, slow, fast) so version_benchmark.py can score each one.

    python3 vision_alignment_demo/standard_path.py
    isaac_python -B vision_alignment_demo/main.py --resolution 960 720 --mount-wheel \\
      --output ~/cn7-vision-recordings/standard --replay ~/cn7-vision-recordings/standard-path.json
"""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

RECORDINGS = Path.home() / "cn7-vision-recordings"
HUB_TO_STUD_CENTER = np.array((0., 0., .076))  # wheel_fasten_sim.config, kept import-free
SAMPLE_HZ = 60

# State: World shift of the stud center (x, z) in m, tilt about World x and z in deg,
# phase about the hub axis in deg. Segments: (name, kind, seconds, target state).
FRONTAL = (0., 0., 0., 0., 0.)
SEGMENTS = (
    ("정면 정지", "static", 2.0, FRONTAL),
    ("횡이동 10 mm", "slow", 1.0, (.010, 0., 0., 0., 0.)),
    ("이동 후 정지", "static", 2.0, (.010, 0., 0., 0., 0.)),
    ("기울임 3°", "slow", 1.5, (.010, 0., 3., 0., 0.)),
    ("기울임 정지", "static", 2.0, (.010, 0., 3., 0., 0.)),
    ("위상 6°", "slow", 3.0, (.010, 0., 3., 0., 6.)),
    ("위상 정지", "static", 2.0, (.010, 0., 3., 0., 6.)),
    ("빠른 복합 이동", "fast", .3, (-.010, -.010, 0., -3., 36.)),
    ("복합 정지", "static", 2.0, (-.010, -.010, 0., -3., 36.)),
    # Two 1 Hz cycles around the held state: peak 63 mm/s shift, 13°/s tilt, 63°/s phase.
    ("빠른 흔들림", "fast", 2.0, {"wave": (.010, 0., 2., 0., 10.), "hz": 1.}),
    ("빠른 복귀", "fast", .3, FRONTAL),
    ("복귀 정지", "static", 1.9, FRONTAL),
)


def hub_pose(base_rotation, stud_center, state):
    dx, dz, tilt_x, tilt_z, phase = state
    tilt = Rotation.from_euler("xz", (tilt_x, tilt_z), degrees=True).as_matrix()
    rotation = tilt @ base_rotation @ Rotation.from_euler("z", phase, degrees=True).as_matrix()
    center = stud_center + np.array((dx, 0., dz))
    return {"xyz_m": (center - rotation @ HUB_TO_STUD_CENTER).tolist(),
            "quaternion_xyzw": Rotation.from_matrix(rotation).as_quat().tolist()}


def build(source):
    manifest = json.loads(source.read_text(encoding="utf-8"))
    hub = manifest["frames"][0]["hub_world"]
    rotation = Rotation.from_quat(hub["quaternion_xyzw"]).as_matrix()
    stud_center = rotation @ HUB_TO_STUD_CENTER + np.array(hub["xyz_m"])
    trajectory, segments = [], []
    start, state = 0., np.array(FRONTAL)
    for name, kind, seconds, target in SEGMENTS:
        segments.append({"name": name, "kind": kind, "start_s": start, "end_s": start + seconds})
        count = round(seconds * SAMPLE_HZ)
        for i in range(count):
            if isinstance(target, dict):
                value = state + np.array(target["wave"]) * np.sin(2 * np.pi * target["hz"] * i / SAMPLE_HZ)
            else:
                # Constant speed inside a moving segment; the state is held in a static one.
                value = state + (i + 1) / count * (np.array(target) - state)
            trajectory.append({"sim_time_s": start + i / SAMPLE_HZ, "hub_world": hub_pose(rotation, stud_center, value)})
        start += seconds
        if not isinstance(target, dict):
            state = np.array(target)
    return {"initial_camera_world": manifest["initial_camera_world"],
            "initial_joint_rad": manifest["initial_joint_rad"], "complete": True,
            "duration_s": round(start), "source": str(source), "segments": segments,
            "hub_trajectory": trajectory}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", type=Path, help="recording.json whose camera and frontal hub pose are used")
    parser.add_argument("--output", type=Path, default=RECORDINGS / "standard-path.json")
    args = parser.parse_args()
    source = args.source or next((p for p in sorted(RECORDINGS.glob("hub-*/recording.json"))
                                  if json.loads(p.read_text())["complete"]), None)
    if source is None:
        parser.error(f"No completed hub recording under {RECORDINGS}")
    path = build(source.expanduser().resolve())
    args.output.expanduser().write_text(json.dumps(path, indent=1), encoding="utf-8")
    print(f"STANDARD_PATH {args.output.expanduser()} ({path['duration_s']} s, {len(path['segments'])} segments)")


if __name__ == "__main__":
    main()
