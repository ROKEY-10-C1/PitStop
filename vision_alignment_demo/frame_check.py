"""Single-pose check: do the legacy stud estimators see the studs once the wheel is mounted?

Renders one recorded hub pose twice at production resolution, bare hub and hub with its
pre-assembled wheel, holding it still for a short replay, then runs version_benchmark on both.

    python3 vision_alignment_demo/frame_check.py
    python3 vision_alignment_demo/frame_check.py --source ~/cn7-vision-recordings/hub-kbml3gy6/recording.json --frame 40
"""

import argparse
import json
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RECORDINGS = Path.home() / "cn7-vision-recordings"
CONDITIONS = (("bare", "휠 없음", []), ("wheel", "휠 장착", ["--mount-wheel"]))


def static_manifest(source, frame_id, duration_s):
    manifest = json.loads(source.read_text(encoding="utf-8"))
    frame = next(f for f in manifest["frames"] if f["frame_id"] == frame_id and f.get("hub_world"))
    return {key: manifest[key] for key in ("initial_camera_world", "initial_joint_rad")} | {
        "complete": True, "duration_s": duration_s, "source": f"{source}#{frame_id}",
        "hub_trajectory": [{"sim_time_s": 0., "hub_world": frame["hub_world"]}],
    }


def last_line(pattern, text):
    found = re.findall(pattern + r" (\S+)", text)
    if not found:
        raise RuntimeError(f"{pattern} not found")
    return Path(found[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", type=Path, help="recording.json to take the hub pose from")
    parser.add_argument("--frame", type=int, default=0)
    parser.add_argument("--duration", type=int, default=1, help="static replay length in seconds (5 Hz frames)")
    parser.add_argument("--resolution", nargs=2, type=int, default=(960, 720), metavar=("WIDTH", "HEIGHT"))
    parser.add_argument("--output", type=Path, default=RECORDINGS / "frame-check")
    parser.add_argument("--isaac-python", type=Path, default=Path.home() / "isaacsim" / "python.sh")
    args = parser.parse_args()

    source = args.source or next((p for p in sorted(RECORDINGS.glob("hub-*/recording.json"))
                                  if json.loads(p.read_text())["complete"]), None)
    if source is None:
        parser.error(f"No completed hub recording under {RECORDINGS}")
    output = args.output.expanduser() / datetime.now().strftime("%Y%m%d-%H%M%S")
    output.mkdir(parents=True)
    static = output / "static.json"
    static.write_text(json.dumps(static_manifest(source.expanduser().resolve(), args.frame, args.duration), indent=2))
    print(f"pose: {source} frame {args.frame}", flush=True)

    summaries = {}
    for key, label, flags in CONDITIONS:
        log = output / f"{key}-isaac.log"
        print(f"[{label}] rendering in Isaac Sim, log {log}", flush=True)
        with open(log, "w") as handle:
            done = subprocess.run([str(args.isaac_python), "-B", str(ROOT / "vision_alignment_demo/main.py"),
                                   "--resolution", *map(str, args.resolution), "--output", str(output / key),
                                   "--replay", str(static), *flags], cwd=ROOT, stdout=handle, stderr=subprocess.STDOUT)
        if done.returncode:
            sys.exit(f"Isaac Sim replay failed ({done.returncode}); see {log}")
        manifest = last_line("VISION_RECORDING", log.read_text(errors="replace"))
        rows = json.loads(manifest.read_text())["frames"]
        first = next(row for row in rows if row.get("data"))
        rgb = np.load(manifest.parent / first["data"])["rgb"][..., :3]
        import cv2
        cv2.imwrite(str(output / f"{key}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))

        bench = subprocess.run([sys.executable, "-B", str(ROOT / "vision_alignment_demo/version_benchmark.py"),
                                "--recordings", str(manifest), "--output", str(output / key)],
                               cwd=ROOT, capture_output=True, text=True, check=True)
        result = last_line("VISION_BENCHMARK", bench.stdout)
        summaries[key] = json.loads((result / "summary.json").read_text())

    lines = [f"# 한 자세 확인 ({datetime.now():%Y-%m-%d %H:%M})", "",
             f"자세: `{source}` 프레임 {args.frame}, {args.resolution[0]}×{args.resolution[1]}, "
             f"정지 {args.duration}초 재렌더. 화면: `bare.png`, `wheel.png`.", "",
             "| 버전 | 설명 | " + " | ".join(f"{label} 출력·성공 | {label} 스터드 오차 mm" for _, label, _ in CONDITIONS) + " |",
             "|---|---|" + "---:|---:|" * len(CONDITIONS)]
    for version, data in summaries["bare"].items():
        cells = []
        for key, _, _ in CONDITIONS:
            s = summaries[key][version]["all"]
            stud = s["stud_mm"]["median"] if s["stud_mm"] else None
            cells += [f"{100 * s['output_rate']:.0f}% · {100 * s['success_rate']:.0f}% ({s['frames']}프레임)",
                      "-" if stud is None else f"{stud:.2f}"]
        lines.append(f"| {version} | {data['label']} | " + " | ".join(cells) + " |")
    report = "\n".join(lines) + "\n"
    (output / "report.md").write_text(report, encoding="utf-8")
    print(report)
    print(f"FRAME_CHECK {output}")


if __name__ == "__main__":
    main()
