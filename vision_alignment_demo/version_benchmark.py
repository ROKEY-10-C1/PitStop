"""Compare every stud-vision version on recorded hub trajectories (offline, no Isaac Sim).

Each estimator version runs in its own interpreter. Legacy sources are read from Git,
so modules with the same name (`config`, `pose_estimator`) never mix. Ground truth is
rebuilt from the recorded hub pose and the asset's stud layout: in hub coordinates the
five stud tips sit on the 114.3 mm PCD at z = HUB_TO_STUD_CENTER, stud 0 on +X.
(`studs_world_m` in the manifests is not used: every stud there equals the pattern center.)

    python3 vision_alignment_demo/version_benchmark.py
    python3 vision_alignment_demo/version_benchmark.py --recordings ~/cn7-vision-recordings/hub-*/recording.json
"""

import argparse
import csv
import json
import subprocess
import sys
import tempfile
from datetime import datetime
from pathlib import Path
from time import perf_counter
from types import ModuleType, SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ROOT = Path.home() / "cn7-vision-recordings"

# (key, label, kind, commit) in chronological order. "legacy" reads visual_pose_sim/ from the commit.
VERSIONS = (
    ("v1", "bece5eb 초기 RGB 타원 + 캡 평면", "legacy", "bece5eb"),
    ("v2", "fefda1f 1차 구현 정리", "legacy", "fefda1f"),
    ("v3", "3c3f334 안정성·정밀도 개선 (= HEAD pose_estimator)", "legacy", "3c3f334"),
    ("v4", "aa9d1e8~HEAD 5프레임 중 3프레임 합의 (v3 위)", "consensus", None),
    ("v5", "02b5e31 데모 estimate_hub (깊이 대체 경로)", "demo", None),
    ("v6", "현재 데모 예측 추적 estimate_hub(predicted)", "tracking-raw", None),
    ("v7", "현재 데모 예측 추적 + TargetFilter 출력", "tracking", None),
)
STATIC_SPEED_M_S = .002
STATIC_RATE_DEG_S = .5
SYNC_SAMPLES = 1  # neighboring hub_trajectory samples (30 Hz) allowed by success_sync


# ---------------------------------------------------------------- worker side
def pose_row(center, rotation):
    return {"center": np.asarray(center, float).tolist(), "rotation": np.asarray(rotation, float).tolist()}


def frames_of(manifest_path):
    manifest = json.loads(Path(manifest_path).read_text())
    for frame in manifest["frames"]:
        if frame.get("data"):
            data = np.load(Path(manifest_path).parent / frame["data"])
            camera = frame["camera_world"]
            optics = SimpleNamespace(xyz=np.array(camera["xyz_m"]),
                                     rotation=Rotation.from_quat(camera["quaternion_xyzw"]).as_matrix())
            yield frame, data["rgb"][..., :3], data["depth_m"].astype(np.float32), optics


def worker(kind, source, recordings, out):
    if kind == "legacy":
        sys.path.insert(0, source)
        import config
        from pose_estimator import estimate

        def run(rgb, depth, k, stamp, tracker, optics):
            return estimate(config.ObservationMode.FASTEN, rgb, depth, k, stamp), None
    else:
        sys.path.insert(0, str(ROOT))
        from vision_alignment_demo.hub_detection import estimate_hub
        from vision_alignment_demo.tracking import world_target

        def run(rgb, depth, k, stamp, tracker, optics):
            if kind == "demo":
                return estimate_hub(rgb, depth, k, stamp, None), None
            # Same order as vision_alignment_demo/main.py: predict, estimate, then filter FULL results.
            result = estimate_hub(rgb, depth, k, stamp, tracker.predicted_optical(optics))
            if result.quality == "FULL":
                return result, tracker.update(world_target(result, optics))
            tracker.missing()
            return result, None

    rows = []
    for manifest in recordings:
        k = np.array(json.loads(Path(manifest).read_text())["intrinsics"])
        tracker = None
        if kind == "tracking":
            from vision_alignment_demo.tracking import TargetFilter
            tracker = TargetFilter()
        for frame, rgb, depth, optics in frames_of(manifest):
            started = perf_counter()
            result, target = run(rgb, depth, k, round(frame["sim_time_s"] * 1e9), tracker, optics)
            elapsed = perf_counter() - started
            # v1/v2 have no quality field: a valid result there always carries five studs.
            quality = getattr(result, "quality", "FULL" if result.valid else "INVALID")
            row = {"recording": manifest, "frame_id": frame["frame_id"], "time_ms": 1000 * elapsed,
                   "quality": quality, "detected": int(result.detected_feature_count),
                   "reason": result.failure_reason}
            if result.valid and quality == "FULL":
                row["optical"] = pose_row(result.position_xyz,
                                          Rotation.from_quat(result.orientation_quaternion).as_matrix())
            if target is not None:
                row["world"] = pose_row(target.center, target.rotation)
            rows.append(row)
    Path(out).write_text(json.dumps(rows))


# ---------------------------------------------------------------- parent side
def ground_truth(hub):
    from wheel_fasten_sim.config import HUB_TO_STUD_CENTER
    rotation = Rotation.from_quat(hub["quaternion_xyzw"]).as_matrix()
    return rotation @ np.array(HUB_TO_STUD_CENTER) + np.array(hub["xyz_m"]), rotation


def motion(manifest, time_s):
    """Stud-center speed (m/s) and angular rate (deg/s) around a frame, from the 30 Hz path."""
    path = manifest["hub_trajectory"]
    times = np.array([row["sim_time_s"] for row in path])
    a = path[int(np.clip(np.searchsorted(times, time_s - .1), 0, len(path) - 1))]
    b = path[int(np.clip(np.searchsorted(times, time_s + .1), 0, len(path) - 1))]
    dt = max(b["sim_time_s"] - a["sim_time_s"], 1e-6)
    (ca, ra), (cb, rb) = ground_truth(a["hub_world"]), ground_truth(b["hub_world"])
    return (float(np.linalg.norm(cb - ca) / dt),
            float(np.degrees(Rotation.from_matrix(rb @ ra.T).magnitude()) / dt))


def errors(center, rotation, truth_center, truth_rotation):
    from wheel_fasten_sim.config import COUNT, PATTERN
    from wheel_fasten_sim.vision_geometry import angular_errors
    estimated = PATTERN @ rotation.T + center
    truth = PATTERN @ truth_rotation.T + truth_center
    stud = min(np.max(np.linalg.norm(estimated - np.roll(truth, shift, axis=0), axis=1)) for shift in range(COUNT))
    axis, phase = angular_errors(rotation, truth_rotation)
    return {"center_mm": 1000 * float(np.linalg.norm(center - truth_center)), "stud_mm": 1000 * float(stud),
            "axis_deg": float(axis), "phase_deg": float(phase)}


def consensus_rows(v3_rows, manifests):
    """Slide the production 5-frame window over the stream; agreeing frames give a target."""
    from wheel_fasten_sim import config
    from wheel_fasten_sim.vision import observation_consensus

    # observation_consensus builds fastening.Pose, which pulls Isaac Sim imports.
    sys.modules.setdefault("fastening", ModuleType("fastening")).Pose = (
        lambda xyz, rotation: SimpleNamespace(xyz=xyz, rotation=rotation))
    rows, history = [], {}
    for row in v3_rows:
        manifest = manifests[row["recording"]]
        frame = next(f for f in manifest["frames"] if f["frame_id"] == row["frame_id"])
        camera = frame["camera_world"]
        rc = Rotation.from_quat(camera["quaternion_xyzw"]).as_matrix()
        window = history.setdefault(row["recording"], [])
        sample = None
        if "optical" in row:
            center = rc @ np.array(row["optical"]["center"]) + np.array(camera["xyz_m"])
            rotation = rc @ np.array(row["optical"]["rotation"])
            sample = (row["frame_id"], config.PATTERN @ rotation.T + center, rotation)
        window.append(sample)
        del window[:-config.MAX_OBSERVATION_FRAMES]
        started = perf_counter()
        target, _ = observation_consensus([s for s in window if s is not None], config.Settings())
        out = {key: row[key] for key in ("recording", "frame_id", "detected")}
        out.update(time_ms=row["time_ms"] + 1000 * (perf_counter() - started),
                   quality="FULL" if target else "HOLD", reason="" if target else "합의 없음")
        if target is not None:
            hub, tips = target
            out["world"] = pose_row(tips.mean(axis=0), hub.rotation)
        rows.append(out)
    return rows


def score(rows, manifests, tolerance):
    scored = []
    for row in rows:
        manifest = manifests[row["recording"]]
        frame = next(f for f in manifest["frames"] if f["frame_id"] == row["frame_id"])
        truth_center, truth_rotation = ground_truth(frame["hub_world"])
        speed, rate = motion(manifest, frame["sim_time_s"])
        segment = next((seg for seg in manifest.get("segments", ())
                        if seg["start_s"] <= frame["sim_time_s"] + 1e-9 < seg["end_s"]), {})
        item = {"segment": segment.get("name", ""), "segment_kind": segment.get("kind", ""),
                "recording": Path(row["recording"]).parent.name, "frame_id": row["frame_id"],
                "sim_time_s": frame["sim_time_s"], "speed_mm_s": 1000 * speed, "rate_deg_s": rate,
                "static": speed <= STATIC_SPEED_M_S and rate <= STATIC_RATE_DEG_S,
                "quality": row["quality"], "detected": row["detected"], "time_ms": row["time_ms"],
                "reason": row.get("reason", ""), "output": False, "success": False}
        pose = None
        if "world" in row:
            pose = np.array(row["world"]["center"]), np.array(row["world"]["rotation"])
        elif "optical" in row:
            camera = frame["camera_world"]
            rc = Rotation.from_quat(camera["quaternion_xyzw"]).as_matrix()
            pose = (rc @ np.array(row["optical"]["center"]) + np.array(camera["xyz_m"]),
                    rc @ np.array(row["optical"]["rotation"]))
        item["success_sync"] = False
        if pose is not None:
            within = lambda e: (e["stud_mm"] <= 1000 * tolerance.entry_error
                                and e["axis_deg"] <= tolerance.axis_error_deg
                                and e["phase_deg"] <= tolerance.pattern_error_deg)
            item.update(errors(*pose, truth_center, truth_rotation), output=True)
            item["success"] = within(item)
            # Sensitivity check: the render may pair with the neighboring 30 Hz hub sample.
            path = manifest["hub_trajectory"]
            index = int(np.argmin([abs(row["sim_time_s"] - frame["sim_time_s"]) for row in path]))
            item["success_sync"] = any(within(errors(*pose, *ground_truth(path[j]["hub_world"])))
                                       for j in range(max(0, index - SYNC_SAMPLES), min(len(path), index + SYNC_SAMPLES + 1)))
        scored.append(item)
    return scored


def summarize(items):
    def stats(key):
        values = np.array([item[key] for item in items if item["output"]])
        if not len(values):
            return None
        return {"median": float(np.median(values)), "p95": float(np.percentile(values, 95)),
                "max": float(values.max()), "mean": float(values.mean())}
    count, outputs = len(items), sum(item["output"] for item in items)
    successes = sum(item["success"] for item in items)
    return {"frames": count, "output_rate": outputs / count if count else 0.,
            "success_rate": successes / count if count else 0.,
            "success_sync_rate": sum(item["success_sync"] for item in items) / count if count else 0.,
            "precision": successes / outputs if outputs else None,
            "center_mm": stats("center_mm"), "stud_mm": stats("stud_mm"),
            "axis_deg": stats("axis_deg"), "phase_deg": stats("phase_deg"),
            "time_ms_median": float(np.median([item["time_ms"] for item in items])) if count else None}


def fmt(value, scale=1., digits=2):
    return "-" if value is None else f"{scale * value:.{digits}f}"


def markdown(summary, tolerance, manifests, labels):
    lines = [f"# 비전 버전 비교 ({datetime.now():%Y-%m-%d %H:%M})", "",
             f"녹화: {', '.join(Path(p).parent.name for p in manifests)}  ",
             f"성공 = 5 스터드 출력이고 최대 스터드 오차 ≤ {1000 * tolerance.entry_error:.1f} mm, "
             f"축 ≤ {tolerance.axis_error_deg}°, 위상 ≤ {tolerance.pattern_error_deg}° (체결 허용 오차).  ",
             f"정지 = 스터드 중심 속도 ≤ {1000 * STATIC_SPEED_M_S:.0f} mm/s, 회전 ≤ {STATIC_RATE_DEG_S}°/s.  ",
             f"성공(±{SYNC_SAMPLES}) = 렌더와 허브 기록의 ±{SYNC_SAMPLES} 샘플(30 Hz) 어긋남을 허용한 민감도 지표.", ""]
    for split in ("all", "static", "moving"):
        lines += [f"## {dict(all='전체', static='정지 프레임', moving='이동 프레임')[split]}", "",
                  "| 버전 | 설명 | 프레임 | 출력률 | 성공률 | 성공(±1) | 출력 중 성공 | 중심 오차 중앙/p95 mm | 스터드 최대 오차 중앙/p95 mm "
                  "| 축 중앙/p95 ° | 위상 중앙/p95 ° | 처리 ms |",
                  "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for key, data in summary.items():
            s = data[split]
            pair = lambda name: "-" if s[name] is None else f"{s[name]['median']:.2f} / {s[name]['p95']:.2f}"
            lines.append(f"| {key} | {labels[key]} | {s['frames']} | {fmt(s['output_rate'], 100, 1)}% "
                         f"| {fmt(s['success_rate'], 100, 1)}% | {fmt(s['success_sync_rate'], 100, 1)}% | {fmt(s['precision'], 100, 1)}% | {pair('center_mm')} "
                         f"| {pair('stud_mm')} | {pair('axis_deg')} | {pair('phase_deg')} | {fmt(s['time_ms_median'], 1, 1)} |")
        lines.append("")
    first = next(iter(summary.values()))
    if first.get("segments"):
        kinds = list(first["kinds"])
        names = list(first["segments"])
        lines += ["## 경로 구간별 성공률", "",
                  "구간 종류(정지·느림·빠름)는 성공률(출력률)과 스터드 최대 오차 p95, 구간은 성공률이다.", "",
                  "| 버전 | " + " | ".join(dict(static="정지", slow="느림", fast="빠름")[k] for k in kinds)
                  + " | " + " | ".join(names) + " |",
                  "|---|" + "---:|" * (len(kinds) + len(names))]
        for key, data in summary.items():
            cells = []
            for kind in kinds:
                s = data["kinds"][kind]
                stud = "-" if s["stud_mm"] is None else f"{s['stud_mm']['p95']:.2f} mm"
                cells.append(f"{fmt(s['success_rate'], 100, 0)}% ({fmt(s['output_rate'], 100, 0)}%) · {stud}")
            cells += [f"{fmt(data['segments'][n]['success_rate'], 100, 0)}%" for n in names]
            lines.append(f"| {key} | " + " | ".join(cells) + " |")
        lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--recordings", nargs="*", type=Path)
    parser.add_argument("--output", type=Path, default=DEFAULT_ROOT / "benchmarks")
    parser.add_argument("--versions", nargs="*", default=[key for key, *_ in VERSIONS])
    parser.add_argument("--worker", nargs=4, metavar=("KIND", "SOURCE", "RECORDINGS_JSON", "OUT"),
                        help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker:
        kind, source, recordings, out = args.worker
        return worker(kind, source, json.loads(recordings), out)

    sys.path.insert(0, str(ROOT))
    from wheel_fasten_sim.config import Settings
    tolerance = Settings()
    recordings = [str(p.expanduser().resolve()) for p in (args.recordings or sorted(DEFAULT_ROOT.glob("hub-*/recording.json")))]
    if not recordings:
        parser.error(f"No recording.json under {DEFAULT_ROOT}")
    manifests = {path: json.loads(Path(path).read_text()) for path in recordings}
    selected = [v for v in VERSIONS if v[0] in args.versions]
    if any(v[2] == "consensus" for v in selected) and "v3" not in args.versions:
        selected.insert(0, next(v for v in VERSIONS if v[0] == "v3"))
    labels = {key: label for key, label, *_ in VERSIONS}

    raw = {}
    with tempfile.TemporaryDirectory() as temporary:
        for key, label, kind, commit in selected:
            if kind == "consensus":
                continue
            source = Path(temporary) / key
            if kind == "legacy":
                source.mkdir()
                for name in ("config.py", "pose_estimator.py"):
                    text = subprocess.run(["git", "-C", str(ROOT), "show", f"{commit}:visual_pose_sim/{name}"],
                                          check=True, capture_output=True, text=True).stdout
                    (source / name).write_text(text)
            worker_kind = {"tracking-raw": "tracking"}.get(kind, kind)
            if worker_kind == "tracking" and "v7" in raw:
                continue
            out = Path(temporary) / f"{key}.json"
            print(f"[{key}] {label}", flush=True)
            subprocess.run([sys.executable, "-B", __file__, "--worker", worker_kind, str(source),
                            json.dumps(recordings), str(out)], check=True, cwd=ROOT)
            rows = json.loads(out.read_text())
            if worker_kind == "tracking":
                # One tracking run gives both the raw estimate (v6) and the filtered target (v7).
                raw["v6"] = [{k: v for k, v in row.items() if k != "world"} for row in rows]
                raw["v7"] = [{**{k: v for k, v in row.items() if k != "optical"},
                              **({} if "world" in row else {"quality": "HOLD"})} for row in rows]
                continue
            raw[key] = rows
        if any(v[2] == "consensus" for v in selected):
            print("[v4] consensus over v3", flush=True)
            raw["v4"] = consensus_rows(raw["v3"], manifests)

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    output = args.output.expanduser() / f"versions-{stamp}"
    output.mkdir(parents=True, exist_ok=True)
    summary, per_frame = {}, []
    for key in [v[0] for v in VERSIONS if v[0] in raw and v[0] in args.versions]:
        items = score(raw[key], manifests, tolerance)
        per_frame += [{"version": key, **item} for item in items]
        names = list(dict.fromkeys(i["segment"] for i in items if i["segment"]))
        summary[key] = {"label": labels[key], "all": summarize(items),
                        "static": summarize([i for i in items if i["static"]]),
                        "moving": summarize([i for i in items if not i["static"]]),
                        "kinds": {kind: summarize([i for i in items if i["segment_kind"] == kind])
                                  for kind in ("static", "slow", "fast")
                                  if any(i["segment_kind"] == kind for i in items)},
                        "segments": {name: summarize([i for i in items if i["segment"] == name]) for name in names}}
    (output / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    fields = list(dict.fromkeys(field for row in per_frame for field in row))
    with open(output / "frames.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fields)
        writer.writeheader()
        writer.writerows(per_frame)
    report = markdown(summary, tolerance, recordings, labels)
    (output / "report.md").write_text(report, encoding="utf-8")
    print(report)
    print(f"VISION_BENCHMARK {output}")


if __name__ == "__main__":
    main()
