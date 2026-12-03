"""게인 A/B 결과 비교 (Isaac 없이, 2026-12-02).

    python3 wheel_mount_sim/gain_tune/summarize_ab.py output/ab_base output/ab_zeta1 [...]
각 폴더의 s<시드>/events.jsonl을 읽어 장착 결과·정렬·놓은 뒤 자세·시간·팔 추종 오차를 나란히 쓴다.
'정답'(true_*) 값은 평가용이며 제어에는 쓰지 않는다. 합격선은 wheel_mount_sim/docs/GOALS.md 2절.
"""
import glob
import json
import os
import sys

import numpy as np

PHASES = ("transfer", "align", "insert", "release", "return")


def collect(root):
    a = {k: [] for k in ("radial", "gap", "tilt", "laser_rad", "slip", "mount_s", "cycle_s", "jam")}
    trk = {p: [] for p in PHASES}
    ok = tot = 0
    fails = []
    for f in sorted(glob.glob(os.path.join(root, "s*", "events.jsonl"))):
        ev = [json.loads(l) for l in open(f)]
        for w in sorted({e["wheel"] for e in ev if e.get("wheel")}):
            we = [e for e in ev if e.get("wheel") == w]
            fin = [e for e in we if e["event"] == "final"]
            tot += 1
            if fin and fin[-1]["result"] == "mounted":
                ok += 1
            else:
                fails.append((os.path.basename(os.path.dirname(f)), w,
                              next((e.get("message") for e in we if e["event"] == "failed"), "not_mounted")))
            if fin:
                a["radial"].append(fin[-1]["radial_mm"])
                a["gap"].append(fin[-1]["gap_mm"])
                a["tilt"].append(fin[-1]["tilt_deg"])
            rel = [e for e in we if e["event"].startswith("laser_rel_") and "true_radial_mm" in e]
            if rel:
                a["laser_rad"].append(rel[-1]["true_radial_mm"])
            hub = [e for e in we if e["event"] == "at_hub"]
            if hub:
                a["slip"].append(hub[-1]["transfer_slip_mm"])
            t0 = [e["t"] for e in we if e["event"] == "measured"]
            t1 = [e["t"] for e in we if e["event"] == "inserted"]
            if t0 and t1:
                a["mount_s"].append(t1[-1]-t0[0])
            ce = [e for e in we if e["event"] == "cycle_end"]
            if ce:
                a["cycle_s"].append(ce[-1]["cycle_s"])
            a["jam"].append(sum(1 for e in we if e["event"] == "jam_retry"))
            for e in we:
                if e["event"] == "gain_tracking":
                    for p in PHASES:
                        if p in e["phases"]:
                            trk[p].append(e["phases"][p]["max_mm"])
    return ok, tot, a, trk, fails


def s(v, fmt="%.3f"):
    v = np.asarray(v, float)
    if not len(v):
        return "-"
    return f"{fmt % np.median(v)} / {fmt % v.max()}"


def main():
    roots = sys.argv[1:]
    data = [(os.path.basename(r.rstrip("/")),) + collect(r) for r in roots]
    head = "| 항목 (중앙값 / 최대) | 합격선 | " + " | ".join(d[0] for d in data) + " |"
    L = [head, "|---|---|" + "---|"*len(data)]
    L.append("| 장착 성공 | 20/20 | " + " | ".join(f"{d[1]}/{d[2]}" for d in data) + " |")
    rows = [("radial", "놓은 뒤 반경 어긋남 mm", "< 2.0 (판정)"), ("gap", "놓은 뒤 허브면 간격 mm", "≤ 2.0"),
            ("tilt", "놓은 뒤 기울기 °", "≤ 1.6"), ("laser_rad", "레이저 정렬 뒤 파일럿–보어 반경 mm(정답)", "≤ 0.07"),
            ("slip", "운반 미끄러짐 mm", "≤ 0.5"), ("mount_s", "장착 시간(측정→삽입) s", "기준 이하"),
            ("cycle_s", "사이클 s", "기준 이하"), ("jam", "걸림 재시도 회수", "기준 이하")]
    for k, name, lim in rows:
        L.append(f"| {name} | {lim} | " + " | ".join(s(d[3][k], "%.2f" if k.endswith("_s") else "%.3f")
                                                    for d in data) + " |")
    for p in PHASES:
        L.append(f"| 팔 추종 오차 최대 mm: {p} | (참고) | " + " | ".join(s(d[4][p]) for d in data) + " |")
    print("\n".join(L))
    for d in data:
        for f in d[5]:
            print("FAIL", d[0], *f)


if __name__ == "__main__":
    main()
