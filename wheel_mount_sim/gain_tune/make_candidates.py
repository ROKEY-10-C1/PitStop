"""1차 스텝 시험(steps.json)의 관절 관성으로 후보 게인을 만든다 (Isaac 없이, 2026-12-02).

2차 계 PD 드라이브: τ = Kp(q*−q) − Kd·q̇,  ζ = Kd / (2√(Kp·I)).  Kp는 지금 값 그대로 두고 Kd만 원하는 ζ로 맞춘다.
I는 타이어를 든 경유점 자세(loaded)의 값(가장 무거운 조건)을 쓴다: 가벼운 빈 그리퍼에서는 ζ가 √(I_loaded/I_empty)배
커져 더 감쇠된다(오버슈트 쪽으로 가지 않는다).

    python3 wheel_mount_sim/gain_tune/make_candidates.py OUT/steps.json [--zeta 1.0 0.7] > candidates.json
"""
import argparse
import json
import math
from pathlib import Path

D = math.pi/180.


def zeta(kp_deg, kd_deg, inertia):
    return [(c/D)/(2*math.sqrt((k/D)*i)) for k, c, i in zip(kp_deg, kd_deg, inertia)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("steps")
    ap.add_argument("--zeta", type=float, nargs="+", default=[1.0, .7])
    a = ap.parse_args()
    r = json.loads(Path(a.steps).read_text())
    kp, kd = r["physx_base"]["kp_deg"], r["physx_base"]["kd_deg"]
    I_l = r["inertia"]["loaded"]["total"]
    I_e = r["inertia"].get("empty", r["inertia"]["loaded"])["total"]
    out = {"_note": "USD 단위 Kp N·m/deg, Kd N·m·s/deg. 관성 kg·m² (loaded 기준 설계)",
           "_inertia_loaded": I_l, "_inertia_empty": I_e,
           "_base_zeta_loaded": zeta(kp, kd, I_l), "_base_zeta_empty": zeta(kp, kd, I_e)}
    for z in a.zeta:
        kd_new = [2*z*math.sqrt((k/D)*i)*D for k, i in zip(kp, I_l)]
        out[f"zeta{z:g}"] = dict(kp_deg=kp, kd_deg=kd_new, zeta_loaded=zeta(kp, kd_new, I_l),
                                 zeta_empty=zeta(kp, kd_new, I_e))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
