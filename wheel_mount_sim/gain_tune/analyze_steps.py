"""스텝 시험 결과(steps.npz·steps.json) → 관절별 지표·합격 판정·그래프 (Isaac 없이, 2026-12-02).

    python3 wheel_mount_sim/gain_tune/analyze_steps.py OUT [OUT2 ...]   # 여러 실행을 합쳐 본다
출력: 첫 OUT에 metrics.json, metrics.md, step_<load>.png, profile_<load>.png

합격 기준(근거는 wheel_mount_sim/docs/troubleshooting/장착로봇팔_트러블슈팅.md TS-24):
  C1 스텝 오버슈트 ≤ 5 %           : ζ ≥ 0.7(이론 4.6 %), 같은 셀 체결 로봇 튜닝 기준과 같게
  C2 스텝 2 % 정착 ≤ 100 ms        : 장착 제어가 이동 뒤 레이저·카메라로 재기 전에 0.10 s 기다린다(side_align wait(.10))
  C3 이동 끝 0.10 s 뒤 TCP 오차 ≤ 0.007 mm : 파일럿–보어 반경 허용 0.07 mm(GOALS.md 2절)의 1/10 (측정 10:1 규칙)
  C4 공정 모양 이동의 최대 관절 토크 ≤ 0.9 × maxForce : 포화되면 명령 궤적을 못 따라간다
     (5° 순간 스텝은 Kp 1e7 N·m/deg에서 5e7 N·m를 요구해 어떤 Kd로도 포화된다: 스텝의 토크는 참고만)
"""
import json
import sys
from pathlib import Path

import numpy as np

OVERSHOOT_MAX = 5.          # %
SETTLE_MAX = .100           # s
RESID_MAX = .007            # mm
RESID_AT = .10              # s after the move ends
TORQUE_FRAC = .9


def load(folder):
    f = Path(folder)
    z = np.load(f/"steps.npz", allow_pickle=False)
    return json.loads((f/"steps.json").read_text()), {k: z[k] for k in z.files}


def step_metrics(t, qc, q, tau, tcp_c, tcp, j, A, dt):
    """첫 번째(위로) 스텝만 본다."""
    k0 = int(np.argmax(np.abs(qc[:, j]-qc[0, j]) > A/2))      # 목표가 바뀐 첫 샘플
    k1 = k0+int(np.argmax(np.abs(qc[k0:, j]-qc[k0, j]) > A/2)) if np.any(np.abs(qc[k0:, j]-qc[k0, j]) > A/2) else len(t)
    base = q[k0-1, j]
    y = (q[k0:k1, j]-base)/A
    ts = t[k0:k1]-t[k0]+dt       # 목표가 걸린 뒤 첫 PhysX 스텝 결과가 k0 샘플
    over = max(float(y.max())-1., 0.)*100
    try:
        rise = float(ts[np.argmax(y >= .9)]-ts[np.argmax(y >= .1)])
    except ValueError:
        rise = float("nan")
    out = np.abs(y-1.) > .02
    settle = float(ts[np.nonzero(out)[0][-1]+1]) if out.any() and np.nonzero(out)[0][-1]+1 < len(ts) else \
        (float("nan") if out.any() else float(ts[0]))
    tail = slice(max(k1-int(.1/dt), k0), k1)
    ss_deg = float(np.degrees(np.mean(q[tail, j]-qc[tail, j])))
    e_tcp = np.linalg.norm(tcp[k0:k1]-tcp_c[k0:k1], axis=1)*1000
    return dict(overshoot_pct=over, rise_ms=rise*1000, settle_ms=settle*1000, ss_err_deg=ss_deg,
                tcp_ss_mm=float(np.mean(np.linalg.norm(tcp[tail]-tcp_c[tail], axis=1))*1000),
                tcp_peak_mm=float(e_tcp.max()), tau_peak=float(np.abs(tau[k0:k1, j]).max()),
                y=y, ts=ts)


def profile_metrics(t, qc, q, tau, tcp_c, tcp, j, dt):
    """첫 번째 이동(위로)의 추종 오차: 이동 중 최대, 이동 끝 0.10 s 뒤, 0.007 mm 안으로 들어오는 시간."""
    moving = np.abs(np.diff(qc[:, j], prepend=qc[0, j])) > 1e-12
    k0 = int(np.argmax(moving))
    k_end = k0+int(np.argmax(~moving[k0:]))                    # 이동이 끝난 첫 샘플
    nxt = k_end+int(np.argmax(moving[k_end:])) if moving[k_end:].any() else len(t)
    e = np.linalg.norm(tcp-tcp_c, axis=1)*1000
    v = np.linalg.norm(np.diff(tcp_c, axis=0, prepend=tcp_c[:1]), axis=1)/dt*1000   # mm/s 명령 TCP 속도
    k_r = min(k_end+int(round(RESID_AT/dt))-1, nxt-1)
    inside = e[k_end:nxt] > RESID_MAX
    settle = float((np.nonzero(inside)[0][-1]+1)*dt) if inside.any() else 0.
    kmax = k0+int(np.argmax(e[k0:k_end]))
    hold = slice(max(k0-int(.1/dt), 0), k0)                    # 이동 전 0.1 s 정지 오차(그대로 남는 어긋남)
    return dict(track_max_mm=float(e[k0:k_end].max()), speed_at_max_mm_s=float(v[kmax]),
                lag_ms=float(e[kmax]/v[kmax]*1000) if v[kmax] > 1. else float("nan"),   # 1 mm/s 미만은 뜻 없음
                hold_mm=float(np.mean(e[hold])), tau_peak=float(np.abs(tau[k0:nxt, j]).max()),
                resid_100ms_mm=float(e[k_r]), settle_to_7um_ms=settle*1000,
                e=e[k0:nxt], te=t[k0:nxt]-t[k0], move_s=float(t[k_end]-t[k0]))


def analyse(runs):
    rows, curves = [], {}
    for meta, z in runs:
        tags = z["tag"]
        A = np.radians(meta["amp_deg"])
        dt = meta["dt"]
        for tg in sorted(set(tags.tolist()), key=lambda s: s):
            load, cand, kind, j = tg.split("|")
            j = int(j)-1
            m = tags == tg
            t, qc, q, tau, tc, tp = (z[k][m] for k in ("t", "q_cmd", "q", "tau", "tcp_cmd", "tcp"))
            gi = meta["candidates"][cand]
            fmax = meta["physx_base"]["max_force"][j]
            if kind == "step":
                r = step_metrics(t, qc, q, tau, tc, tp, j, A, dt)
                curves[(load, cand, "step", j)] = (r.pop("ts"), r.pop("y"))
                r["tau_frac"] = r["tau_peak"]/fmax
            else:
                r = profile_metrics(t, qc, q, tau, tc, tp, j, dt)
                curves[(load, cand, "profile", j)] = (r.pop("te"), r.pop("e"))
                r["tau_frac"] = r["tau_peak"]/fmax
            I = meta["inertia"][load]["total"][j]
            kp, kd = gi["kp_deg"][j]*180/np.pi, gi["kd_deg"][j]*180/np.pi
            rows.append(dict(load=load, cand=cand, kind=kind, joint=j+1, kp_deg=gi["kp_deg"][j],
                             kd_deg=gi["kd_deg"][j], inertia=I, zeta=kd/(2*np.sqrt(kp*I)), **r))
    return rows, curves


def judge(rows):
    out = {}
    for r in rows:
        key = (r["load"], r["cand"])
        o = out.setdefault(key, dict(C1=True, C2=True, C3=True, C4=True, worst={}))
        if r["kind"] == "step":
            o["C1"] &= r["overshoot_pct"] <= OVERSHOOT_MAX
            o["C2"] &= r["settle_ms"] <= SETTLE_MAX*1000
        else:
            o["C3"] &= r["resid_100ms_mm"] <= RESID_MAX
            o["C4"] &= r["tau_frac"] <= TORQUE_FRAC
        for k in ("overshoot_pct", "settle_ms", "resid_100ms_mm", "track_max_mm", "lag_ms", "hold_mm",
                  "tcp_ss_mm"):
            if k in r and np.isfinite(r[k]):
                o["worst"][k] = max(o["worst"].get(k, -np.inf), r[k])
        if r["kind"] == "profile":
            o["worst"]["tau_frac"] = max(o["worst"].get("tau_frac", -np.inf), r["tau_frac"])
    return out


def table(rows, verdict):
    L = ["| 하중 | 후보 | 관절 | ζ | 오버슈트 % | 상승 ms | 2% 정착 ms | 정지 오차 TCP mm | 이동 토크/최대 | 이동 중 최대 TCP mm | 지연 ms | 끝 0.1 s 뒤 TCP mm |",
         "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    by = {}
    for r in rows:
        by.setdefault((r["load"], r["cand"], r["joint"]), {})[r["kind"]] = r
    for (load, cand, j), d in sorted(by.items()):
        s, p = d.get("step", {}), d.get("profile", {})
        f = lambda r, k, fmt: (fmt % r[k]) if k in r and np.isfinite(r[k]) else "-"
        L.append(f"| {load} | {cand} | {j} | {f(s or p, 'zeta', '%.2f')} | {f(s, 'overshoot_pct', '%.2f')} | "
                 f"{f(s, 'rise_ms', '%.1f')} | {f(s, 'settle_ms', '%.1f')} | {f(p, 'hold_mm', '%.4f')} | "
                 f"{f(p, 'tau_frac', '%.3f')} | {f(p, 'track_max_mm', '%.3f')} | {f(p, 'lag_ms', '%.2f')} | "
                 f"{f(p, 'resid_100ms_mm', '%.4f')} |")
    L += ["", "| 하중 | 후보 | C1 오버슈트≤5% | C2 정착≤100ms | C3 끝 0.1s TCP≤0.007mm | C4 이동 토크≤0.9 | 최악 오버슈트 % | 최악 정착 ms | 최악 이동 중 TCP mm | 최악 지연 ms | 최악 정지 오차 TCP mm | 최악 끝 0.1 s TCP mm |",
          "|---|---|---|---|---|---|---:|---:|---:|---:|---:|---:|"]
    ok = lambda b: "✅" if b else "❌"
    for (load, cand), o in sorted(verdict.items()):
        w = o["worst"]
        L.append(f"| {load} | {cand} | {ok(o['C1'])} | {ok(o['C2'])} | {ok(o['C3'])} | {ok(o['C4'])} | "
                 f"{w.get('overshoot_pct', float('nan')):.2f} | {w.get('settle_ms', float('nan')):.1f} | "
                 f"{w.get('track_max_mm', float('nan')):.3f} | {w.get('lag_ms', float('nan')):.2f} | "
                 f"{w.get('hold_mm', float('nan')):.4f} | {w.get('resid_100ms_mm', float('nan')):.4f} |")
    return "\n".join(L)


def plots(curves, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    loads = sorted({k[0] for k in curves})
    cands = list(dict.fromkeys(k[1] for k in curves))
    for load in loads:
        for kind in ("step", "profile"):
            fig, axs = plt.subplots(2, 3, figsize=(13, 7), sharex=True)
            for j in range(6):
                ax = axs.flat[j]
                for c in cands:
                    if (load, c, kind, j) in curves:
                        x, y = curves[(load, c, kind, j)]
                        ax.plot(x*1000, y if kind == "step" else np.maximum(y, 1e-5), label=c)
                if kind == "step":
                    ax.axhspan(.98, 1.02, color="g", alpha=.12)
                    ax.axvline(SETTLE_MAX*1000, color="r", ls=":", lw=1)
                    ax.set_xlim(0, 300)
                    ax.set_ylabel("q / A")
                else:
                    ax.set_yscale("log")
                    ax.axhline(RESID_MAX, color="r", ls=":", lw=1)
                    ax.set_ylabel("TCP error mm")
                ax.set_title(f"joint{j+1}")
                ax.grid(alpha=.3)
            axs.flat[0].legend(fontsize=8)
            for ax in axs[1]:
                ax.set_xlabel("ms")
            fig.suptitle(f"RS080N mount arm, {load}: {'+5 deg step (Gain Tuner)' if kind == 'step' else 'quintic move, TCP tracking error'}")
            fig.tight_layout()
            fig.savefig(out/f"{kind}_{load}.png", dpi=110)
            plt.close(fig)


def main():
    folders = [Path(p) for p in sys.argv[1:]]
    runs = [load(f) for f in folders]
    rows, curves = analyse(runs)
    verdict = judge(rows)
    out = folders[0]
    (out/"metrics.json").write_text(json.dumps(dict(rows=rows, verdict={f"{a}|{b}": v for (a, b), v in verdict.items()}),
                                               indent=1, default=float))
    md = table(rows, verdict)
    (out/"metrics.md").write_text(md+"\n")
    print(md)
    plots(curves, out)


if __name__ == "__main__":
    main()
