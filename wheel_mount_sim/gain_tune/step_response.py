"""장착 로봇 팔 게인 튜닝 시험 1: 관절 스텝 응답 (Isaac Sim Gain Tuner 방식, 2026-12-02).

통합 셀 장면(cell_scene.usda)·장착 제어(cn7_common/mount)·실제 센서(손목 D405, 레이저)를 그대로 쓰고, AMR 이송·체결·
시퀀서는 뺀다(예전 장착 시험 셀 mount_test.py와 같은 방식). 차는 B에 도킹, 장착 로봇은 P+ 전륜 위치.

두 하중 조건에서 관절 joint1..6을 하나씩 시험한다 (240 Hz 기록).
  empty   : 빈 그리퍼, 시작 자세(HOME)
  loaded  : 타이어를 든 채 허브 축 바깥 450 mm 경유점(transfer stage_only, 차 경로 밖)
시험마다
  step    : 목표를 +A°로 한 번에 바꾸고 0.6 s 유지, 되돌리고 0.6 s (Gain Tuner 스텝 응답)
  profile : 같은 A°를 장착 제어 move_joints와 같은 5차 다항식·시간으로 이동 (공정 모양의 추종 오차)

후보 게인은 USD 단위(deg) JSON {"이름": {"kp_deg": [6], "kd_deg": [6]}}. 기준(지금 값)은 항상 먼저 잰다.
make_candidates.py가 1차 실행의 관성으로 후보 파일을 만든다.

    ~/isaacsim/python.sh wheel_mount_sim/gain_tune/step_response.py --gui --out wheel_mount_sim/gain_tune/output/step_base
    ~/isaacsim/python.sh wheel_mount_sim/gain_tune/step_response.py --gui --candidates C.json --out ...
결과: OUT/steps.npz(시계열), OUT/steps.json(관성·게인·지표), OUT/events.jsonl.
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MOUNT = HERE.parent
sys.path.insert(0, str(MOUNT.parent))
sys.path.insert(0, str(MOUNT/"vision"))
sys.path.insert(0, str(HERE))

HOLD = .6           # s, 스텝·이동 뒤 유지
PRE = .3            # s, 시험 전 정지
WHEEL_R = dict(wheel=.20, tire=.29)   # m, 림 질량 반경(16" 림 플랜지 근처)·트레드 링 반경(205/55R16 바깥 지름 632 mm)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--side", choices=["left", "right"], default="left")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--out", default=str(HERE/"output"/"step"))
    ap.add_argument("--amp", type=float, default=5., help="스텝 크기(°), 체결 쪽 시험과 같은 5°")
    ap.add_argument("--candidates", default=None, help="후보 게인 JSON (USD 단위)")
    ap.add_argument("--loads", default="empty,loaded")
    ap.add_argument("--joints", default="1,2,3,4,5,6")
    ap.add_argument("--only", default=None, help="이 후보만 잰다(base 포함 이름 하나). 타이어 든 시험은 후보마다 새로 집는다")
    ap.add_argument("--loaded-kinds", default="profile",
                    help="타이어 든 조건의 시험. 순간 스텝은 J1·J2 토크를 최대(6만 N·m)로 올려 바퀴가 그리퍼에서 빠졌다"
                         "(2026-12-02 step_cand): 기본은 공정 모양 이동만")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "width": 1600 if args.gui else 960,
                         "height": 900 if args.gui else 540, "multi_gpu": False})
    import numpy as np
    from cn7_common.mount import mount_control as MC
    from cn7_common.mount.control_base import EMPTY_SPEED
    from cn7_common.mount import params as P
    import gains as G
    env = MC.CellEnv(app, args.seed, gui=args.gui, video=False, out=str(out))
    from gripper_camera import GripperCamera
    from laser_profiler import LaserProfiler
    env.wrist = {lab: GripperCamera(app, env.stage, lab) for lab in env.cell.mount_arms}
    for cam in env.wrist.values():
        cam.sync = env.sync_proxies
    env.laser = {lab: LaserProfiler(env.stage, lab, np.random.default_rng([args.seed, k, 7]))
                 for k, lab in enumerate(env.cell.mount_arms)}
    prof = MC.Profile(False, transfer_speed=.45)          # 통합 셀(omnigraph/cell_runtime/plant.py)과 같은 속도
    front = env.stations(front=True)
    want = 1 if args.side == "left" else -1
    lab, info = next((l, i) for l, i in env.cell.mount_arms.items() if i["side"] == want)
    u = MC.MountSide(env, lab, info, front[info["side"]], prof)
    u.command()
    env.warmup()

    base = G.read(u)
    usd = G.usd_gains(env.stage, u)
    print("GAINS physx", base, "usd", usd, flush=True)
    cands = {"base": dict(kp_deg=base["kp_deg"], kd_deg=base["kd_deg"])}
    if args.candidates:
        for k, v in json.loads(Path(args.candidates).read_text()).items():
            if k != "base" and not k.startswith("_"):
                cands[k] = dict(kp_deg=v["kp_deg"], kd_deg=v["kd_deg"])
    if args.only:
        cands = {args.only: cands[args.only]}
    joints = [int(j)-1 for j in args.joints.split(",")]
    A = np.radians(args.amp)
    DT = env.DT

    # ---- 기록: 매 스텝 처음(제어 전)에 지난 PhysX 스텝 결과와 그때 걸린 목표를 읽는다
    rec = dict(t=[], q_cmd=[], q=[], qd=[], tau=[], tcp_cmd=[], tcp=[], wheel_G=[], tag=[])
    tag = [None]
    tcp_off = [np.zeros(3)]                                # link6 좌표의 기준점(그리퍼 중심 또는 든 바퀴 중심)

    def fk(q):
        p, R = u.ik.compute_forward_kinematics("link6", np.asarray(q, float))
        return np.asarray(p, float)+np.asarray(R, float)@tcp_off[0]

    def sampler():
        if tag[0] is None:
            return
        q = np.array(u.av.get_dof_positions()[0, :6], float)
        rec["t"].append(env.t)
        rec["q_cmd"].append(u.q[:6].copy())
        rec["q"].append(q)
        rec["qd"].append(np.array(u.av.get_dof_velocities()[0, :6], float))
        rec["tau"].append(np.array(u.av.get_dof_projected_joint_forces()[0, :6], float))
        rec["tcp_cmd"].append(fk(u.q[:6]))
        rec["tcp"].append(fk(q))
        RG, oG = u.grip_frame()                               # 든 바퀴의 그리퍼 안 위치(미끄러짐 확인, 빈 그리퍼는 뜻 없음)
        rec["wheel_G"].append(RG.T@(u.pose(u.station.wheel)[1]-oG))
        rec["tag"].append(tag[0])

    # ---- 관성: 팔(articulation 질량 행렬 대각) + 든 바퀴(림·타이어, 별도 강체라 행렬에 없음: 축까지 거리로 더함)
    def joint_axes():
        from pxr import Gf, UsdPhysics
        paths = {1: "base_link/joint1", 2: "link1/joint2", 3: "link2/joint3", 4: "link3/joint4",
                 5: "link4/joint5", 6: "link5/joint6"}
        axes = []
        for j in range(1, 7):
            jt = UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(f"{u.prefix}/Arm/{paths[j]}"))
            b0 = str(jt.GetBody0Rel().GetTargets()[0])
            Rb, pb = env.pose(b0)
            p0 = np.array(jt.GetLocalPos0Attr().Get(), float)
            q0 = jt.GetLocalRot0Attr().Get()
            Rl = np.array(Gf.Matrix3d(Gf.Rotation(Gf.Quatd(q0))).GetTranspose(), float)  # Gf는 행벡터 규약
            e = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[jt.GetAxisAttr().Get()]
            axes.append((pb+Rb@p0, Rb@Rl@np.array(e, float)))
        return axes

    def inertia(loaded):
        M = np.array(u.av.get_generalized_mass_matrices()[0], float)
        off = M.shape[0]-len(u.dofs)
        arm = np.array([M[off+j, off+j] for j in range(6)])
        add = np.zeros(6)
        if loaded:
            st = u.station
            for path, m, r in ((st.wheel, P.RIM_MASS, WHEEL_R["wheel"]), (st.tire, P.TIRE_MASS, WHEEL_R["tire"])):
                Rw, c = env.pose(path)
                n = Rw[:, 2]                                       # 바퀴 축
                for j, (p, a) in enumerate(joint_axes()):
                    d = np.cross(a, c-p)                           # 축까지 수직 거리 벡터
                    i_cm = m*r*r/2+(m*r*r/2)*float(a@n)**2         # 고리: 지름축 mr²/2, 중심축 mr²
                    add[j] += m*float(d@d)+i_cm
        return dict(arm=arm.tolist(), payload=add.tolist(), total=(arm+add).tolist(),
                    mass_matrix_diag=[float(M[i, i]) for i in range(M.shape[0])])

    def hold(seconds):
        for _ in range(int(round(seconds/DT))):
            u.command()
            yield

    def step_test(j, name):
        tag[0] = f"{name}|step|{j+1}"
        q0 = u.q[:6].copy()
        yield from hold(PRE)
        u.q[j] = q0[j]+A
        yield from hold(HOLD)
        u.q[j] = q0[j]
        yield from hold(HOLD)
        tag[0] = None

    def profile_test(j, name, scale):
        tag[0] = f"{name}|profile|{j+1}"
        q0 = u.q[:6].copy()
        yield from hold(PRE)
        for sign in (1., -1.):
            start = u.q[:6].copy()
            goal = start.copy()
            goal[j] += sign*A
            yield from u.move_joints(goal, scale=scale)    # 장착 제어와 같은 5차 다항식·시간
            yield from hold(HOLD)
        u.q[:6] = q0
        tag[0] = None

    results = dict(seed=args.seed, side=lab, amp_deg=args.amp, dt=DT, usd=usd, physx_base=base,
                   candidates=cands, inertia={}, tcp_offset_link6={}, tests=[])

    def run_load(load, scale):
        Rf, of = u.pose(u.prefix+"/Arm/link6")
        if load == "loaded":
            _, ow = u.pose(u.station.wheel)
            tcp_off[0] = Rf.T@(ow-of)                          # 든 바퀴 중심
        else:
            RG, oG = u.grip_frame()
            tcp_off[0] = Rf.T@(oG-of)                          # 그리퍼 중심
        results["tcp_offset_link6"][load] = tcp_off[0].tolist()
        results["inertia"][load] = inertia(load == "loaded")
        results["inertia"][load]["q_deg"] = np.degrees(u.q[:6]).tolist()
        u.event("gain_inertia", load=load, inertia=[round(v, 2) for v in results["inertia"][load]["total"]])
        for name, g in cands.items():
            G.apply(u, g["kp_deg"], g["kd_deg"])
            u.event("gain_applied", load=load, cand=name, **{k: [float(f"{x:.4g}") for x in v]
                                                             for k, v in G.read(u).items()})
            yield from hold(.5)
            kinds = ("step", "profile") if load == "empty" else tuple(args.loaded_kinds.split(","))
            RG, oG = u.grip_frame()
            w0 = RG.T@(u.pose(u.station.wheel)[1]-oG)
            for j in joints:
                if "step" in kinds:
                    yield from step_test(j, f"{load}|{name}")
                if "profile" in kinds:
                    yield from profile_test(j, f"{load}|{name}", scale)
            RG, oG = u.grip_frame()
            slip = float(np.linalg.norm(RG.T@(u.pose(u.station.wheel)[1]-oG)-w0))*1000
            u.event("gain_slip", load=load, cand=name, slip_mm=round(slip, 3))
        G.apply(u, base["kp_deg"], base["kd_deg"])          # 공정 동작은 기준 게인으로
        yield from hold(.5)

    loads = args.loads.split(",")

    def program():
        if "empty" in loads:
            yield from hold(.5)
            yield from run_load("empty", EMPTY_SPEED)
        if "loaded" in loads:
            yield from u.prepare()
            yield from u.wait_tire()
            yield from u.measure_pick()
            yield from u.pick()
            yield from u.transfer(stage_only=True)
            yield from hold(.5)
            yield from run_load("loaded", prof.transfer)

    u.load(u.guarded(program()))
    try:
        while u.busy():
            env.tick([sampler, u.tick])
    except Exception as exc:
        print("ERROR", exc, flush=True)
        import traceback
        traceback.print_exc()
    arrays = {k: np.array(v) for k, v in rec.items() if k != "tag"}
    np.savez_compressed(out/"steps.npz", tag=np.array(rec["tag"]), **arrays)
    (out/"steps.json").write_text(json.dumps(results, indent=1, default=float))
    print("RESULT", json.dumps(dict(out=str(out), samples=len(rec["t"]), result=u.result)), flush=True)
    env.event_log.close()
    env.cell.close()
    app.close()


if __name__ == "__main__":
    main()
