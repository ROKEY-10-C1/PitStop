"""CellEnv: 셀 맵, 차(도킹), 카메라·녹화, 240 Hz PhysX 스텝 (cn7_common/mount/mount_control.py에서 나눔, 2026-11-30)."""
from .control_base import *  # noqa: F401,F403
from .control_base import _late_imports, _quat_R, register  # noqa: F401
from .replay import replay  # noqa: F401


class CellEnv:
    def __init__(self, app, seed=42, gui=False, video=True, out=None, diag=False, diag_awake=False,
                 usd_writeback=False, replay=False, stop_after=None, car_dynamic=None, fasten=False, stage=None, dock_x=None,
                 mount_dx=0.):
        """stage=None: standalone (opens the cell scene, steps PhysX itself, cameras/video). stage given: attach mode
        for the OmniGraph cell (omnigraph/cell_runtime/mount.py) — build the cell into the stage's current edit
        target, the timeline steps PhysX (Cell manual=False), no cameras/Fabric; call bind() once PhysX has the
        bodies and graph_step() every physics step."""
        _late_imports()
        self.attached = stage is not None
        if self.attached:
            app, gui, video, usd_writeback = None, False, False, True
        self.app, self.seed, self.gui, self.diag = app, seed, gui, diag
        self.stop_after = stop_after
        self.DT = 1./physics.HZ
        self.HZ = physics.HZ
        self.ROOT = physics.ROOT
        self.out = Path(out) if out else HERE/"output"/"cell"/time.strftime("%Y%m%d-%H%M%S")
        self.out.mkdir(parents=True, exist_ok=True)
        self.t = 0.
        self.events = []
        self.event_log = open(self.out/"events.jsonl", "w")
        self.listeners = []                # callables(event dict): phase 2 publishes /Mount from here
        self.teach = json.loads(TEACH_FILE.read_text()) if (PERCEPTION == "teach" and TEACH_FILE.exists()) else {}
        self.teach_dirty = False
        print("PERCEPTION", PERCEPTION, "fixed" if FIXED else "random", f"teach points {len(self.teach)}", flush=True)
        self.units = []
        # dock_x: where the car is parked (default dock A). The rail cell parks it once at B: car_dx starts at
        # B - A so the taught points of the car at B (keys ...:dx2.720) apply
        self.dock_x = process.DOCK_X if dock_x is None else float(dock_x)
        self.car_dx = self.dock_x-process.DOCK_X   # car shift from dock A (fake index moves)
        # car body dynamic on the lift pads (AMR deck and lift kinematic = held by the locked dock clamps,
        # assets/README.md 2026-11-28); default kinematic as phase 1
        self.car_dynamic = (os.environ.get("MOUNT_CAR_DYNAMIC", "0") == "1") if car_dynamic is None else car_dynamic

        if not self.attached:
            ctx = omni.usd.get_context()
            ctx.open_stage(str(L.SCENE_DIR/"wheel_cell.usda"))
            for _ in range(30):                            # let the stage and its textures load before building
                app.update()
            stage = ctx.get_stage()
            stage.SetEditTarget(stage.GetSessionLayer())
            if os.environ.get("MOUNT_FLAT_BELT", "0") == "1":
                # 반복 벤치(wheel_mount_sim/bench): 레일 셀과 같은 일체형 평벨트(끝 센서로 전체 정지), 정지점은 이 고정
                # 로봇 앞(레일 셀과 베이스 기준 같은 거리). 기본은 예전 롤러 + V 정지판(2026-11-30)
                L.author_flat_belt(stage, L.MOUNT_BASE_X+L.PICK_DX)
        self.stage = stage
        # diag reads wheel/tire contacts with the hubs and grippers: keep every report then
        self.cell = cell = physics.Cell(stage, seed, True, start="gate", manual=not self.attached,
                                        hub_reports=diag, mount_dx=mount_dx)
        assert L.active(stage), "cell_layout did not switch on: no belt end stop in the scene"
        self._park_car_at_dock()
        self.fasten = fasten
        if fasten:                        # before the first physics step: the fasten arms are articulations
            self._add_fasten_robots()
        if diag:
            for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Live/MountSim")):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.GetName().startswith(("link", "Tool", "Jaw")):
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
        no_sleep = os.environ.get("MOUNT_NO_SLEEP", "0") == "1"
        if no_sleep:                       # mount arms never sleep (articulation root)
            for info in cell.mount_arms.values():
                prim = stage.GetPrimAtPath(info["root"])
                if prim:
                    PhysxSchema.PhysxArticulationAPI.Apply(prim).CreateSleepThresholdAttr(0.)
        for s in cell.stations:
            if diag:
                PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(s.tire)).CreateThresholdAttr(0.)
            if diag_awake or no_sleep:
                for path in (s.wheel, s.tire):
                    PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(path)).CreateSleepThresholdAttr(0.)

        hub_x = process.DOCK_X+cell.stations[0].hub[0]
        self.cams = {} if self.attached else {"overview": self._camera("/World/MountCams/Overview", (-4.6, 0., 4.4), (0.1, 0., .7), 18.),
                     "left": self._camera("/World/MountCams/Left", (-2.9, 5.6, 3.1), (-.15, 2.3, .8), 20.),
                     "hub_left": self._camera("/World/MountCams/HubLeft", (hub_x+.9, 2.05, 1.25), (hub_x, .79, .94), 24.)}
        if replay and not self.attached:   # replay-only views (no extra prims in computing runs)
            px, ly, bz = L.PICK_X, L.LINE_Y, L.BELT_Z
            self.cams.update({
                "pick_left": self._camera("/World/MountCams/PickLeft", (px-1.1, ly+1.3, bz+1.2), (px+.1, ly, bz+.2), 20.),
                "pick_right": self._camera("/World/MountCams/PickRight", (px-1.1, -ly-1.3, bz+1.2), (px+.1, -ly, bz+.2), 20.),
                "hub_right": self._camera("/World/MountCams/HubRight", (hub_x+.9, -2.05, 1.25), (hub_x, -.79, .94), 24.)})
            # close-ups of the hub face, pilot and studs: low and in front of the tire, looking up into the gap
            # between the wheel pad and the hub face (MOUNT_ZOOM="dx,dy,dz,focal" to adjust)
            zx, zy, zz, zf = (float(v) for v in os.environ.get("MOUNT_ZOOM", ".12,.52,.27,30").split(","))
            for st in cell.stations:
                if st.hub[0] <= 0:
                    continue
                hy = st.side*abs(st.hub[1])
                tgt = (hub_x, hy, process.HUB_Z)
                lab = "zoom_left" if st.side > 0 else "zoom_right"
                self.cams[lab] = self._camera(f"/World/MountCams/{lab}", (hub_x+zx, hy+st.side*zy, process.HUB_Z+zz),
                                              tgt, zf)
                from pxr import UsdLux
                lamp = UsdLux.SphereLight.Define(stage, f"/World/MountCams/{lab}_lamp")
                lamp.CreateRadiusAttr(.05)
                lamp.CreateIntensityAttr(float(os.environ.get("MOUNT_ZOOM_LAMP", "60000")))
                UsdGeom.Xformable(lamp).AddTranslateOp().Set(Gf.Vec3d(hub_x+zx+.05, hy+st.side*(zy-.08), process.HUB_Z+zz+.10))
        self.replay_mode = replay
        if gui:
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = self.cams["left"]
        self.writers = {}
        if video:
            import omni.replicator.core as rep
            self.rep = rep
            only = [c for c in os.environ.get("MOUNT_CAMS", "").split(",") if c]
            for k, path in self.cams.items():
                if only and k not in only:
                    continue
                rp = rep.create.render_product(path, (960, 540))
                a = rep.AnnotatorRegistry.get_annotator("rgb")
                a.attach(rp)
                self.writers[k] = (a, [])
        self.proxies = []
        if not usd_writeback and not replay:
            self._use_fabric()
            self._make_proxies()
        self.sim_view = None
        if not self.attached:
            cell.step()                                    # physics objects exist from here on
            self.bind(cell.stage_id.ToLongInt())
        self.xc = UsdGeom.XformCache()
        self._local = {}
        self.rec_paths = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Live/MountSim"))
                          if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        for s in cell.stations:
            self.rec_paths += [s.wheel, s.tire]
        # car, AMR deck/lift, knuckles and hubs (they move in the A->B index; the replay must move them too)
        self.rec_paths += [p for p in [self.ROOT+"/CN7", self.ROOT+"/DockedAMR"]+self._car_movers() if p not in self.rec_paths]
        self.rec_t, self.rec_pose = [], []
        self.step_i = 0
        self.prof = dict(control=0., physics=0., diag=0., render=0.)
        self.wall0 = None

    def bind(self, stage_id):
        """PhysX has the cell's bodies: tensor view for the arms and the car reference pose."""
        self.sim_view = tensors.create_simulation_view("numpy", stage_id)
        self.sim_view.set_subspace_roots("/")
        self.car_offset_mm()                               # reference pose of the car

    def graph_step(self, controls):
        """Attach mode, once per physics step from the OmniGraph runtime (the timeline steps PhysX): contacts of the
        step PhysX just did, then controls (robots write their drives), then the cell's own drives for the next."""
        if self.step_i:
            self.cell.finish_step(self.DT)
        for c in controls:
            c()
        self.cell.prepare_step(self.DT)
        self.t += self.DT
        self.step_i += 1
        if self.step_i % 24 == 0:
            for u in self.units:
                if u.phase not in ("wait_tire", "done", "idle"):
                    u.sample()

    # ---- setup helpers
    def _car_movers(self):
        stage, ROOT = self.stage, self.ROOT
        movers = [ROOT+"/DockLift"]
        for name in ("FL", "FR", "RL", "RR"):
            for prim in Usd.PrimRange(stage.GetPrimAtPath(f"{ROOT}/{name}")):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI) and prim.GetName() not in ("Wheel", "Tire"):
                    movers.append(str(prim.GetPath()))
        loc = stage.GetPrimAtPath(ROOT+"/HangerLocator")
        if loc:
            movers += [str(p.GetPath()) for p in Usd.PrimRange(loc) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        return movers

    def _park_car_at_dock(self):
        """Car kinematic at dock A (car frame at DOCK_X: front hub at MOUNT_HUB_X, hub height HUB_Z), knuckles and
        hubs moved with it, the AMR deck and lift parked under it. The AMR docking is not simulated."""
        stage, ROOT = self.stage, self.ROOT
        xc = UsdGeom.XformCache()
        car = stage.GetPrimAtPath(ROOT+"/CN7")
        before = xc.GetLocalToWorldTransform(car)
        movers = self._car_movers()
        worlds = {p: xc.GetLocalToWorldTransform(stage.GetPrimAtPath(p)) for p in movers}
        UsdGeom.Xformable(car).GetOrderedXformOps()[0].Set(Gf.Vec3d(self.dock_x, 0., 0.))
        xc.Clear()
        moved = before.GetInverse()*xc.GetLocalToWorldTransform(car)
        for path, world in worlds.items():
            prim = stage.GetPrimAtPath(path)
            w = world*moved
            prim.GetAttribute("xformOp:translate").Set(w.ExtractTranslation())
            if prim.GetAttribute("xformOp:orient"):
                prim.GetAttribute("xformOp:orient").Set(Gf.Quatf(w.ExtractRotationQuat()) if
                                                        prim.GetAttribute("xformOp:orient").GetTypeName() == "quatf"
                                                        else Gf.Quatd(w.ExtractRotationQuat()))
        deck = stage.GetPrimAtPath(ROOT+"/DockedAMR")
        t = deck.GetAttribute("xformOp:translate").Get()
        deck.GetAttribute("xformOp:translate").Set(Gf.Vec3d(self.dock_x, t[1], t[2]))
        for path in ((ROOT+"/DockedAMR", ROOT+"/DockLift") if self.car_dynamic else
                     (ROOT+"/CN7", ROOT+"/DockedAMR", ROOT+"/DockLift")):
            UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(path)).GetKinematicEnabledAttr().Set(True)
        self.cell.carrier.step = lambda api, dt: None     # no AMR traction, lift or clamp commands

    def _add_fasten_robots(self):
        """--fasten: the wheel_fasten_sim fastening robots and nut magazines (same cell export, B stop layout)
        referenced at the same /World paths FastenTask expects; the scene's keyframe copies are hidden
        (as cell_mount_run.py --process)."""
        fasten_usd = FASTEN_DIR/"wheel_fasten_compact.usda"   # 소형 5축 헤드(TCP 144 mm)
        nut = Sdf.Layer.FindOrOpen(str(fasten_usd)).customLayerData.get("fastenNutAsset")
        root = self.stage.GetRootLayer()
        if nut:                                    # fastening.py reads the reload nut asset from the root layer
            root.customLayerData = dict(root.customLayerData, fastenNutAsset=nut)
        for label in ("Left", "Right"):
            for name in (f"{label}FastenRobot", f"{label}NutMagazine"):
                self.stage.DefinePrim(f"/World/{name}").GetReferences().AddReference(str(fasten_usd), f"/World/{name}")
                old = self.stage.GetPrimAtPath(f"/World/Factory/{name}")
                if old:
                    UsdGeom.Imageable(old).MakeInvisible()

    def _camera(self, path, eye, target, focal=24.):
        cam = UsdGeom.Camera.Define(self.stage, path)
        cam.CreateFocalLengthAttr(focal)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.05, 100.))
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
        UsdGeom.Xformable(cam).AddTransformOp().Set(m)
        return path

    def _use_fabric(self):
        """After the stage and the cell are built (enabling it before opening the stage crashed in Fabric)."""
        enable_extension("omni.physx.fabric")
        s = carb.settings.get_settings()
        s.set_bool("/physics/updateToUsd", False)
        s.set_bool("/physics/updateVelocitiesToUsd", False)
        s.set_bool("/physics/updateParticlesToUsd", False)
        s.set_bool("/physics/updateResidualsToUsd", False)

    def _make_proxies(self):
        """Render-only copies of the wheels and the gripper bodies, moved to the PhysX pose (Fabric, TS-20)."""
        stage = self.stage
        for s in self.cell.stations:
            vis = stage.GetPrimAtPath(s.wheel+"/Visual")
            if not vis:
                continue
            UsdGeom.Imageable(vis).MakeInvisible()
            proxy = UsdGeom.Xform.Define(stage, f"/World/WheelVisuals/{s.name}")
            proxy.GetPrim().GetReferences().AddInternalReference("/AssetLibrary/Wheel_16")
            ops = (proxy.AddTranslateOp(), proxy.AddOrientOp())
            self.proxies.append((s.wheel, ops))
        layer = stage.GetSessionLayer()
        for unit in ("Left", "Right"):
            # JawB(세 번째 손가락, 2026-11-30)도: 빠져 있어 단독 실행 GUI에서 손가락이 두 개로 보였다(물리는 세 개)
            for part in ("Tool", "JawR", "JawL", "JawB"):
                body = stage.GetPrimAtPath(f"/World/Live/MountSim/{unit}/{part}")
                if not body:
                    continue
                root = f"/World/GripperVisuals/{unit}_{part}"
                proxy = UsdGeom.Xform.Define(stage, root)
                for child in body.GetChildren():
                    if not child.IsA(UsdGeom.Gprim) or not layer.GetPrimAtPath(child.GetPath()):
                        continue
                    dst = Sdf.Path(f"{root}/{child.GetName()}")
                    Sdf.CopySpec(layer, child.GetPath(), layer, dst)
                    copy = stage.GetPrimAtPath(dst)
                    for api in list(copy.GetAppliedSchemas()):
                        if api.startswith(("Physics", "Physx")):
                            copy.RemoveAppliedSchema(api)
                    for prop in list(copy.GetAuthoredProperties()):
                        if prop.GetName().startswith(("physics:", "physx")):
                            copy.RemoveProperty(prop.GetName())
                    UsdGeom.Imageable(child).MakeInvisible()
                ops = (proxy.AddTranslateOp(), proxy.AddOrientOp())
                self.proxies.append((str(body.GetPath()), ops))

    # ---- state
    def pose(self, path):
        """World pose (R, p) from PhysX for bodies and articulation links; for a collider/xform under a body, the
        body pose times the authored local offset; static prims from USD."""
        r = self.cell.api.get_rigidbody_transformation(path)
        if r.get("ret_val"):
            return _quat_R(r["rotation"]), np.array(r["position"], float)
        if path not in self._local:
            prim = self.stage.GetPrimAtPath(path)
            body = prim.GetParent()
            while body and body.GetPath().pathString != "/" and not body.HasAPI(UsdPhysics.RigidBodyAPI):
                body = body.GetParent()
            self.xc.Clear()
            m = self.xc.GetLocalToWorldTransform(prim)
            Rm, pm = np.array(m.ExtractRotationMatrix()).T, np.array(m.ExtractTranslation())
            if body and body.HasAPI(UsdPhysics.RigidBodyAPI):
                mb = self.xc.GetLocalToWorldTransform(body)
                Rb, pb = np.array(mb.ExtractRotationMatrix()).T, np.array(mb.ExtractTranslation())
                self._local[path] = (str(body.GetPath()), Rb.T@Rm, Rb.T@(pm-pb))
            else:
                self._local[path] = (None, Rm, pm)
        body, Rl, pl = self._local[path]
        if body is None:
            return Rl, pl
        Rb, pb = self.pose(body)
        return Rb@Rl, pb+Rb@pl

    def car_offset_mm(self):
        """Car body displacement from where it stood after parking (+ index moves), mm and yaw deg."""
        r = self.cell.api.get_rigidbody_transformation(self.ROOT+"/CN7")
        p = np.array(r["position"], float)
        if not hasattr(self, "_car0"):
            self._car0 = p-np.array([self.car_dx, 0., 0.])   # the car as it stood at dock A
        d = (p-self._car0-np.array([self.car_dx, 0., 0.]))*1000
        R = _quat_R(r["rotation"])
        return [round(float(v), 4) for v in d], round(float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), 5)

    def log_event(self, e):
        self.events.append(e)
        self.event_log.write(json.dumps(e, default=float)+"\n")
        self.event_log.flush()
        print("EVENT", json.dumps(e, default=float), flush=True)
        for fn in self.listeners:
            fn(e)

    def stations(self, front):
        """{side: station} of the front (hub x > 0 in the car frame) or rear wheels."""
        return {s.side: s for s in self.cell.stations if (s.hub[0] > 0) == front}

    # ---- fake index move A -> B (the AMR team owns the real one)
    def car_move(self, dx, T=None):
        """Generator (tick it as a control): move the kinematic car, AMR deck and lift by dx along world x with a
        quintic profile over T s (process.INDEX_TRAVEL, 6 s). Knuckles, hubs and the wheels already on the hubs
        are dynamic and follow through their joints and contacts. Assumption standing in for the AMR transfer.
        Then the AMR aligns the car (car_align): the hub targets are taught in World (AGENTS.md)."""
        T = T or process.INDEX_TRAVEL
        self.car_moving = True
        yield from self._deck_shift(dx, 0., T)
        self.car_dx += dx
        yield from self.car_align()
        self.car_moving = False

    def _deck_shift(self, dx, dy, T):
        paths = ([] if self.car_dynamic else [self.ROOT+"/CN7"])+[self.ROOT+"/DockedAMR", self.ROOT+"/DockLift"]
        view = self.sim_view.create_rigid_body_view(paths)
        x0 = np.array(view.get_transforms(), float)
        idx = np.arange(len(paths), dtype=np.int32)
        n = max(1, int(T/self.DT))
        for i in range(1, n+1):
            s = i/n
            s = 10*s**3-15*s**4+6*s**5
            x = x0.copy()
            x[:, 0] += dx*s
            x[:, 1] += dy*s
            view.set_kinematic_targets(x.astype(np.float32), idx)
            yield

    def car_align(self, tol_mm=CAR_ALIGN_TOL_MM, tries=3):
        """AMR fine positioning after a move: the car body (dynamic on the lift pads) can slip on the pads while the
        deck decelerates (+0.034 mm final5_s1, +0.102 mm on seed 2 with fastening, 2026-11-29) and the fixed cell
        inserts at taught World points, so the RR wheel jammed on the pilot tip at 9 mm. Measure the car body
        (a car datum sensor at the dock) and shift the deck back by the error. No-op below tol_mm."""
        for k in range(tries):
            (ex, ey, _), _ = self.car_offset_mm()
            if np.hypot(ex, ey) <= tol_mm:
                break
            self.log_event(dict(t=round(self.t, 3), side="AMR", event="car_align", attempt=k+1, err_mm=[ex, ey]))
            yield from self._deck_shift(-ex/1000., -ey/1000., CAR_ALIGN_S)
            for _ in range(int(.2/self.DT)):          # settle on the pads
                yield
        (ex, ey, _), yaw = self.car_offset_mm()
        self.log_event(dict(t=round(self.t, 3), side="AMR", event="car_aligned", err_mm=[ex, ey], yaw_deg=yaw))

    # ---- stepping
    def tick(self, controls):
        """One 240 Hz step: controls (callables) -> PhysX -> record/diag/sample/render."""
        if self.wall0 is None:
            self.wall0 = time.perf_counter()
        cell, prof = self.cell, self.prof
        t0_ = time.perf_counter()
        for c in controls:
            c()
        tac = time.perf_counter()
        prof["control"] += tac-t0_
        cell.prepare_step(self.DT)
        ta = time.perf_counter()
        cell.sim.simulate(self.DT, cell.seconds)
        cell.sim.fetch_results()
        tb = time.perf_counter()
        cell.finish_step(self.DT)
        prof["prepare"] = prof.get("prepare", 0.)+ta-tac
        prof["phx"] = prof.get("phx", 0.)+tb-ta
        prof["finish"] = prof.get("finish", 0.)+time.perf_counter()-tb
        self.t += self.DT
        self.step_i += 1
        if self.step_i % REC_EVERY == 0:
            self.record()
        tic = time.perf_counter()
        prof["physics"] += tic-tac
        if self.diag and any(u.phase in ("transfer", "approach", "lift", "insert", "release", "retract")
                             for u in self.units):
            self._diag_contacts()
        if self.step_i % 24 == 0:
            for u in self.units:
                if u.phase not in ("wait_tire", "done", "idle"):
                    u.sample()
        tr = time.perf_counter()
        prof["diag"] += tr-tic
        if (self.writers and self.step_i % FRAME_EVERY == 0) or (self.gui and self.step_i % GUI_EVERY == 0):
            self.render()
        prof["render"] += time.perf_counter()-tr
        if self.gui:
            ahead = self.t-(time.perf_counter()-self.wall0)
            if ahead > 0:
                time.sleep(ahead)
        if self.step_i % (5*self.HZ) == 0:
            wall = time.perf_counter()-self.wall0
            print("SPEED", f"sim {self.t:.1f}s wall {wall:.1f}s x{self.t/wall:.2f}",
                  {k: round(v, 1) for k, v in prof.items()}, flush=True)

    def _diag_contacts(self):
        HZ, units = self.HZ, self.units
        heads, data = self.cell.sim.get_contact_report()[:2]
        for u in units:
            u.now_contacts = {}
        for h in heads:
            if not h.num_contact_data:
                continue
            c0, c1 = (str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.collider0, h.collider1))
            for u in units:
                if u.phase in ("insert", "release", "retract", "observe") and (
                        c0.startswith(u.station.wheel) or c1.startswith(u.station.wheel)
                        or c0.startswith(u.station.tire) or c1.startswith(u.station.tire)
                        or ((c0.startswith(u.prefix) or c1.startswith(u.prefix))       # 그리퍼가 바깥과 닿음
                            and not (c0.startswith(u.prefix) and c1.startswith(u.prefix)))):
                    f = sum(np.linalg.norm(data[i].impulse) for i in range(h.contact_data_offset,
                            h.contact_data_offset+h.num_contact_data))*HZ
                    sep = min(data[i].separation for i in range(h.contact_data_offset,
                              h.contact_data_offset+h.num_contact_data))
                    k = c0.rsplit("/", 1)[-1]+" | "+c1.rsplit("/", 1)[-1]
                    u.now_contacts[k] = (round(f, 1), round(sep*1000, 3))
        for u in units:
            if u.now_contacts and u.phase in ("release", "retract", "observe"):
                u.last_hang = dict(u.now_contacts)
        for h in heads:
            if not h.num_contact_data:
                continue
            a0, a1 = (str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.collider0, h.collider1))
            ours = [u for u in units if any(x.startswith((u.prefix, u.station.wheel, u.station.tire)) for x in (a0, a1))]
            if not ours or all(x.startswith(("/World/Live/MountSim", ours[0].station.wheel, ours[0].station.tire))
                               for x in (a0, a1)):
                continue
            f = sum(np.linalg.norm(data[i].impulse) for i in range(h.contact_data_offset,
                                                                     h.contact_data_offset+h.num_contact_data))*HZ
            if f > 50. and not ("/Tire/" in a0 and "/Tire/" in a1) and "AccumEnd" not in a0+a1 \
                    and not ("/Wheel/" in a0+a1 and "/Hub/" in a0+a1) and ours[0].phase != "insert":
                print("HIT", round(self.t, 3), ours[0].phase, a0, a1, round(f, 1), flush=True)

    def sync_proxies(self):
        for body, (op_t, op_q) in self.proxies:
            r = self.cell.api.get_rigidbody_transformation(body)
            if r.get("ret_val"):
                x, y, z, w = r["rotation"]
                op_t.Set(Gf.Vec3d(*r["position"]))
                op_q.Set(Gf.Quatf(float(w), float(x), float(y), float(z)))

    def render(self):
        self.sync_proxies()
        if self.writers:
            self.rep.orchestrator.step(rt_subframes=1, pause_timeline=False)
        else:
            self.app.update()
        for k, (a, frames) in self.writers.items():
            d = a.get_data()
            if d is not None and getattr(d, "size", 0):
                frames.append(np.asarray(d)[:, :, :3].copy())

    def warmup(self):
        if self.writers:
            for _ in range(3):
                self.render()
            print("FRAMES warmup", {k: len(f) for k, (_, f) in self.writers.items()}, flush=True)

    def record(self):
        row = np.zeros((len(self.rec_paths), 7))
        for i, path in enumerate(self.rec_paths):
            r = self.cell.api.get_rigidbody_transformation(path)
            if r.get("ret_val"):
                row[i, :3] = r["position"]
                row[i, 3:] = r["rotation"]                  # x, y, z, w
            else:
                row[i, 6] = np.nan
        self.rec_t.append(self.t)
        self.rec_pose.append(row)

    # ---- end of run
    def finish(self, extra=None):
        """trace/summary/replay.npz/videos into self.out; returns the summary dict."""
        out = self.out
        L_ = L
        if self.teach_dirty:
            TEACH_FILE.parent.mkdir(parents=True, exist_ok=True)
            TEACH_FILE.write_text(json.dumps(self.teach, indent=1))
            print("TEACH saved", TEACH_FILE, len(self.teach), "points", flush=True)
        queue = {}
        for s in self.cell.stations:
            if s.hub[0] < 0:
                p = np.array(self.cell.api.get_rigidbody_transformation(s.wheel)["position"])
                queue[s.name] = dict(phase=s.phase, along_mm=round(float(p[0]-L_.PICK_X)*1000, 2),
                                     across_mm=round(float(p[1]-s.side*L_.LINE_Y)*1000, 2))
        for u in self.units:
            (out/f"trace_{u.label}.json").write_text(json.dumps(u.trace))
        u0 = self.units[0] if self.units else None
        summary = dict(results={u.label: u.result for u in self.units}, seed=self.seed,
                       fast=u0.prof.fast if u0 else None, speed=u0.prof.speed if u0 else None,
                       sim_time_s=round(self.t, 2), next_tires=queue, events=self.events)
        if extra:
            summary.update(extra)
        (out/"summary.json").write_text(json.dumps(summary, indent=1, default=float))
        if self.rec_t:
            np.savez_compressed(out/"replay.npz", t=np.array(self.rec_t), pose=np.array(self.rec_pose, np.float32),
                                paths=np.array(self.rec_paths))
        self.event_log.close()
        if self.writers:
            from PIL import Image
            for k, (_, frames) in self.writers.items():
                if not frames:
                    continue
                try:
                    import imageio.v2 as imageio
                    imageio.mimwrite(out/f"{k}.mp4", frames, fps=15, quality=7)
                except Exception as exc:
                    print("mp4 skipped:", exc)
                small = [Image.fromarray(fr).resize((400, 225)).quantize(96) for fr in frames[::3]]
                small[0].save(out/f"{k}.gif", save_all=True, append_images=small[1:], duration=200, loop=0,
                              optimize=True)
                Image.fromarray(frames[len(frames)//2]).save(out/f"{k}_mid.png")
                Image.fromarray(frames[-1]).save(out/f"{k}_end.png")
        print("RESULT", json.dumps(summary["results"]), "next", json.dumps(queue), out, flush=True)
        return summary


register(globals())
