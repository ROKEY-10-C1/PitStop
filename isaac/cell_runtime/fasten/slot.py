"""체결 로봇 칸 — isaac/cell_runtime/fasten/fastening.py의 FastenController(설비 plant.CellPlant가 만들고 매 스텝 갱신).

명령 "<corner>:<step>", side left = FL·RL, right = FR·RR:
    tighten   그 바퀴 작업 위치에서(plant.hub_ready): 체결 캐리지 F(전륜)·R(후륜).
    reload    체결 캐리지 R(매거진은 R 체결 로봇 옆 레일 바깥 고정). 차가 움직이는 동안 재장전하지 않는다:
              새 너트(강체·관절)를 만들면 PhysX가 낡은 차체 자세를 읽을 수 있다(mount_control --fasten 시험).
순서는 FL:tighten → FL:reload → RL:tighten.
"""
import carb

from common.contract import FASTEN_STEPS

from .. import interlock

PENDING_S = 120.                   # s: 체결 명령이 바퀴 놓기·체결 캐리지 도착을 기다리는 최대 시간

from ..robots import RobotSlot

SESSION_ROOTS = ("/World/Live", "/World/LeftFastenRobot", "/World/RightFastenRobot",
                 "/World/LeftNutMagazine", "/World/RightNutMagazine",
                 "/World/FastenedJoints", "/World/TransportHolds", "/World/ReloadedNuts")


def reason_code(message):
    """컨트롤러 메시지를 state 토픽용 짧은 사유로 줄인다(':' 없이)."""
    text = (message or "").lower()
    if text.startswith("vision"):
        return "vision"
    for key, code in (("timeout", "timeout"), ("ik", "ik"), ("seating window", "wheel"),
                      ("blocked", "path"), ("no clear", "path"), ("magazine", "magazine"),
                      ("alignment", "align"), ("reload", "reload"), ("retention", "nut")):
        if key in text:
            return code
    return "control"


class FastenRobot(RobotSlot):
    STEPS = FASTEN_STEPS

    def __init__(self, name, side):
        self.side = side                         # "L" | "R"
        self.plant = None
        super().__init__(name)

    def bind(self, plant):
        self.plant = plant
        self.reset()

    def reset(self):
        super().reset()
        self.pending = None                      # 미리 받아 둔 명령도 차 교대 때 버린다(2026-12-05 차 여러 대)

    @property
    def controller(self):
        return self.plant.fasten.get(self.side) if self.plant and self.plant.ready else None

    def start(self, wheel, step):
        self._record_job("job_requested", wheel, step)
        if wheel[-1] != self.side:
            return self.finish("fail:side")
        if step not in self.STEPS:
            return self.finish("fail:unknown_step")
        plant, robot = self.plant, self.controller
        if robot is None:
            return self.finish("fail:not_ready")
        if plant.fault:
            return self.finish("fail:fault")
        if self._mount_failed(wheel, step):
            return self.finish("fail:not_mounted")
        if not plant.hub_ready("fasten", wheel, step):
            # 미리 받아 둔다: 장착 로봇이 그 바퀴를 놓고 체결 캐리지가 그 자리에 가면 바로 시작(update, 최대 PENDING_S)
            self.pending = (wheel, step, 0.)
            plant.fasten_prepare(self.side, wheel, step)
            return None
        return self._request(wheel, step)

    def _mount_failed(self, wheel, step):
        """그 바퀴 장착이 실패로 끝났으면 기다리지 않고 체결을 거절한다(재장전은 바퀴와 무관)."""
        result = self.plant.result(wheel)
        if step == "reload" or not interlock.mount_failed(result):
            return False
        carb.log_error("[CellGraph] %s %s:%s 거절: 장착 결과 %s" % (self.name, wheel, step, result))
        return True

    def _request(self, wheel, step):
        plant, robot = self.plant, self.controller
        try:
            with plant.edit():                       # request_fasten이 새 FastenTask(스핀들 값)를 만든다
                if step == "reload":
                    robot.request_reload()
                else:
                    robot.request_fasten(wheel)
        except (RuntimeError, ValueError) as error:
            carb.log_warn("[CellGraph] %s %s:%s 거절: %s" % (self.name, wheel, step, error))
            return self.finish("fail:" + ("state" if isinstance(error, RuntimeError) else "side"))
        carb.log_warn("[CellGraph] %s %s:%s 시작" % (self.name, wheel, step))
        return None

    def finish(self, result):
        assert self.job is not None
        wheel, step = self.job
        self._record_job("job_result", wheel, step, result=result)
        return super().finish(result)

    def _record_job(self, event, wheel, step, **fields):
        record = getattr(self.plant, "record_fasten", None)
        if record is not None:
            record(event, side=self.side, corner=wheel, step=step, **fields)

    def update(self, dt):
        """컨트롤러 갱신은 설비가 매 스텝 한다. 여기서는 끝났는지만 본다."""
        robot = self.controller
        if robot is None or not self.busy:
            return None
        if getattr(self, "pending", None):
            if self.held:
                return None                              # 외부 일시정지: 기다린 시간도 세지 않고, 캐리지도 옮기지 않는다
            wheel, step, waited = self.pending
            if self._mount_failed(wheel, step):
                self.pending = None
                return self.finish("fail:not_mounted")
            self.plant.fasten_prepare(self.side, wheel, step)
            if not self.plant.hub_ready("fasten", wheel, step):
                if waited + dt > PENDING_S:
                    self.pending = None
                    return self.finish("fail:not_docked")
                self.pending = (wheel, step, waited + dt)
                return None
            self.pending = None
            return self._request(wheel, step)
        if robot.state == "DONE":
            carb.log_warn("[CellGraph] %s %s:%s 완료 %s" % (self.name, *self.job, _summary(robot)))
            return self.finish("done")
        if robot.state == "FAILED":
            carb.log_error("[CellGraph] %s %s:%s 실패: %s" % (self.name, *self.job, robot.message))
            return self.finish("fail:" + reason_code(robot.message))
        return None


def _summary(robot):
    m = robot.metrics
    keys = ("seat_error_mm", "attached_nuts", "loaded_nuts", "magazine_error_mm", "nut_drift_mm")
    return {k: (round(m[k], 3) if isinstance(m[k], float) else m[k]) for k in keys if k in m}
