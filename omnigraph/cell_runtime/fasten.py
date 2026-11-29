"""체결 로봇 칸 — wheel_fasten_sim/fastening.py의 FastenController(설비 plant.CellPlant가 만들고 매 스텝 갱신).

명령 "<corner>:<step>", side left = FL·RL, right = FR·RR:
    tighten   전륜은 B, 후륜은 C에 정차해 있을 때. 후륜은 그 후륜의 이송 유지 관절을 풀고 시작한다.
    reload    C에 정차해 있을 때(AGENTS.md: "2.720 m 추가 전진 → 재장전·후륜 체결"). 이동 중 재장전은
              새 너트(강체·관절)를 만들어 PhysX가 낡은 차체 자세를 읽게 할 수 있다(mount_control --fasten 시험).
순서는 FL:tighten → FL:reload → RL:tighten.
"""
import carb

from .robots import RobotSlot

SESSION_ROOTS = ("/World/Live", "/World/LeftFastenRobot", "/World/RightFastenRobot",
                 "/World/LeftNutMagazine", "/World/RightNutMagazine",
                 "/World/FastenedJoints", "/World/TransportHolds", "/World/ReloadedNuts")


def reason_code(message):
    """컨트롤러 메시지를 state 토픽용 짧은 사유로 줄인다(':' 없이)."""
    text = (message or "").lower()
    for key, code in (("timeout", "timeout"), ("ik", "ik"), ("seating window", "wheel"),
                      ("blocked", "path"), ("no clear", "path"), ("magazine", "magazine"),
                      ("alignment", "align"), ("reload", "reload"), ("retention", "nut")):
        if key in text:
            return code
    return "control"


class FastenRobot(RobotSlot):
    STEPS = ("tighten", "reload")

    def __init__(self, name, side):
        self.side = side                         # "L" | "R"
        self.plant = None
        super().__init__(name)

    def bind(self, plant):
        self.plant = plant
        self.reset()

    @property
    def controller(self):
        return self.plant.fasten.get(self.side) if self.plant and self.plant.ready else None

    def start(self, wheel, step):
        if wheel[-1] != self.side:
            return self.finish("fail:side")
        if step not in self.STEPS:
            return self.finish("fail:unknown_step")
        plant, robot = self.plant, self.controller
        if robot is None:
            return self.finish("fail:not_ready")
        if plant.fault:
            return self.finish("fail:fault")
        need = "C" if (step == "reload" or wheel.startswith("R")) else "B"
        if not (plant.stationary and plant.phase == need):
            return self.finish("fail:not_docked")
        try:
            if step == "reload":
                robot.request_reload()
            else:
                if wheel.startswith("R"):
                    plant.release_hold(wheel)
                robot.request_fasten(wheel)
        except (RuntimeError, ValueError) as error:
            carb.log_warn("[CellGraph] %s %s:%s 거절: %s" % (self.name, wheel, step, error))
            return self.finish("fail:" + ("state" if isinstance(error, RuntimeError) else "side"))
        carb.log_warn("[CellGraph] %s %s:%s 시작" % (self.name, wheel, step))
        return None

    def update(self, dt):
        """컨트롤러 갱신은 설비가 매 스텝 한다. 여기서는 끝났는지만 본다."""
        robot = self.controller
        if robot is None or not self.busy:
            return None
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
