"""로봇 칸(slot) — 명령 받기 → 매 물리 스텝 update(dt) → 완료/실패 보고. Isaac 없이 import 가능.

토픽 계약 (cn7_common/contract.py, std_msgs/String):
    cmd    "<wheel>:<step>"                 예: "FL:pick"
    state  "<wheel>:<step>:done"
           "<wheel>:<step>:fail:<reason>"
           "<wheel>:<step>:busy"            바쁠 때 들어온 명령에 대한 답

실제 로봇은 RobotSlot을 상속해 start()/update()에서 FastenController.update(dt)나
MountSide.tick()을 부르면 된다. 지금은 FakeRobot만 있다.
"""

from cn7_common.contract import WHEELS  # noqa: F401  (예전 robots.WHEELS)


def parse_cmd(text):
    """'FL:pick' → ('FL', 'pick'). 형식이 틀리면 None."""
    parts = (text or "").strip().split(":")
    if len(parts) != 2 or parts[0] not in WHEELS or not parts[1]:
        return None
    return parts[0], parts[1]


class RobotSlot:
    """한 번에 명령 하나. request()와 update()는 발행할 state 문자열(없으면 None)을 돌려준다.

    held: 외부 일시정지 중(Runtime이 매 스텝 정한다). 받아 두고 기다리는 명령(pending)은 이때 시작하지 않는다.
    """

    held = False

    def __init__(self, name):
        self.name = name
        self.reset()

    def reset(self):
        self.job = None                      # (wheel, step)

    @property
    def busy(self):
        return self.job is not None

    def request(self, text):
        cmd = parse_cmd(text)
        if cmd is None:
            return "%s:fail:format" % (text or "").strip()
        if self.busy:
            return "%s:%s:busy" % cmd
        self.job = cmd
        return self.start(*cmd)

    def finish(self, result) -> str:
        assert self.job is not None
        wheel, step = self.job
        self.job = None
        return "%s:%s:%s" % (wheel, step, result)

    # 상속해서 채울 부분
    def start(self, wheel, step) -> "str | None":
        return None

    def update(self, dt) -> "str | None":
        return None


class FakeRobot(RobotSlot):
    """단계별 고정 시간 뒤 done. durations = {"default": s, "<step>": s}."""

    def __init__(self, name, durations):
        self.durations = dict(durations)
        super().__init__(name)

    def reset(self):
        super().reset()
        self.left = 0.

    def start(self, wheel, step) -> "str | None":
        self.left = float(self.durations.get(step, self.durations.get("default", 2.)))
        return None

    def update(self, dt) -> "str | None":
        if not self.busy:
            return None
        self.left -= dt
        if self.left > 0.:
            return None
        return self.finish("done")
