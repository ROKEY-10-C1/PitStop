"""Deterministic JIS schedule in metres, seconds and radians."""
from dataclasses import dataclass
from math import hypot

from .fitment import WHEELBASE
from .layout import LAYOUT
from .physical_data import AMR_LIFT_SPEED, AMR_SPEED_Y

FPS = 24
HUB_Z = 0.94
# Five-spindle nutrunner: one pick of all five nuts, one simultaneous run-down per wheel.
NUT_PICKUP = .90
NUT_ENGAGE = 2.45
NUT_DRIVE = .75
NUT_FINAL = .60                    # synchronized final-torque step after run-down
NUT_CYCLE = NUT_ENGAGE+NUT_DRIVE+NUT_FINAL+.70
AXLE = WHEELBASE/2
STATIONS = {"FL": (AXLE, 1), "FR": (AXLE, -1),
            "RL": (-AXLE, 1), "RR": (-AXLE, -1)}
LINE_Y = 3.80
# Tyres come out of one 1F outlet on the cell centre line (y 0, above the car aisle), run -x onto the
# middle of the 1F bridge at supply_x and are diverted to the left or right lane (2026-11-30).
# Outlet camera inspection (2026-12-01): the tyre appears 0.6 m further upstream so it enters the camera view
# from the top, is seen by the through-beam sensor under the camera centre, and the camera streams only while
# the tyre is within INSPECT_HALF of the sensor (services/vision/tire_judge).
TIRE_OUTLET_X = LAYOUT.supply_x+1.55       # tyre appears here on the open outlet belt (sim-to-real reference)
TIRE_OUTLET_MOUTH_X = LAYOUT.supply_x+.85  # through-beam sensor line under the outlet camera centre
TIRE_CAMERA_X = TIRE_OUTLET_MOUTH_X        # /World/TireOutletCam looks straight down here
INSPECT_HALF = .20                         # camera streams while the tyre centre is within +-0.20 m of the sensor
RAIL_Y = 1.57
REJECT_X = 4.25
REJECT_GATE_HALF = .365
REJECT_CRATE_Y = LINE_Y+1.05
BELT_Z = .50
SPEED = .30
# Launch earlier by the extra outlet length so tyres reach the old outlet point (supply_x+0.95), the bridge and
# the B1 stop at the same times as before: the cycle is unchanged.
OUTLET_LEAD = (TIRE_OUTLET_X-(LAYOUT.supply_x+.95))/SPEED
# Aisle 0.5 m west of the old -7.0 so a car carried at yaw 0 clears the cell corner signal posts
# (x -4.61) by 0.46 m and the AMR guard (x -4.52) by 0.63 m (2026-11-27).
AMR_GATE_X = -7.5
# AMR legs timed to KUKA KMP 1500 limits (crab 0.56 m/s, straight 1.0 m/s) with ~10 % margin,
# plus the 0.05 m/s lift: buffer -> gate (crab), gate -> dock (straight), lift 0.12 m.
AMR_AT_GATE = 20.                 # lateral transfer from the outer buffer
AMR_GATE_LIFT = -.12
# Rail cell (2026-11-29): the AMR docks once at B and the robots travel on rails.
CELL_DOCK_X, EXIT_X = LAYOUT.stops
CELL_STOPS = (CELL_DOCK_X, EXIT_X)  # AMR: dock B -> forward exit
AMR_DOCKED = max(8., (CELL_DOCK_X-AMR_GATE_X)/.88)   # order start (at the gate) -> docked at B
AMR_LIFTED = AMR_DOCKED+3.
AMR_OUT_GATE = max(6., (EXIT_X-CELL_DOCK_X)/.8)   # B -> forward exit
# Forward exit -> east return aisle (straight), then crab -y to the outbound lane head as on the
# west aisle (AMR_AT_GATE). The car no longer backs through the cell to the gate.
RETURN_X = LAYOUT.return_x
AMR_TO_RETURN = max(6., (RETURN_X-EXIT_X)/.8)
AMR_OUT_BUFFER = AMR_AT_GATE
# Hubs of the car docked at B. MOUNT_HUB_X (rear) is the hub the mount robot at P0 works on; from P+ it
# works on the front hub at the same offset, so every mount plan is one plan in the carriage frame.
MOUNT_HUB_X = CELL_DOCK_X-AXLE
FASTEN_HUB_X = CELL_DOCK_X+AXLE
MOUNT_BASE_X = MOUNT_HUB_X-1.24          # mount carriage P0 (rear wheels)
FASTEN_BASE_X = MOUNT_HUB_X+WHEELBASE/2  # fasten carriage R (rear wheels, reload), reaching -x to the hub
# Rail carriages (AGENTS.md): mount P+ = P0 + wheelbase, fasten F = R + wheelbase. Bases stay >= 2.5 m apart.
MOUNT_CARRIAGE_X = {"P+": MOUNT_BASE_X+WHEELBASE, "P0": MOUNT_BASE_X}
FASTEN_CARRIAGE_X = {"F": FASTEN_BASE_X+WHEELBASE, "R": FASTEN_BASE_X}
RAIL_SPEED = 1.0                         # m/s (cell rail_config speed / carry_speed)
RAIL_TRAVEL = max(1., 1.875*WHEELBASE/RAIL_SPEED)   # s per wheelbase move (quintic, as plant.rail_move)
# Nut presenter of the fasten robot at R: 0.90 m +x of its base, outside the rail (cell MAGAZINE_OUT_Y).
MAGAZINE_X = FASTEN_BASE_X+.90
MAGAZINE_OUT_Y = .75
# Tyre stop on the feed belt, behind the mount arm: the arm turns round to it. 0.64 m from the hub
# line toward the base side keeps >= 20 deg joint margin (mirror of the x 1.86-2.16 scan, 2026-11-27).
PICK_X = MOUNT_HUB_X-.64
# Keyframe replay: both tyres are picked with the mount carriage at P+, at the same offset to its base.
CARRIAGE_PICK_X = PICK_X+WHEELBASE
FEED_START_X = PICK_X-.32          # belt end just behind the stopped tyre (radius 0.316)
# Mount arm timing relative to the seat time (cell_motion.mount_keys): jaws close on the flat wheel,
# arm parked again after hanging it.
GRIP_AT = -5.3
MOUNT_CLEAR = 4.2
CARRY_HOLD = RAIL_TRAVEL+.4        # rear tyre held still while the mount carriage goes P+ -> P0
RELOAD_S = 6.                      # fasten arm: park -> magazine -> park (cell_motion.reload_keys)
RELOAD_NUTS_AT = 3.                # sockets on the nuts, this long after the reload starts
# The rear wheel waits upstream of the stop (0.27 m tread gap, room for the jaws) until the front wheel is lifted.
QUEUE_GAP = .90
ROBOT_BASE_Y = 2.50
# Keep 1.55 m clear beside the control button (0.21 m) and buffer posts (0.03 m).
CELL_Y = 5.25
AMR_BAY_Y = CELL_Y + .21 + 1.55 + .03 + 2.65
# Vehicle buffers: three slots per side, cars parked across the bay (yaw -90 inbound, +90 outbound).
# The cars rest on four stands at the body ends so the AMR+hanger (rails +/-1.80 m) can crab in under
# the car from the AMR lane; slots are served in order. Inbound 1->2->3 from the west aisle;
# outbound cars arrive from the east return aisle and fill the far slot first, 1->2->3.
BUFFER_SLOT_X = (-3.12, 0., 3.12)
BUFFER_STAND_X = 2.05             # car-frame stand position along the body, clear of the hanger rails
BUFFER_STAND_Y = .68
# AMR charging bays west of the outbound buffer, beside the end of the west aisle (AMR_GATE_X, -AMR_BAY_Y)
# where the empty AMR comes out from under the outbound slots (2026-11-28, user picked this spot on the plan).
# Three bays stacked along y, 2.2 m apart; the AMR stands along x, heading -x, its centre 3.1 m west of the aisle
# (bay east edge 1.6 m from the aisle). Bays 0.5 m clear all round the AMR (user: 여유만 넓혀줘); the stack sits
# 0.2 m north of the slot line so the zone stays on the floor (south edge -FLOOR_Y).
CHARGE_BAY_X = AMR_GATE_X-3.10
CHARGE_BAY_YS = (-AMR_BAY_Y-2.00, -AMR_BAY_Y+.20, -AMR_BAY_Y+2.40)
# AGV 3대(2026-12-05): 돌아오는 AGV는 이 x까지 옆으로 비킨 뒤 돌고 충전 칸 줄을 맞춘다. 옆 칸에 선 AGV의 행거 끝
# (CHARGE_BAY_X+1.80)에서 제자리 회전 반경(행거 포함 hypot(1.80, .44) = 1.85)과 0.3 m 여유만큼 동쪽
CHARGE_LANE_X = CHARGE_BAY_X+1.80+1.85+.30
CHARGE_BAY_SIZE = (1.80, 3.00)    # floor marking across (y) and along the AMR (x), around the 0.80 x 2.00 m AMR
# Car height as the hanger/lift offset (0 = docked). Entry pads clear the parked body by 5 cm and the
# carried body clears the stands by 5 cm when passing an empty slot.
# Entry -0.16 (was -0.12): the live buffer probe found the hanger's side locating block 2 mm into the
# parked car's sill at -0.12 and its pads 5 mm under the wheel-arch edges at -0.14. At -0.16 with the
# locating blocks retracted (60 mm) the pads pass 2.5 cm under the arch edges.
AMR_LIFT_ENTRY = -.16
BUFFER_CAR_Z = -.09
AMR_LIFT_CARRY = -.04
BUFFER_CRAB_SPEED = .9 * AMR_SPEED_Y
BUFFER_TURN_TIME = 6.              # 90 degrees at 15 degrees/s
MOUNT_PARK = 3.15
FASTEN_PARK = -3.15


@dataclass(frozen=True)
class Wheel:
    width: float
    aspect: float
    inches: int
    rim_inches: float

    @property
    def inner(self):
        return self.inches * 0.0254 / 2

    @property
    def radius(self):
        return self.inner + self.width * self.aspect

    @property
    def rim_width(self):
        return self.rim_inches*.0254

    @property
    def name(self):
        return f"{round(self.width * 1000)}/{round(self.aspect * 100)} R{self.inches}"


CN7_R16 = Wheel(.205, .55, 16, 6.5)
WHEELS = (CN7_R16, Wheel(.225, .45, 17, 7.), Wheel(.195, .65, 15, 6.))


def inbound_pickup(slot_x, start=0.):
    """Carrier keys (seconds, X, Y, yaw, lift) from the inbound aisle to the gate."""
    lane = (AMR_GATE_X, AMR_BAY_Y)
    slot = (slot_x, AMR_BAY_Y)
    crab = (slot_x-AMR_GATE_X)/BUFFER_CRAB_SPEED
    arrived = start+crab
    contact = arrived+(BUFFER_CAR_Z-AMR_LIFT_ENTRY)/AMR_LIFT_SPEED
    lifted = contact+(AMR_LIFT_CARRY-BUFFER_CAR_Z)/AMR_LIFT_SPEED
    returned = lifted+crab
    turned = returned+BUFFER_TURN_TIME
    at_gate = turned+AMR_AT_GATE
    return ((start,*lane,-90.,AMR_LIFT_ENTRY), (arrived,*slot,-90.,AMR_LIFT_ENTRY),
            (contact,*slot,-90.,BUFFER_CAR_Z), (lifted,*slot,-90.,AMR_LIFT_CARRY),
            (returned,*lane,-90.,AMR_LIFT_CARRY), (turned,*lane,0.,AMR_LIFT_CARRY),
            (at_gate,AMR_GATE_X,0.,0.,AMR_LIFT_CARRY),
            (at_gate+(AMR_LIFT_CARRY-AMR_GATE_LIFT)/AMR_LIFT_SPEED,AMR_GATE_X,0.,0.,AMR_GATE_LIFT))


def outbound_dropoff(slot_x, lane_head):
    """Carrier keys from the east aisle to the stands and back out empty."""
    lane = (RETURN_X, -AMR_BAY_Y)
    slot = (slot_x, -AMR_BAY_Y)
    crab = (RETURN_X-slot_x)/BUFFER_CRAB_SPEED
    turned = lane_head+BUFFER_TURN_TIME
    arrived = turned+crab
    parked = arrived+(AMR_LIFT_CARRY-BUFFER_CAR_Z)/AMR_LIFT_SPEED
    lowered = parked+(BUFFER_CAR_Z-AMR_LIFT_ENTRY)/AMR_LIFT_SPEED
    return ((lane_head,*lane,0.,AMR_LIFT_CARRY), (turned,*lane,90.,AMR_LIFT_CARRY),
            (arrived,*slot,90.,AMR_LIFT_CARRY), (parked,*slot,90.,BUFFER_CAR_Z),
            (lowered,*slot,90.,AMR_LIFT_ENTRY), (lowered+crab,*lane,90.,AMR_LIFT_ENTRY))


def belt_height(x):
    portion = (x-LAYOUT.ramp_bottom_x)/(LAYOUT.ramp_top_x-LAYOUT.ramp_bottom_x)
    return BELT_Z + LAYOUT.floor_rise * max(0., min(1., portion))


def route(x, side):
    """Centre 1F outlet -> bridge middle at supply_x -> this side's lane -> ramp -> B1 belt."""
    y = side*LINE_Y
    return ((TIRE_OUTLET_X, 0.), (LAYOUT.supply_x, 0.), (LAYOUT.supply_x, y),
            (LAYOUT.ramp_top_x, y), (LAYOUT.ramp_bottom_x, y), (x, y))


def motion(points, start, speed=SPEED):
    time = start
    yield time, points[0]
    for a, b in zip(points, points[1:]):
        time += hypot(b[0]-a[0], b[1]-a[1], belt_height(b[0])-belt_height(a[0])) / speed
        yield time, b


OUTLET_JUDGE_S = .5   # outlet camera verdict after the tyre leaves the inspect zone (services/vision/tire_judge)


def outlet_reject(launch):
    """A tyre judged defective by the outlet camera: it runs through the inspect zone (sensor +- INSPECT_HALF),
    keeps going for OUTLET_JUDGE_S and is taken off the belt (hidden) at 'hide'. 'launch' is the trunk slot
    (time at the old outlet point); the tyre appears OUTLET_LEAD earlier."""
    leave = TIRE_OUTLET_MOUTH_X-INSPECT_HALF
    path = list(motion(((TIRE_OUTLET_X, 0.), (leave, 0.)), launch-OUTLET_LEAD))
    hide = path[-1][0]+OUTLET_JUDGE_S
    path.append((hide, (leave-SPEED*OUTLET_JUDGE_S, 0.)))
    return dict(path=path, hide=hide)


def schedule(inject, mixed_sizes=False, *, start=0., outlet_rejects=()):
    """Keyframe replay of the rail cell, one dict per car. The car docks once at B. Both tyres are picked with
    the mount carriage at P+ (CARRIAGE_PICK_X); the front wheel is hung from P+, the rear tyre is carried to P0
    (RAIL_TRAVEL, held) and hung there. The fasten carriage tightens the front at F, moves to R, reloads, tightens
    the rear, reloads for the next car and both carriages return home while the car leaves (AGENTS.md).
    outlet_rejects: tyre ids judged defective at the outlet camera ("car1/FL#0"); each is taken off the belt and a
    replacement for the same station leaves the outlet in the next free trunk slot (4.2 s)."""
    mount_home = 0.      # time the mount carriage is back at P+ (previous car)
    head_loaded = 0.     # time the five nuts for the next front wheel are in the head
    for number, wheel in enumerate(WHEELS if mixed_sizes else (CN7_R16,)*len(BUFFER_SLOT_X), 1):
        def delivery(name, launch):
            return list(motion(route(CARRIAGE_PICK_X, STATIONS[name][1]), launch-OUTLET_LEAD))

        deliveries = {name: delivery(name, start+4.2*i) for i,name in enumerate(("FL","FR"))}
        rejected = {}
        for k,name in enumerate(n for n in ("FL","FR") if f"car{number}/{n}#0" in outlet_rejects):
            rejected[name] = outlet_reject(deliveries[name][0][0]+OUTLET_LEAD)
            deliveries[name] = delivery(name, start+4.2*(2+k))
        reject = None
        if inject and number == 1:
            original = deliveries["FL"]
            reject_start = max(original[-1][0], deliveries["FR"][-1][0])+1.
            reject = original + list(motion(((CARRIAGE_PICK_X,LINE_Y),(REJECT_X,LINE_Y),
                                              (REJECT_X,REJECT_CRATE_Y)), reject_start))
            deliveries["FL"] = delivery("FL", reject[-1][0]+1.)
        docked = start+AMR_LIFTED
        # Front wheel from P+: tyre on the stop 7 s ahead, car docked and lifted before the 2.6 s approach,
        # carriage home before the arm leaves its park (8.5 s ahead).
        front_seat = max(max(path[-1][0] for path in deliveries.values())+7., docked+3.1, mount_home+8.5)
        # Rear wheels follow the front ones on the trunk (4.2 s apart), wait at the queue spot and
        # move onto the stop once the front wheel of their side has been lifted (0.7 s after the grip).
        last_launch = max(deliveries[name][0][0] for name in ("FL","FR"))+OUTLET_LEAD
        slots = (last_launch+4.2*j for j in range(1, 5))
        rear_launch = {}
        for name in ("RL","RR"):
            if f"car{number}/{name}#0" in outlet_rejects:
                rejected[name] = outlet_reject(next(slots))
            else:
                rear_launch[name] = next(slots)
        for name in ("RL","RR"):
            rear_launch.setdefault(name, next(slots))      # replacements after the rear tyres on the trunk
        for name in ("RL","RR"):
            side = STATIONS[name][1]
            queued = list(motion(route(CARRIAGE_PICK_X+QUEUE_GAP, side), rear_launch[name]-OUTLET_LEAD))
            release = max(queued[-1][0], front_seat+GRIP_AT+.8)
            deliveries[name] = queued+list(motion(((CARRIAGE_PICK_X+QUEUE_GAP, side*LINE_Y),
                                                   (CARRIAGE_PICK_X, side*LINE_Y)), release))
        rear_ready = max(deliveries[name][-1][0] for name in ("RL","RR"))
        # Rear wheel: picked at P+, held while the carriage goes P+ -> P0 (CARRY_HOLD), hung from P0. The arm
        # leaves its park 8.5 s + hold ahead of the seat, after parking from the front wheel (MOUNT_CLEAR).
        rear_seat = max(rear_ready-GRIP_AT+.5+CARRY_HOLD, front_seat+MOUNT_CLEAR+8.5+CARRY_HOLD)
        mount_move = rear_seat-4.6-CARRY_HOLD+.2       # just after the lift off the belt
        # Front nuts at F once the mount arm is retreating (its jaws 0.45 m out along the axle at +2.2 s).
        front_tight = max(front_seat+MOUNT_CLEAR-1., head_loaded+3.)
        # Fasten carriage F -> R after the front cycle; never before the mount carriage leaves P+ (same rail,
        # same direction and speed: the 2.6 m base gap holds).
        fasten_move = max(front_tight+NUT_CYCLE+2.5, mount_move)
        reload = fasten_move+RAIL_TRAVEL+.2
        rear_tight = max(reload+RELOAD_S+3., rear_seat+MOUNT_CLEAR-1.)
        next_reload = rear_tight+NUT_CYCLE+2.5          # nuts for the next car's front wheel
        departure = max(next_reload+RELOAD_S, rear_seat+MOUNT_CLEAR)+1.
        end = departure+AMR_OUT_GATE          # forward exit reached: the cell is free for the next car
        lane_head = end+AMR_TO_RETURN+AMR_OUT_BUFFER
        yield dict(number=number, wheel=wheel, start=start, deliveries=deliveries, reject=reject,
                   outlet_rejects=rejected,
                   docked=start+AMR_DOCKED, seat={"F": front_seat, "R": rear_seat},
                   tight={"F": front_tight, "R": rear_tight}, nut_pick={"F": head_loaded, "R": reload+RELOAD_NUTS_AT},
                   reloads=(reload, next_reload), mount_move=mount_move, fasten_move=fasten_move,
                   departure=departure, end=end, lane_head=lane_head)
        mount_home = departure+RAIL_TRAVEL
        head_loaded = next_reload+RELOAD_NUTS_AT
        start = end+1.


def cars_finished(charged, cars):
    """한 Play의 공정 끝(2026-12-05 차 여러 대): 충전 칸 도착(charging) 보고 수가 처리할 차 수에 닿았는가.
    차 한 대는 charging 한 번으로 끝난다(같은 AGV가 여러 대를 날라도 차마다 한 번)."""
    return charged >= cars


def sequencer_event(event, charged, cars, started):
    """셀 시퀀서가 할 일(2026-12-05 AGV 여러 대). event: AGV 상태("charging" 등) 또는 "gate_open"(/cell/gate_clear
    false → true). charged: 이 보고까지 센 charging 수, started: 이번 사이클이 B 단계에 들어갔는가(차가 B에 도킹, 미리 이동은 아님).
    "reset": 게이트가 다시 열렸다 = 앞 차가 출차 지점을 지나고 B 설비를 되돌렸다 → 다음 차 사이클.
    (undocked는 B 허가 직후, 후륜 장착 중에 와서 기준이 될 수 없다, spike15)
    "finish": charging 수가 차 수에 닿았다. 그 밖에는 None."""
    if event == "gate_open" and started:
        return "reset"
    if event == "charging" and cars_finished(charged, cars):
        return "finish"
    return None
