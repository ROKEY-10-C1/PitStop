"""Compact five-axis head geometry in metres. +Z points toward the wheel."""

from math import cos, pi, sin, tan, tau

from fitment import LUG_HOLE, NUT_LENGTH, PITCH
from visuals import ROBOT_YELLOW, ZINC, mesh

ROTOR_Z = .119
SOCKET_BASE = .009
SOCKET_SHOULDER = .012
SOCKET_LIP = .025
SOCKET_RADIUS = .016
POCKET_AF = .02130
RELIEF_RADIUS = .00625
NUT_AF = .021
NUT_ROTOR_OFFSET = SOCKET_SHOULDER + NUT_LENGTH
TOOL_LENGTH = ROTOR_Z + SOCKET_LIP


def hex_radius(across_flats, angle):
    angle_from_normal = angle % (pi / 3) - pi / 6
    return across_flats / (2 * cos(angle_from_normal))


def shell(stage, path, sections, color):
    angles = [tau * i / 72 for i in range(72)]
    points = [(radius(angle) * cos(angle), radius(angle) * sin(angle), z)
              for z, radius in sections for angle in angles]
    faces = [(a * 72 + j, a * 72 + (j + 1) % 72,
              ((a + 1) % len(sections)) * 72 + (j + 1) % 72,
              ((a + 1) % len(sections)) * 72 + j)
             for a in range(len(sections)) for j in range(72)]
    return mesh(stage, path, points, [4] * len(faces),
                [vertex for face in faces for vertex in face], color, True)


def socket(stage, path):
    def outside(angle):
        return SOCKET_RADIUS

    def pocket(angle):
        return hex_radius(POCKET_AF, angle)

    def relief(angle):
        return RELIEF_RADIUS

    return shell(stage, path, [
        (SOCKET_BASE, relief), (SOCKET_BASE, outside),
        (SOCKET_LIP, outside), (SOCKET_LIP, pocket),
        (SOCKET_SHOULDER, pocket), (SOCKET_SHOULDER, relief),
    ], ROBOT_YELLOW)


def nut(stage, path):
    # Visual +Z runs from the seat to the nut rear. A 60° included cone
    # seats on the wheel throat. The through bore uses a right-handed M12 profile.
    cone_end = .008
    # Clearance against the 32-sided wheel seat while retaining a 60° cone.
    cone_tip = LUG_HOLE / 2 - .000190
    cone_radius = cone_tip + cone_end * tan(pi / 6)
    sections = [
        (0., lambda angle: cone_tip),
        (cone_end, lambda angle: cone_radius),
        (.009, lambda angle: .0104),
        (.0105, lambda angle: hex_radius(NUT_AF, angle)),
        (.0205, lambda angle: hex_radius(NUT_AF, angle)),
        (NUT_LENGTH, lambda angle: .0106),
        (NUT_LENGTH, lambda angle: RELIEF_RADIUS),
    ]

    def thread_radius(z, angle):
        # Align the reference section with the existing stud visual at the seat datum.
        phase = abs((z - PITCH * angle / tau + .00025 + PITCH / 2) % PITCH - PITCH / 2)
        # Truncated crest and root, with 60° flanks. The root accommodates
        # the rounded crest of the existing stud visualization.
        profile = max(.00525, .00610 - max(0., phase - .00019) / tan(pi / 6))
        runout = min(1., z / .00075, (NUT_LENGTH - z) / .00075)
        return RELIEF_RADIUS + (profile - RELIEF_RADIUS) * runout

    count = 264
    for i in range(count - 1, -1, -1):
        z = NUT_LENGTH * i / count
        sections.append((z, lambda angle, z=z: thread_radius(z, angle)))
    return shell(stage, path, sections, ZINC)
