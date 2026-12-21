"""goldfinch geometry: every dimension, and the solids each part is made of.

World frame: millimetres, z up, origin on the machine axis at hip-hinge height.
Leg frame: x radial, y tangential, z up. Leg 1 faces the user (-y).
Everything is drawn in its neutral pose: tool centred, every leaf straight and unstressed.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sim"))
from delta import AZIMUTHS, BASELINE as D, BASELINE_Z as Z_MID  # noqa: E402

# --- mechanism -------------------------------------------------------------------------
HIP, PLAT = 38.0, 18.0                    # hip and ankle hinge radii; difference = D.offset
assert HIP - PLAT == D.offset
THETA = D.ik((0, 0, Z_MID))[0]            # neutral arm angle
KNEE = (HIP + D.arm * math.cos(THETA), -D.arm * math.sin(THETA))
FOREARM_DIR = ((PLAT - KNEE[0]) / D.forearm, (Z_MID - KNEE[1]) / D.forearm)
OUT = (-FOREARM_DIR[1], FOREARM_DIR[0])   # forearm normal, pointing away from the axis
HIP_LEAF, HIP_T = 8.0, 0.45
LEAF, LEAF_T, SIDE_T = 6.0, 0.4, 0.45
ARM_W, ROD_Y = 20.0, 14.0
SECTOR_R, DRUM_R, STRAP_T, STRAP_W = 40.0, 8.0, 0.15, 6.0
DRUM = (78.0, SECTOR_R - DRUM_R)          # servo axis in the leg plane
TOOL = 18.0                               # ankle plane to tool tip

# --- frame -----------------------------------------------------------------------------
PLATE_Z, PLATE_T, PLATE_R = 9.0, 5.0, 92.0
BASE_TOP, BASE_H, BASE_R = -135.0, 20.0, 92.0
POST_R, POST = 80.0, (14.0, 24.0)
POST_AZ = tuple(a + math.pi for a in AZIMUTHS)
CROWN = Z_MID - TOOL - 1.0                # top of the nail
INSERT_D, INSERT_L, M3_CLEAR = 4.0, 5.5, 3.4

YELLOW, BLACK, WHITE, RED = "#f6b80c", "#1d1d20", "#ece9e1", "#c8202c"
SERVO, STEEL, SKIN, GREEN = "#23539b", "#b9bec4", "#e8b7ab", "#1f7a4d"


# --- helpers ---------------------------------------------------------------------------
def rot(p, az):
    c, s = math.cos(az), math.sin(az)
    return (p[0]*c - p[1]*s, p[0]*s + p[1]*c, p[2])


def polar(r, deg, c=(0.0, 0.0)):
    return c[0] + r*math.cos(math.radians(deg)), c[1] + r*math.sin(math.radians(deg))


def arc(r, a0, a1, c=(0.0, 0.0), step=3.0):
    n = max(2, math.ceil(abs(a1 - a0) / step) + 1)
    return [polar(r, a0 + (a1 - a0)*i/(n - 1), c) for i in range(n)]


def prism(pts, origin, xd, yd, h, start=0.0):
    """Polygon in the plane (origin, xd, yd), extruded h along xd x yd from `start`."""
    n = (xd[1]*yd[2]-xd[2]*yd[1], xd[2]*yd[0]-xd[0]*yd[2], xd[0]*yd[1]-xd[1]*yd[0])
    return {"k": "prism", "pts": pts, "o": [origin[i] + n[i]*start for i in range(3)],
            "x": xd, "y": yd, "h": h}


def cyl(base, axis, r, h):
    return {"k": "cyl", "o": list(base), "a": list(axis), "r": r, "h": h}


def side(pts, y0, y1):
    """Leg-plane (x, z) polygon extruded from y0 to y1."""
    # x_dir x y_dir with y_dir = -z gives +y, so sketch y is -z
    return prism([(x, -z) for x, z in pts], (0, 0, 0), (1, 0, 0), (0, 0, -1), y1 - y0, y0)


def flat(pts, z0, z1):
    return prism(pts, (0, 0, 0), (1, 0, 0), (0, 1, 0), z1 - z0, z0)


def rect(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def rrect(x0, x1, y0, y1, r):
    return (arc(r, 180, 270, (x0+r, y0+r), 15) + arc(r, 270, 360, (x1-r, y0+r), 15)
            + arc(r, 0, 90, (x1-r, y1-r), 15) + arc(r, 90, 180, (x0+r, y1-r), 15))


def fore(u0, u1, v0, v1, w0, w1):
    """Box in the forearm frame: u from the knee hinge to the ankle, v tangential, w outward."""
    o = (KNEE[0], 0, KNEE[1])
    d = (FOREARM_DIR[0], 0, FOREARM_DIR[1])
    return prism(rect(u0, u1, v0, v1), o, d, (0, 1, 0), w1 - w0, w0)


def fore_point(u, v, w):
    return (KNEE[0] + u*FOREARM_DIR[0] + w*OUT[0], v, KNEE[1] + u*FOREARM_DIR[1] + w*OUT[1])


INWARD, OUTWARD = (-OUT[0], 0, -OUT[1]), (OUT[0], 0, OUT[1])


def leaf(a, b, t, root=0.6):
    """Leaf outline from a to b along +x with small flared roots, half thickness t/2."""
    h = t / 2
    top = [(a - .5, h + root), (a, h + root), (a + root, h), (b - root, h), (b, h + root), (b + .5, h + root)]
    return top + [(x, -y) for x, y in reversed(top)]


class Part:
    """`add` solids, then `cut` solids. `seg` splits a flexing part into rigid links for the
    animation; solids tagged "leaf" are drawn bent there and only appear in the real part."""

    def __init__(self, name, color, mat, legs=False, dummy=False, qty=1):
        self.name, self.color, self.mat = name, color, mat
        self.legs, self.dummy, self.qty = legs, dummy, 3 if legs else qty
        self.add, self.cut = [], []
        self.bed = (0, 0, -1)             # the side that goes on the print bed (leg frame for leg parts)

    def plus(self, solid, seg="body"):
        self.add.append((solid, seg))
        return self

    def minus(self, solid, seg="body"):
        self.cut.append((solid, seg))
        return self


PARTS, SCREWS = [], []   # SCREWS: (leg-relative?, head position, direction, length, moves with)


def part(*a, **k):
    PARTS.append(Part(*a, **k))
    return PARTS[-1]


def screw(pos, direction, length, legs=False, link="fixed"):
    SCREWS.append({"legs": legs, "pos": list(pos), "dir": list(direction), "len": length, "link": link})


# --- arm: hip block, hip leaf, beam and strap sector. Prints on its side, no supports ---
def rel(p):
    return p[0] + HIP, p[1]


def pad(u, inward=0.0):
    x, _, z = fore_point(u, 0, -inward)
    return x, z


h = ARM_W / 2
arm = part("Arm", YELLOW, "PETG", legs=True)
arm.plus(side(rect(HIP - 18, HIP - HIP_LEAF/2, -5, PLATE_Z), -h, h), "block")
arm.plus(side([(HIP + x, z) for x, z in leaf(-HIP_LEAF/2, HIP_LEAF/2, HIP_T)], -h, h), "leaf")
arm.plus(side([rel((4, 4)), rel((4, -4)), rel((27, -15.5)), pad(3 - 6), pad(-13.5), pad(-13.5, 7),
               rel((12, 4))], -h, h), "arm")
RIM = (71.0, 119.0)
rim = arc(SECTOR_R, *RIM, (HIP, 0)) + arc(SECTOR_R - 3, RIM[1], RIM[0], (HIP, 0))
arm.plus(side(rim, -h, h), "arm")
arm.plus(side(arc(SECTOR_R - 1, 106, RIM[1], (HIP, 0)) + arc(SECTOR_R - 9, RIM[1], 106, (HIP, 0)), -h, h), "arm")
for top in (88.0, 112.0):                 # two spokes
    a, b = rel((6.0, 2.5)), polar(SECTOR_R - 2, top, (HIP, 0))
    n = math.hypot(b[0]-a[0], b[1]-a[1])
    nx, nz = -(b[1]-a[1])/n*1.6, (b[0]-a[0])/n*1.6
    arm.plus(side([(a[0]+nx, a[1]+nz), (a[0]-nx, a[1]-nz), (b[0]-nx, b[1]-nz), (b[0]+nx, b[1]+nz)], -h, h), "arm")
# strap block recess: strap leaves flush with the r40 surface
arm.cut.append((side(arc(SECTOR_R + 1, 106.5, 120, (HIP, 0)) + arc(SECTOR_R - 3, 120, 106.5, (HIP, 0)), -4.2, 4.2), "arm"))
STRAP_SCREW = 113.0
sp = polar(SECTOR_R - 3, STRAP_SCREW, (HIP, 0))
sd = polar(1, STRAP_SCREW + 180)
arm.minus(cyl((sp[0] - sd[0], 0, sp[1] - sd[1]), (sd[0], 0, sd[1]), INSERT_D/2, INSERT_L + 1), "arm")
sh = polar(SECTOR_R + STRAP_T, STRAP_SCREW, (HIP, 0))
screw((sh[0], 0, sh[1]), (sd[0], 0, sd[1]), 8, True, "arm")
for y in (-6, 6):
    arm.minus(cyl((HIP - 12.5, y, PLATE_Z + 1), (0, 0, -1), INSERT_D/2, 8), "block")
    screw((HIP - 12.5, y, PLATE_Z + 2), (0, 0, -1), 8, True)      # sunk: the sector swings over it
    arm.minus(cyl(fore_point(-8, y, 1), INWARD, INSERT_D/2, INSERT_L + 1), "arm")
    screw(fore_point(-8, y, 3), INWARD, 8, True, "arm")
LOOP_X = 16.5                             # return loop pulls up here, measured from the hip
arm.minus(side([rel(q) for q in rect(LOOP_X - 3, LOOP_X + 3, -18, -8.6)], -h - 1, h + 1), "arm")

# --- forearm: parallelogram with folding leaves at both ends. Prints flat, no supports ---
f = part("Forearm", YELLOW, "PETG", legs=True)
E, F, K = D.forearm, D.gap, LEAF / 2
f.plus(fore(-13.5, -K, -h, h, 0, 3), "arm")
f.plus(fore(-K - .5, K + .5, -h, h, 0, LEAF_T), "leaf")
f.plus(fore(K, F - K, -17, 17, 0, 4), "bar_top")
for v in (-ROD_Y, ROD_Y):
    f.plus(fore(F - K - .5, F + K + .5, v - SIDE_T/2, v + SIDE_T/2, 0, 4), "leaf")
    f.plus(fore(F + K, E - F - K, v - 2, v + 2, 0, 4), "rod_a" if v < 0 else "rod_b")
    f.plus(fore(E - F - K - .5, E - F + K + .5, v - SIDE_T/2, v + SIDE_T/2, 0, 4), "leaf")
f.plus(fore(E - F + K, E - K, -17, 17, 0, 4), "bar_bot")
f.plus(fore(E - K - .5, E + K + .5, -h, h, 0, LEAF_T), "leaf")
f.plus(fore(E + K, E + 13.5, -h, h, 0, 3), "platform")
for u, seg in ((-8, "arm"), (E + 8, "platform")):
    for y in (-6, 6):
        f.minus(cyl(fore_point(u, y, 4), INWARD, M3_CLEAR/2, 5), seg)
for y in (-6, 6):
    screw(fore_point(E + 8, y, 3), INWARD, 8, True, "platform")

# --- strap (drawn in place; prints flat) ------------------------------------------------
DRUM_END = -26.0
strap = part("Strap", WHITE, "PETG", legs=True)
path = arc(SECTOR_R, 119, 90, (HIP, 0)) + arc(DRUM_R, 90, DRUM_END, DRUM, 4)
outer = arc(SECTOR_R + STRAP_T, 119, 90, (HIP, 0)) + arc(DRUM_R + STRAP_T, 90, DRUM_END, DRUM, 4)
strap.plus(side(path + outer[::-1], -STRAP_W/2, STRAP_W/2), "strap")
strap.plus(side(arc(SECTOR_R, 107, 119, (HIP, 0)) + arc(SECTOR_R - 3, 119, 107, (HIP, 0)), -4, 4), "strap_block")
strap.minus(cyl((sh[0] - sd[0]*2, 0, sh[1] - sd[1]*2), (sd[0], 0, sd[1]), M3_CLEAR/2, 7), "strap_block")

# --- drum: one screw pinches it onto the servo spline and traps the strap end -----------
drum = part("Drum", RED, "PETG", legs=True)
dx, dz = DRUM
drum.plus(cyl((dx, -3.6, dz), (0, 1, 0), DRUM_R, 7.2))
drum.plus(cyl((dx, 3.6, dz), (0, 1, 0), DRUM_R + 1.6, 1.2))
ea = math.radians(DRUM_END - 24)
ex, ez = (math.cos(ea), math.sin(ea)), (-math.sin(ea), math.cos(ea))


def ear(pts, y0, y1):
    return side([(dx + p*ex[0] + q*ez[0], dz + p*ex[1] + q*ez[1]) for p, q in pts], y0, y1)


drum.plus(ear(rect(3, 13, -4, 4), -3.6, 4.8))
drum.minus(ear(rect(0, 14, -.5, .5), -5, 6))
drum.minus(cyl((dx, -5, dz), (0, 1, 0), 2.35, 11))
drum.minus(cyl((dx + 10*ex[0] + 6*ez[0], .4, dz + 10*ex[1] + 6*ez[1]), (-ez[0], 0, -ez[1]), 1.5, 12))
screw((dx + 10*ex[0] + 4*ez[0], .4, dz + 10*ex[1] + 4*ez[1]), (-ez[0], 0, -ez[1]), 10, True, "drum")

# --- 9 g servo stand-in (MG90S outline) -------------------------------------------------
def servo(p, to_world):
    """Local: shaft along +c from the origin at the boss top, body along -a."""
    p.plus(to_world(rect(-16.7, 6.1, -6.1, 6.1), -26.8, -4))
    p.plus(to_world(rect(-21.4, 10.8, -6.1, 6.1), -10.8, -8.3))
    p.plus(to_world([polar(5.9, i*20) for i in range(18)], -4, 0))
    p.plus(to_world([polar(2.3, i*30) for i in range(12)], 0, 3.2))


sv = part("Servo", SERVO, "bought", legs=True, dummy=True)
servo(sv, lambda pts, c0, c1: side([(dx + a, dz + b) for a, b in pts], -5 + c0, -5 + c1))

# --- cradle: servo module, two screws to remove. Prints on its back wall ----------------
cr = part("Servo cradle", WHITE, "PLA", legs=True)
TOP = PLATE_Z + PLATE_T
WALL = -5 - 10.8                          # servo tabs rest on this plane
cr.plus(side(rrect(53, 92, TOP - 1, dz + 9.5, 3), WALL - 4, WALL))
cr.plus(side(rect(59, 92, TOP - 1, TOP + 3), WALL - 1, 14))
for x in (60.5, 89.0):
    cr.plus(side([(x - 1.5, TOP + 2), (x + 1.5, TOP + 2), (x + 1.5, TOP + 3), (x - 1.5, TOP + 3)], WALL - 1, 14))
cr.minus(side(rect(dx - 16.95, dx + 6.35, dz - 6.35, dz + 6.35), WALL - 5, WALL + 1))
for x in (dx - 19.15, dx + 8.55):
    cr.minus(cyl((x, WALL - 5, dz), (0, 1, 0), 0.9, 6))
for x in (64.0, 86.0):
    cr.minus(cyl((x, 9.5, TOP - 2), (0, 0, 1), M3_CLEAR/2, 6))
    screw((x, 9.5, TOP + 3), (0, 0, -1), 8, True)

# --- return loop: a printed TPU ring (or a rubber band) slung under the arm. Each end ---
# --- hooks behind the head of an M3 screw driven into the end wall of the plate slot   ---
SLOT_END, HOOK_Y, HOOK_Z = 57.0, h + 0.9, PLATE_Z + 2.2
LOOP = (0.6, 0.8)                         # strand size: across y, across x
lp = part("Return loop", RED, "TPU", legs=True)
lx, notch = HIP + LOOP_X, -8.65           # flat floor of the notch under the arm
for off in (-1.9, 1.9):
    y0, y1 = HOOK_Y - LOOP[0]/2, HOOK_Y + LOOP[0]/2
    u = [(y1, HOOK_Z), (y0, HOOK_Z), (y0, notch), (-y0, notch), (-y0, HOOK_Z), (-y1, HOOK_Z),
         (-y1, notch - LOOP[0]), (y1, notch - LOOP[0])]
    lp.plus(prism(u, (lx + off - LOOP[1]/2, 0, 0), (0, 1, 0), (0, 0, 1), LOOP[1]), "loop")
for y in (-HOOK_Y, HOOK_Y):               # eyes over the screws
    lp.plus(side(arc(1.9 + LOOP[1]/2, 0, 180, (lx, HOOK_Z), 15) + arc(1.9 - LOOP[1]/2, 180, 0, (lx, HOOK_Z), 15),
                 y - LOOP[0]/2, y + LOOP[0]/2), "loop")
    screw((SLOT_END - 5.5, y, HOOK_Z), (1, 0, 0), 10, True)

# --- top plate --------------------------------------------------------------------------
tp = part("Top plate", BLACK, "PLA")
tp.plus(cyl((0, 0, PLATE_Z), (0, 0, 1), PLATE_R, PLATE_T))
tp.minus(cyl((0, 0, PLATE_Z - 1), (0, 0, 1), 16, PLATE_T + 2))


def leg_cut(p, make):
    for az in AZIMUTHS:
        s = make()
        s = dict(s, o=list(rot(s["o"], az)))
        for key in ("x", "y", "a"):
            if key in s:
                s[key] = rot(s[key], az)
        p.minus(s)


leg_cut(tp, lambda: flat(rrect(29.5, SLOT_END, -14.2, 14.2, 2), PLATE_Z - 1, TOP + 1))
leg_cut(tp, lambda: flat(rect(58.8, 95, WALL - 4.2, 14.2), TOP - 1, TOP + 1))
leg_cut(tp, lambda: flat(rect(52.8, 60, WALL - 4.2, WALL + .2), TOP - 1, TOP + 1))
for az in POST_AZ:                        # windows, so you can see the legs work
    mid = math.degrees(az)
    tp.minus(flat(arc(52, mid - 27, mid + 27) + arc(24, mid + 22, mid - 22), PLATE_Z - 1, TOP + 1))
for y in (-HOOK_Y, HOOK_Y):
    leg_cut(tp, lambda: cyl((SLOT_END - 1, y, HOOK_Z), (1, 0, 0), 1.35, 5.5))
for y in (-6, 6):
    leg_cut(tp, lambda: cyl((HIP - 12.5, y, PLATE_Z - 1), (0, 0, 1), M3_CLEAR/2, 8))
    leg_cut(tp, lambda: cyl((HIP - 12.5, y, PLATE_Z + 2), (0, 0, 1), 3.0, 8))
for x in (64.0, 86.0):
    leg_cut(tp, lambda: cyl((x, 9.5, PLATE_Z - 1), (0, 0, 1), INSERT_D/2, 8))


def post_points(r_off=0.0):
    return [(rot((POST_R + r_off, y, 0), az), az) for az in POST_AZ for y in (-7, 7)]


for (x, y, _), _az in post_points():
    tp.minus(cyl((x, y, PLATE_Z - 1), (0, 0, 1), M3_CLEAR/2, 8))
    screw((x, y, TOP), (0, 0, -1), 10)
    screw((x, y, BASE_TOP - 4), (0, 0, 1), 8)
for az in POST_AZ:                        # cable holes
    x, y, _ = rot((62, 0, 0), az)
    tp.minus(cyl((x, y, PLATE_Z - 1), (0, 0, 1), 5, 8))

# --- posts ------------------------------------------------------------------------------
for i, az in enumerate(POST_AZ):
    p = part(f"Post {i+1}", BLACK, "PLA")
    c, s = (math.cos(az), math.sin(az), 0), (-math.sin(az), math.cos(az), 0)
    p.plus(prism(rrect(POST_R - 7, POST_R + 7, -12, 12, 3), (0, 0, BASE_TOP), c, s, PLATE_Z - BASE_TOP))
    for y in (-7, 7):
        q = rot((POST_R, y, 0), az)
        p.minus(cyl((q[0], q[1], BASE_TOP - 1), (0, 0, 1), INSERT_D/2, 7.5))
        p.minus(cyl((q[0], q[1], PLATE_Z + 1), (0, 0, -1), INSERT_D/2, 7.5))

# --- base: open underneath, holds the Pico ----------------------------------------------
b = part("Base", BLACK, "PLA")
Z0 = BASE_TOP - BASE_H
b.plus(cyl((0, 0, Z0), (0, 0, 1), BASE_R, BASE_H))
b.minus(cyl((0, 0, Z0 - 1), (0, 0, 1), BASE_R - 3, BASE_H - 3))
WORK = [(x, y) for x in (-17, 17) for y in (-10, 10)]   # bolt pattern shared by every holder
for x, y in WORK:
    b.plus(cyl((x, y, BASE_TOP - 8), (0, 0, 1), 4, 5))
    b.minus(cyl((x, y, BASE_TOP + 1), (0, 0, -1), INSERT_D/2, 7.5))
for (x, y, _), _az in post_points():
    b.minus(cyl((x, y, Z0 - 1), (0, 0, 1), M3_CLEAR/2, BASE_H + 2))
FEET = [rot((80, 0, 0), az) for az in AZIMUTHS]
for x, y, _ in FEET:
    b.plus(cyl((x, y, Z0 + 2.5), (0, 0, 1), 4, BASE_H - 5.5))
    b.minus(cyl((x, y, Z0 + 1.5), (0, 0, 1), INSERT_D/2, 8))
PICO_AZ = math.radians(120)
pc, ps = (math.cos(PICO_AZ), math.sin(PICO_AZ), 0), (-math.sin(PICO_AZ), math.cos(PICO_AZ), 0)
under = BASE_TOP - 4                      # inside ceiling


def pico(x0, x1, y0, y1, z0, z1):
    return prism(rect(x0, x1, y0, y1), (0, 0, z0), pc, ps, z1 - z0)


for y0, y1 in ((-12.8, -10.8), (10.8, 12.8)):
    b.plus(pico(35, 88, y0, y1, under - 9, under + 1))
b.plus(pico(33, 35.2, -12.8, 12.8, under - 9, under + 1))
b.minus(pico(86, 95, -6, 6, under - 10, under - 2))
for y in (-17.5, 17.5):
    q = rot((58, y, 0), PICO_AZ)
    b.plus(cyl((q[0], q[1], under - 9), (0, 0, 1), 4, 10))
    b.minus(cyl((q[0], q[1], under - 10), (0, 0, 1), INSERT_D/2, 7.5))
    screw((q[0], q[1], under - 11.5), (0, 0, 1), 8)
q = rot((0, 0, 0), 0)
b.minus(cyl((0, 62, BASE_TOP - 5), (0, 0, 1), 5, 7))                         # servo cables
b.minus(cyl((40, 6, BASE_TOP - 5), (0, 0, 1), 4, 7))                         # palette cable
jack = rot((94, 0, 0), math.radians(142))
b.minus(cyl((jack[0], jack[1], Z0 + 10), (-math.cos(math.radians(142)), -math.sin(math.radians(142)), 0), 4, 9))

pi = part("Pico", GREEN, "bought", dummy=True)
pi.plus(pico(35.6, 86.6, -10.5, 10.5, under - 8, under - 7))
pi.plus(pico(52, 62, -4, 4, under - 9, under - 8))
pi.plus(pico(82.5, 88.2, -4, 4, under - 7, under - 4.4))
clamp = part("Pico clamp", WHITE, "PLA")
clamp.plus(prism(rrect(54, 62, -21.5, 21.5, 3), (0, 0, under - 11.5), pc, ps, 2.5))
clamp.minus(pico(48, 66, -5, 5, under - 9.8, under - 8.5))
for y in (-17.5, 17.5):
    q = rot((58, y, 0), PICO_AZ)
    clamp.minus(cyl((q[0], q[1], under - 13), (0, 0, 1), M3_CLEAR/2, 6))
cover = part("Base cover", BLACK, "PLA")
cover.plus(cyl((0, 0, Z0), (0, 0, 1), BASE_R - 3.4, 2.5))
for x, y, _ in FEET:
    cover.minus(cyl((x, y, Z0 - 1), (0, 0, 1), M3_CLEAR/2, 5))
    screw((x, y, Z0), (0, 0, 1), 8)

# --- platform ---------------------------------------------------------------------------
ZF, ZT = Z_MID + 1.0, Z_MID + 11.6        # cavity floor, top rim
slope = FOREARM_DIR[0] / FOREARM_DIR[1]
pl = part("Platform", YELLOW, "PETG")


def tri(z):
    r = PLAT + slope*(z - Z_MID)
    return [rot((2*r, 0, 0), az + math.pi)[:2] for az in AZIMUTHS]


pl.plus({"k": "loft", "lo": tri(Z_MID - 11), "hi": tri(ZF), "z0": Z_MID - 11, "z1": ZF}, "platform")
pl.minus({"k": "ring", "r0": 21.0, "r1": 60.0, "z0": Z_MID - 12, "z1": ZF + 1}, "platform")
pl.plus(cyl((0, 0, ZF - .5), (0, 0, 1), 17.5, ZT - ZF + .5), "platform")
CAP = [rot((18.0, 0, 0), az) for az in POST_AZ]
for x, y, _ in CAP:
    pl.plus(cyl((x, y, ZF - .5), (0, 0, 1), 4.2, ZT - ZF + .5), "platform")
pl.minus(cyl((0, 0, ZF), (0, 0, 1), 14.2, 20), "platform")
pl.minus(cyl((0, 0, ZF - 3.5), (0, 0, 1), 7.8, 5), "platform")
pl.minus(cyl((0, 0, Z_MID - 12), (0, 0, 1), 5.0, 14), "platform")
for x, y, _ in CAP:
    pl.minus(cyl((x, y, ZT + 1), (0, 0, -1), INSERT_D/2, 7.5), "platform")
    screw((x, y, ZT + 2.6), (0, 0, -1), 8, False, "platform")
for y in (-6, 6):
    for az in AZIMUTHS:
        s = cyl(fore_point(E + 8, y, 1), INWARD, INSERT_D/2, INSERT_L + 1)
        pl.minus(dict(s, o=list(rot(s["o"], az)), a=rot(s["a"], az)), "platform")

# --- springy tool mount: two spiral discs hold a carrier that can only move vertically --
DISC_T, SLEEVE = 0.8, 9.0


def disc(name, z):
    p = part(name, WHITE, "PETG")
    p.plus({"k": "ring", "r0": 12.2, "r1": 14.0, "z0": z, "z1": z + DISC_T}, "disc")
    p.plus({"k": "ring", "r0": 5.65, "r1": 7.2, "z0": z, "z1": z + DISC_T}, "disc")
    for i in range(3):
        a = lambda w: [polar(6.8 + 5.9*t/16 + w, 120*i + 150*t/16) for t in range(17)]
        p.plus(flat(a(.8) + a(-.8)[::-1], z, z + DISC_T), "disc")
    return p


disc("Spring disc lower", ZF)
sp1 = part("Spring spacer", WHITE, "PLA")
sp1.plus({"k": "ring", "r0": 12.4, "r1": 14.0, "z0": ZF + DISC_T, "z1": ZF + DISC_T + SLEEVE}, "platform")
disc("Spring disc upper", ZF + DISC_T + SLEEVE)
cap = part("Spring cap", YELLOW, "PLA")
cap.plus(cyl((0, 0, ZT + .1), (0, 0, 1), 17.5, 2.5), "platform")
for x, y, _ in CAP:
    cap.plus(cyl((x, y, ZT + .1), (0, 0, 1), 4.2, 2.5), "platform")
cap.minus(cyl((0, 0, ZT - 1), (0, 0, 1), 12.4, 5), "platform")
for x, y, _ in CAP:
    cap.minus(cyl((x, y, ZT - 1), (0, 0, 1), M3_CLEAR/2, 6), "platform")
ZU = ZF + 2*DISC_T + SLEEVE               # top of the upper disc
ca = part("Tool carrier", RED, "PETG")
ca.plus(cyl((0, 0, ZF - 1.5), (0, 0, 1), 7.2, 1.5), "tool")
ca.plus(cyl((0, 0, ZF - 1), (0, 0, 1), 5.5, ZU - ZF + 12), "tool")
ca.minus(cyl((0, 0, ZF - 3), (0, 0, 1), 4.1, 40), "tool")
ca.minus(flat(rect(3, 7, -.6, .6), ZU + 1, ZU + 14), "tool")
ca.minus(flat(rect(-7, -3, -.6, .6), ZU + 1, ZU + 14), "tool")
sl = part("Carrier sleeve", WHITE, "PLA")
sl.plus({"k": "ring", "r0": 5.65, "r1": 7.2, "z0": ZF + DISC_T, "z1": ZF + DISC_T + SLEEVE}, "tool")
co = part("Tool clamp", RED, "PETG")
co.plus(cyl((0, 0, ZU), (0, 0, 1), 8.6, 11), "tool")
co.plus(flat(rect(5, 14, -4.5, 4.5), ZU + 4.2, ZU + 11), "tool")
co.minus(cyl((0, 0, ZU - 1), (0, 0, 1), 5.6, 13), "tool")
co.minus(flat(rect(3, 15, -.7, .7), ZU - 1, ZU + 12), "tool")
co.minus(cyl((11.2, 6, ZU + 7.6), (0, -1, 0), 1.6, 12), "tool")
screw((11.2, 4.5, ZU + 7.6), (0, -1, 0), 10, False, "tool")
TIP = Z_MID - TOOL
to = part("Dotting tool", STEEL, "bought", dummy=True)
to.plus(cyl((0, 0, TIP + 14), (0, 0, 1), 4.0, 90), "tool")
to.plus({"k": "cone", "o": [0, 0, TIP + 6], "r0": 1.0, "r1": 4.0, "h": 8.0}, "tool")
to.plus(cyl((0, 0, TIP + .9), (0, 0, 1), .45, 5.5), "tool")
to.plus({"k": "ball", "o": [0, 0, TIP + .6], "r": .6}, "tool")

# --- press-on tip holder ----------------------------------------------------------------
NAIL_R, NAIL_W, NAIL_L = 8.5, 12.4, 20.0
ax = CROWN - NAIL_R
ho = part("Tip holder", WHITE, "PLA")
ho.plus(flat(rrect(-23, 23, -16, 16, 4), BASE_TOP, BASE_TOP + 4))
ho.plus(flat(rrect(-8, 8, -11, 11, 3), BASE_TOP + 3, ax))
ho.plus(side(arc(NAIL_R - .7, 0, 180, (0, ax), 6) + [(-NAIL_R + .7, ax - 4), (NAIL_R - .7, ax - 4)], -11, 11))
for x, y in WORK:
    ho.minus(cyl((x, y, BASE_TOP - 1), (0, 0, 1), M3_CLEAR/2, 7))
    screw((x, y, BASE_TOP + 4), (0, 0, -1), 10)
nail = part("Press-on tip", SKIN, "bought", dummy=True)
half = math.degrees(math.asin(NAIL_W/2/NAIL_R))
nail.plus(side(arc(NAIL_R, 90 - half, 90 + half, (0, ax)) + arc(NAIL_R - .6, 90 + half, 90 - half, (0, ax)),
               -NAIL_L/2, NAIL_L/2))

# --- palette ----------------------------------------------------------------------------
PIV = (62.0, 0.0)
PARK = 45.0                               # degrees the tray swings clear
PZ0, PZ1 = CROWN + 1.5, CROWN + 5.5
WELLS = [polar(5.5, a) for a in (90, 210, 330)]
pa = part("Palette", YELLOW, "PLA")       # modelled under the tool, then turned to its parked place
pa.plus(cyl((0, 0, PZ0), (0, 0, 1), 11.5, PZ1 - PZ0), "palette")
pa.plus(flat(rect(8, PIV[0], -5, 5), PZ0, PZ1), "palette")
pa.plus(cyl((*PIV, PZ0), (0, 0, 1), 7, PZ1 - PZ0), "palette")
for x, y in WELLS:
    pa.minus(cyl((x, y, PZ0 + 1), (0, 0, 1), 4, 5), "palette")
pa.minus(cyl((*PIV, PZ0 - 1), (0, 0, 1), 2.35, 8), "palette")


def about_pivot(s, deg):
    az = math.radians(deg)
    s = dict(s)
    o = rot((s["o"][0] - PIV[0], s["o"][1] - PIV[1], s["o"][2]), az)
    s["o"] = [o[0] + PIV[0], o[1] + PIV[1], o[2]]
    for key in ("x", "y", "a"):
        if key in s:
            s[key] = rot(s[key], az)
    return s


pa.add = [(about_pivot(s, -PARK), g) for s, g in pa.add]
pa.cut = [(about_pivot(s, -PARK), g) for s, g in pa.cut]
ps_ = part("Palette servo", SERVO, "bought", dummy=True)
BOSS = PZ0 - .5
servo(ps_, lambda pts, c0, c1: flat([(PIV[0] - a, y) for a, y in pts][::-1], BOSS + c0, BOSS + c1))
pe = part("Palette stand", BLACK, "PLA")
TAB = BOSS - 10.8
pe.plus(flat(rrect(PIV[0] - 13, PIV[0] + 24, -10, 10, 3), BASE_TOP, TAB))
pe.plus(flat(rrect(PIV[0] - 3, PIV[0] + 14, -18, 18, 3), BASE_TOP, BASE_TOP + 4))
pe.minus(flat(rect(PIV[0] - 6.35, PIV[0] + 16.95, -6.35, 6.35), BASE_TOP - 1, TAB + 1))
pe.minus(flat(rect(PIV[0] - 15, PIV[0], -4, 4), BASE_TOP - 1, BASE_TOP + 8))
for x in (PIV[0] - 8.55, PIV[0] + 19.15):
    pe.minus(cyl((x, 0, TAB + 1), (0, 0, -1), .9, 9))
for y in (-14, 14):
    pe.minus(cyl((PIV[0] + 5.5, y, BASE_TOP - 1), (0, 0, 1), M3_CLEAR/2, 7))
    b.plus(cyl((PIV[0] + 5.5, y, BASE_TOP - 8), (0, 0, 1), 4, 5))
    b.minus(cyl((PIV[0] + 5.5, y, BASE_TOP + 1), (0, 0, -1), INSERT_D/2, 7.5))
    screw((PIV[0] + 5.5, y, BASE_TOP + 4), (0, 0, -1), 10)
a = math.radians(180 - PARK)
TRAY = (PIV[0] + PIV[0]*math.cos(a), PIV[0]*math.sin(a))
r = math.hypot(*TRAY)
col = (TRAY[0]*(r + 19)/r, TRAY[1]*(r + 19)/r)
li = part("Palette lid", BLACK, "PLA")
li.plus(cyl((*TRAY, PZ1 + 1), (0, 0, 1), 13, 2))
ld = (TRAY[0]/r, TRAY[1]/r, 0)
lt = (-ld[1], ld[0], 0)
li.plus(prism(rrect(r, r + 24, -5, 5, 2), (0, 0, PZ1 + 1), ld, lt, 2))
top = (ld[0]*(r + 19), ld[1]*(r + 19))
li.minus(cyl((*top, PZ1), (0, 0, 1), M3_CLEAR/2, 5))
screw((*top, PZ1 + 3), (0, 0, -1), 8)
po = part("Palette lid post", BLACK, "PLA")
po.plus(prism(rrect(r + 14, r + 24, -5, 5, 2), (0, 0, BASE_TOP), ld, lt, PZ1 + 1 - BASE_TOP))
po.plus(prism(rrect(r + 9, r + 25, -13, 13, 3), (0, 0, BASE_TOP), ld, lt, 4))
po.minus(cyl((*top, PZ1 + 2), (0, 0, -1), INSERT_D/2, 9))
for y in (-9, 9):
    q = (ld[0]*(r + 17) - ld[1]*y, ld[1]*(r + 17) + ld[0]*y)
    po.minus(cyl((*q, BASE_TOP - 1), (0, 0, 1), M3_CLEAR/2, 7))
    b.plus(cyl((*q, BASE_TOP - 8), (0, 0, 1), 4, 5))
    b.minus(cyl((*q, BASE_TOP + 1), (0, 0, -1), INSERT_D/2, 7.5))
    screw((*q, BASE_TOP + 4), (0, 0, -1), 10)

# --- how each part sits on the print bed ------------------------------------------------
BED = {"Arm": (0, -1, 0), "Forearm": INWARD, "Drum": (0, 1, 0), "Servo cradle": (0, -1, 0),
       "Base": (0, 0, 1), "Tool clamp": (0, 0, 1)}
for p in PARTS:
    p.bed = BED.get(p.name, p.bed)

# Strap and return loop are drawn bent in place, so they are printed from flat versions.
STRAP_LEN = (math.radians(119 - 90)*SECTOR_R + (DRUM[0] - HIP) + math.radians(90 - DRUM_END)*DRUM_R
             + 7.0)                       # 7 mm tail goes into the drum clamp
FLAT = [Part("Strap", WHITE, "PETG", legs=True), Part("Return loop", RED, "TPU", legs=True)]
FLAT[0].plus(flat(rect(0, STRAP_LEN, -STRAP_W/2, STRAP_W/2), 0, STRAP_T))
FLAT[0].plus(flat(rect(0, 8.0, -4, 4), 0, 3.0))
FLAT[0].minus(cyl((4.2, 0, -1), (0, 0, 1), M3_CLEAR/2, 6))
LOOP_REST = 112.0                         # printed perimeter: about 5 % stretch with the arm fully up
FLAT[1].plus({"k": "ring", "r0": LOOP_REST/2/math.pi, "r1": LOOP_REST/2/math.pi + LOOP[0], "z0": 0, "z1": LOOP[1]})
