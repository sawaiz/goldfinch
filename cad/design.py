"""goldfinch geometry: every dimension, and the solids each part is made of.

World frame: millimetres, z up, origin on the machine axis at servo-shaft height.
Leg frame: x radial, y tangential, z up. Leg 1 faces the user (-y).
Everything is drawn in its neutral pose: tool centred, knee leaves straight, ankle folds set.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sim"))
from delta import AZIMUTHS, BASELINE as D, BASELINE_Z as Z_MID, LEAVES  # noqa: E402

# --- mechanism -------------------------------------------------------------------------
HIP, PLAT = 34.0, 18.0                    # servo-shaft and ankle radii; difference = D.offset
assert HIP - PLAT == D.offset
THETA = D.ik((0, 0, Z_MID))[0]            # neutral arm angle
KNEE = (HIP + D.arm * math.cos(THETA), -D.arm * math.sin(THETA))
FOREARM_DIR = ((PLAT - KNEE[0]) / D.forearm, (Z_MID - KNEE[1]) / D.forearm)
OUT = (-FOREARM_DIR[1], FOREARM_DIR[0])   # forearm normal, pointing away from the axis
LEAF = {n: (t, ln) for n, t, ln, _ in LEAVES}
LEAF_T, KNEE_L = LEAF["knee"]
ANKLE_L, (SIDE_T, SIDE_L) = LEAF["ankle"][1], LEAF["side"]
ARM_W, LEAF_W, ROD_Y, BAR_T = 18.0, 16.0, 11.0, 4.0
TOOL = 15.0                               # ankle plane to tool tip

# --- frame -----------------------------------------------------------------------------
SERVO_Y = -10.0                           # top of the servo's shaft boss, leg frame
DECK_Z, DECK_T, DECK_R = 7.0, 5.0, 60.0
TOP = DECK_Z + DECK_T
CROWN = Z_MID - TOOL - 1.0                # top of the nail
BASE_TOP, BASE_T, BASE_R = CROWN - 30.0, 6.0, 60.0    # 30 mm leaves room for a finger rest later
FOOT = (48.0, 24.0)                       # frame leg, in the frame of the arm beside it
INSERT_D, INSERT_L, M3_CLEAR = 4.0, 5.5, 3.4
POST_AZ = tuple(a + math.pi for a in AZIMUTHS)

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


class Part:
    """`add` solids, then `cut` solids, then `late` solids, as (solid, seg, legs). `seg` splits a flexing part into
    rigid links for the animation; solids tagged "leaf" are drawn bent there and only appear in
    the real part. legs: drawn in the leg frame and repeated for all three legs."""

    def __init__(self, name, color, mat, legs=False, dummy=False, bed=(0, 0, -1)):
        self.name, self.color, self.mat = name, color, mat
        self.legs, self.dummy, self.qty = legs, dummy, 3 if legs else 1
        self.add, self.cut, self.late = [], [], []
        self.bed = bed                    # the side that goes on the print bed (leg frame for leg parts)

    def plus(self, solid, seg="body", legs=None):
        self.add.append((solid, seg, self.legs if legs is None else legs))
        return self

    def plus_late(self, solid, seg="body", legs=None):
        self.late.append((solid, seg, self.legs if legs is None else legs))
        return self

    def minus(self, solid, seg="body", legs=None):
        self.cut.append((solid, seg, self.legs if legs is None else legs))
        return self


PARTS, SCREWS = [], []   # SCREWS: (leg-relative?, head position, direction, length, moves with)


def part(*a, **k):
    PARTS.append(Part(*a, **k))
    return PARTS[-1]


def screw(pos, direction, length, legs=False, link="fixed", home=None):
    SCREWS.append({"home": home or PARTS[-1].name,    # the part it is pushed through
                   "legs": legs, "pos": list(pos), "dir": list(direction), "len": length, "link": link})


def pad(u, w):
    x, _, z = fore_point(u, 0, w)
    return x, z


# --- star: three forearms and the tool platform. Prints flat as one piece ----------------
E, F = D.forearm, D.gap
K, KA, KS = KNEE_L/2, ANKLE_L/2, SIDE_L/2
W1 = LEAF_T/2                             # outer (bed) face of the forearms; leaves are centred on w = 0
W0 = W1 - BAR_T
TAB = 13.0                                # knee tab ends this far beyond the knee
TAB_T = 3.0
BAR_Y = ROD_Y + 2
FLOOR = Z_MID - W1                        # underside of the platform
FOLD = math.atan2(-FOREARM_DIR[1], -FOREARM_DIR[0])       # ankle fold, set once with heat
FOLD_R = KA / math.tan(FOLD/2)
FOLD_L = FOLD_R * FOLD                    # flat length of the ankle leaf
DISC_T = 0.8
BOLTS = [rot((18.0, 0, 0), az) for az in POST_AZ]         # tool cup to star


def spiral(p, z, inner=4.1):
    """Three-armed leaf spring: lets the tool move vertically and nothing else."""
    p.plus_late({"k": "ring", "r0": inner, "r1": 7.2, "z0": z, "z1": z + DISC_T}, "tool", False)
    for i in range(3):
        a = lambda w: [polar(6.8 + 6.1*t/16 + w, 120*i + 150*t/16) for t in range(17)]
        p.plus_late(flat(a(.8) + a(-.8)[::-1], z, z + DISC_T), "disc", False)


def make_star(p, folded):
    """folded: as assembled. Otherwise the flat print, with the bed at z = 0."""
    floor = FLOOR if folded else 0.0
    ankle_x = PLAT - KA + FOLD_L + E - KA                 # flat x of the point u = 0

    def box(u0, u1, v0, v1, w0, w1, seg):
        if folded:
            p.plus(fore(u0, u1, v0, v1, w0, w1), seg, True)
        else:
            p.plus(flat(rect(ankle_x - u1, ankle_x - u0, v0, v1), W1 - w1, W1 - w0), seg, True)

    corner = [rot((PLAT - KA, y, 0), az)[:2] for az in sorted(a % (2*math.pi) for a in AZIMUTHS) for y in (-16.5, 16.5)]
    p.plus(flat(corner, floor, floor + BAR_T), "platform", False)
    for x, y, _ in BOLTS:
        p.plus(cyl((x, y, floor), (0, 0, 1), 4.4, 8), "platform", False)
    p.minus(cyl((0, 0, floor - 1), (0, 0, 1), 12.2, 12), "platform", False)
    for x, y, _ in BOLTS:
        p.minus(cyl((x, y, floor + 9), (0, 0, -1), INSERT_D/2, 7.5), "platform", False)
    h = LEAF_W/2
    box(-TAB, -K, -h, h, W1 - TAB_T, W1, "arm")
    box(-K - .5, K + .5, -h, h, -W1, W1, "leaf")
    box(K, F - KS, -BAR_Y, BAR_Y, W0, W1, "bar_top")
    for v in (-ROD_Y, ROD_Y):
        box(F - KS - .5, F + KS + .5, v - SIDE_T/2, v + SIDE_T/2, W0, W1, "leaf")
        box(F + KS, E - F - KS, v - 2, v + 2, W0, W1, "rod_a" if v < 0 else "rod_b")
        box(E - F - KS - .5, E - F + KS + .5, v - SIDE_T/2, v + SIDE_T/2, W0, W1, "leaf")
    box(E - F + KS, E - KA, -BAR_Y, BAR_Y, W0, W1, "bar_bot")
    if folded:
        c, deg = (PLAT - KA, Z_MID + FOLD_R), math.degrees(FOLD)
        p.plus(side(arc(FOLD_R + W1, -90 - 3, -90 + deg + 3, c) + arc(FOLD_R - W1, -90 + deg + 3, -90 - 3, c),
                    -h, h), "leaf", True)
        p.minus(cyl(fore_point(-8.5, 0, 2), INWARD, M3_CLEAR/2, 7), "arm", True)
    else:
        p.plus(flat(rect(PLAT - KA - .5, PLAT - KA + FOLD_L + .5, -h, h), 0, LEAF_T), "leaf", True)
        p.minus(cyl((ankle_x + 8.5, 0, -1), (0, 0, 1), M3_CLEAR/2, 7), "arm", True)
    spiral(p, floor)


star = part("Star", YELLOW, "PETG")
make_star(star, True)
screw(fore_point(-8.5, 0, W1), INWARD, 8, True, "arm")

# --- arm: carries the supplied servo horn and the star's knee tab. Prints on its side ----
h = ARM_W/2
HUB_R = 7.5
arm = part("Arm", YELLOW, "PETG", legs=True, bed=(0, 1, 0))
pw = W1 - TAB_T
back = [pad(-K - .3, pw), pad(-TAB - .3, pw), pad(-TAB - .3, W1), pad(-TAB - 2.3, W1), pad(-TAB - 2.3, pw - 4)]
arm.plus(cyl((HIP, -h, 0), (0, 1, 0), HUB_R, ARM_W), "arm")
arm.plus(side(back + [(HIP + 1, HUB_R - .1), (HIP - 1, -HUB_R + 1), (HIP + 4, -HUB_R + 1.2), pad(-K - .3, pw - 5)], -h, h), "arm")
arm.minus(cyl(fore_point(-8.5, 0, pw + 1), INWARD, INSERT_D/2, INSERT_L + 2.5), "arm")
# pocket for a single-arm servo horn, open towards the servo; the horn points at the knee tab
ha = math.atan2(pad(-12.5, pw)[1], pad(-12.5, pw)[0] - HIP)
hx, hz = (math.cos(ha), 0, math.sin(ha)), (math.sin(ha), 0, -math.cos(ha))    # hx x hz = +y


def horn(gap, y0, y1):
    """Horn outline (blade), grown by gap."""
    pts = [(16, -2 - gap), (16.8 + gap, -1), (16.8 + gap, 1), (16, 2 + gap), (0, 2.9 + gap), (0, -2.9 - gap)]
    return prism(pts, (HIP, 0, 0), hx, hz, y1 - y0, y0)


BLADE = SERVO_Y + 4.2                     # outer face of the horn blade
arm.minus(horn(.15, -h - 1, BLADE), "arm")
arm.minus(cyl((HIP, -h - 1, 0), (0, 1, 0), 3.7, BLADE + h + 1), "arm")
arm.minus(cyl((HIP, -h, 0), (0, 1, 0), 3.0, ARM_W + 1), "arm")                # screwdriver reaches the horn screw
arm.minus(cyl((HIP + 12*hx[0], BLADE - 1, 12*hx[2]), (0, 1, 0), .8, 7), "arm")  # small screw through the horn

# --- 9 g servo stand-in (MG90S outline) and its horn -------------------------------------
def servo(p, to_world):
    """Local: shaft along +c from the origin at the boss top, body along -a."""
    p.plus(to_world(rect(-16.7, 6.1, -6.1, 6.1), -26.8, -4))
    p.plus(to_world(rect(-21.4, 10.8, -6.1, 6.1), -10.8, -8.3))
    p.plus(to_world([polar(5.9, i*20) for i in range(18)], -4, 0))
    p.plus(to_world([polar(2.3, i*30) for i in range(12)], 0, 2.4))


sv = part("Servo", SERVO, "bought", legs=True, dummy=True)
servo(sv, lambda pts, c0, c1: side([(HIP + a, b) for a, b in pts], SERVO_Y + c0, SERVO_Y + c1))
hn = part("Servo horn", WHITE, "bought", legs=True, dummy=True)
hn.plus(horn(0, BLADE - 1.5, BLADE), "arm")
hn.plus(cyl((HIP, SERVO_Y + .4, 0), (0, 1, 0), 3.5, BLADE - SERVO_Y - .4), "arm")
hn.minus(cyl((HIP, SERVO_Y - 1, 0), (0, 1, 0), 2.35, 3.6), "arm")

# --- frame: deck, servo mounts and three legs in one piece. Prints deck down ------------
fr = part("Frame", BLACK, "PLA", bed=(0, 0, 1))
fr.plus(cyl((0, 0, DECK_Z), (0, 0, 1), DECK_R, DECK_T))
fr.plus(cyl((0, 0, -6), (0, 0, 1), 20.5, DECK_Z - 5))
WALL1 = SERVO_Y - 8.3                     # servo tabs press on this plane from behind
SLOT = 14.3
fr.plus(side(rect(HIP - 23.5, HIP + 13, -9, DECK_Z + 1), WALL1, -SLOT), legs=True)
fr.plus(flat(rrect(FOOT[0] - 6, FOOT[0] + 6, FOOT[1] - 5, FOOT[1] + 5, 2.5), BASE_TOP, DECK_Z + 1), legs=True)
fr.minus(flat(rrect(HIP - 9.5, HIP + 40, -SLOT, SLOT, 3), DECK_Z - 1, TOP + 1), legs=True)
fr.minus(cyl((0, 0, -7), (0, 0, 1), 16.5, 25))
fr.minus(side(rect(HIP - 16.95, HIP + 6.35, -6.35, DECK_Z), WALL1 - 1, -SLOT + 1), legs=True)
for x in (HIP - 19.15, HIP + 8.55):
    fr.minus(cyl((x, WALL1 - 1, 0), (0, 1, 0), .8, 6), legs=True)
fr.minus(cyl((*FOOT, BASE_TOP - 1), (0, 0, 1), INSERT_D/2, 8), legs=True)
screw((*FOOT, BASE_TOP - 2.8), (0, 0, 1), 10, True, home="Base")

# --- Pico: on the deck, two small screws through its own mounting holes ------------------
PICO_AZ = POST_AZ[0]
pc, ps = rot((1, 0, 0), PICO_AZ), rot((0, 1, 0), PICO_AZ)
PICO_X = 41.7                             # centre radius


def pico(x0, x1, y0, y1, z0, z1):
    return prism(rect(PICO_X + x0, PICO_X + x1, y0, y1), (0, 0, z0), pc, ps, z1 - z0)


def pico_hole(x, y, z, r, h):
    return cyl(rot((PICO_X + x, y, z), PICO_AZ), (0, 0, 1), r, h)


pi = part("Pico", GREEN, "bought", dummy=True)
pi.plus(pico(-10.5, 10.5, -25.5, 25.5, TOP, TOP + 1))
pi.plus(pico(-4, 4, -8, 2, TOP + 1, TOP + 2))
pi.plus(pico(-4, 4, -27, -21.3, TOP + 1, TOP + 3.7))
for x in (-5.7, 5.7):
    pi.minus(pico_hole(x, 23.5, TOP - 1, 1.05, 3))
    fr.minus(pico_hole(x, 23.5, TOP - 4, .8, 5))

# --- base: a flat plate. Every nail holder uses the same two screws ----------------------
b = part("Base", BLACK, "PLA")
Z0 = BASE_TOP - BASE_T
WORK = [(-16.0, 0.0), (16.0, 0.0)]
b.plus(cyl((0, 0, Z0), (0, 0, 1), BASE_R, BASE_T))
for x, y in WORK:
    b.minus(cyl((x, y, Z0 - 1), (0, 0, 1), INSERT_D/2, BASE_T + 2))
b.minus(cyl((*FOOT, Z0 - 1), (0, 0, 1), M3_CLEAR/2, BASE_T + 2), legs=True)
b.minus(cyl((*FOOT, Z0 - 1), (0, 0, 1), 3.1, 4.2), legs=True)

# --- tool cup: second spiral spring, 15 mm above the star's, and the tool clamp ----------
CUP_Z, CUP_TOP = FLOOR + 8, FLOOR + 16
CLAMP_Z = FLOOR + 10.6                    # high enough for a hex key to pass between the rods
cu = part("Tool cup", RED, "PETG", bed=(0, 0, 1))
cu.plus({"k": "ring", "r0": 12.4, "r1": 14.4, "z0": FLOOR + BAR_T, "z1": CUP_TOP}, "platform")
for x, y, _ in BOLTS:
    cu.plus(cyl((x, y, CUP_Z), (0, 0, 1), 4.4, CUP_TOP - CUP_Z), "platform")
    cu.minus(cyl((x, y, CUP_Z - 1), (0, 0, 1), M3_CLEAR/2, 12), "platform")
    cu.minus(cyl((x, y, CUP_TOP - 3), (0, 0, 1), 3.1, 4), "platform")
    screw((x, y, CUP_TOP - 3), (0, 0, -1), 10, False, "platform")
for x, y, _ in BOLTS:                     # the star's insert bosses stand beside the cup wall
    cu.minus(cyl((x, y, FLOOR), (0, 0, 1), 4.6, 8), "platform")
spiral(cu, CUP_TOP - DISC_T)
cu.plus(cyl((0, 0, FLOOR + 1.0), (0, 0, 1), 7.2, 14.5), "tool")
lug = [(5, 14.4), (7, 14.4), (9.4, 12), (9.4, 7.4), (5, 7.4)]       # 45 deg slope, so it prints unsupported
cu.plus(prism([(-y, FLOOR + z) for y, z in lug], (0, 0, 0), (0, 1, 0), (0, 0, 1), 7.2, -3.6), "tool")
cu.minus(cyl((0, 0, FLOOR), (0, 0, 1), 4.1, 20), "tool")
cu.minus(cyl((0, 0, CLAMP_Z), rot((1, 0, 0), AZIMUTHS[0]), 1.35, 14), "tool")
cu.minus(cyl((0, -11, CLAMP_Z), (0, -1, 0), 3.8, 6), "platform")
screw((0, -4.1 - 8, CLAMP_Z), (0, 1, 0), 8, False, "tool")

# --- dotting tool ------------------------------------------------------------------------
TIP = Z_MID - TOOL
to = part("Dotting tool", STEEL, "bought", dummy=True)
to.plus(cyl((0, 0, TIP + 14), (0, 0, 1), 4.0, 72), "tool")
to.plus({"k": "cone", "o": [0, 0, TIP + 6], "r0": 1.0, "r1": 4.0, "h": 8.0}, "tool")
to.plus(cyl((0, 0, TIP + .9), (0, 0, 1), .45, 5.5), "tool")
to.plus({"k": "ball", "o": [0, 0, TIP + .6], "r": .6}, "tool")

# --- press-on tip holder -----------------------------------------------------------------
NAIL_R, NAIL_W, NAIL_L = 8.5, 12.4, 20.0
ax = CROWN - NAIL_R
ho = part("Tip holder", WHITE, "PLA")
ho.plus(flat(rrect(-22, 22, -11, 11, 4), BASE_TOP, BASE_TOP + 4))
ho.plus(side(arc(NAIL_R - .7, 0, 180, (0, ax), 6) + rect(-NAIL_R + .7, NAIL_R - .7, BASE_TOP + 3, 0)[:2], -11, 11))
for x, y in WORK:
    ho.minus(cyl((x, y, BASE_TOP - 1), (0, 0, 1), M3_CLEAR/2, 7))
    screw((x, y, BASE_TOP + 4), (0, 0, -1), 8)
nail = part("Press-on tip", SKIN, "bought", dummy=True)
half = math.degrees(math.asin(NAIL_W/2/NAIL_R))
nail.plus(side(arc(NAIL_R, 90 - half, 90 + half, (0, ax)) + arc(NAIL_R - .6, 90 + half, 90 - half, (0, ax)),
               -NAIL_L/2, NAIL_L/2))

# The star is drawn folded, so it is printed from a flat version.
FLAT = [Part("Star", YELLOW, "PETG")]
make_star(FLAT[0], False)
