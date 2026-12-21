#!/usr/bin/env python3
"""Rotary-delta kinematics and precision budget for goldfinch. Standard library only.

Frame: millimetres, z up, origin at the centre of the hip-hinge plane. The tool hangs
below, so z is negative. Leg i sits at azimuth 0/120/240 deg. Arm angle theta is
measured down from horizontal, with the arm pointing outward.

    python3 sim/delta.py            budget for the baseline geometry
    python3 sim/delta.py --search   grid search that produced the baseline
"""
import argparse
import itertools
import math
from dataclasses import dataclass

AZIMUTHS = tuple(math.radians(a) for a in (0, 120, 240))


@dataclass(frozen=True)
class Delta:
    offset: float   # hip radius minus platform (ankle) radius
    arm: float      # hip hinge to knee hinge
    forearm: float  # knee hinge to ankle hinge

    def _leg_frame(self, p, az):
        x, y, z = p
        c, s = math.cos(az), math.sin(az)
        return x * c + y * s, -x * s + y * c, z

    def ik(self, p):
        """Arm angles (rad) for tool point p, or None if out of reach."""
        out = []
        for az in AZIMUTHS:
            x, y, z = self._leg_frame(p, az)
            e = x - self.offset
            # e*cos(t) - z*sin(t) = k
            k = (e*e + y*y + z*z + self.arm**2 - self.forearm**2) / (2 * self.arm)
            r = math.hypot(e, z)
            if abs(k) > r:
                return None
            # knee-outward branch
            out.append(math.atan2(-z, e) - math.acos(k / r))
        return tuple(out)

    def knee(self, theta, az):
        rad = self.offset + self.arm * math.cos(theta)
        return rad * math.cos(az), rad * math.sin(az), -self.arm * math.sin(theta)

    def _rows(self, p, thetas):
        """Rows a (3x3) and b (3) of a.dp = b*dtheta."""
        a, b = [], []
        for t, az in zip(thetas, AZIMUTHS):
            u = [pi - ki for pi, ki in zip(p, self.knee(t, az))]
            dk = (-self.arm * math.sin(t) * math.cos(az),
                  -self.arm * math.sin(t) * math.sin(az),
                  -self.arm * math.cos(t))
            a.append(u)
            b.append(sum(ui * di for ui, di in zip(u, dk)))
        return a, b

    def fk(self, thetas, guess=None):
        """Tool point for the given arm angles, by Newton iteration."""
        p = list(guess or (0.0, 0.0, -self.forearm))
        for _ in range(50):
            res = [(self.forearm**2 - sum((pi - ki)**2 for pi, ki in
                    zip(p, self.knee(t, az)))) / 2 for t, az in zip(thetas, AZIMUTHS)]
            a, _b = self._rows(p, thetas)
            step = solve3(a, res)
            p = [pi + si for pi, si in zip(p, step)]
            if max(map(abs, step)) < 1e-10:
                return tuple(p)
        raise ValueError("forward kinematics did not converge")

    def jacobian(self, p):
        """d(tool mm)/d(arm rad): 3 columns, one per arm."""
        a, b = self._rows(p, self.ik(p))
        return [solve3(a, [b[i] if j == i else 0.0 for j in range(3)]) for i in range(3)]


def det3(m):
    return (m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1])
            - m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0])
            + m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0]))


def solve3(a, b):
    d = det3(a)
    if abs(d) < 1e-12:
        raise ValueError("singular pose")
    return [det3([[b[r] if c == i else a[r][c] for c in range(3)] for r in range(3)]) / d
            for i in range(3)]


def workspace(z_mid, dia=20.0, height=10.0):
    """Sample points filling the cylinder the tool must reach."""
    pts = []
    for z in (z_mid - height/2, z_mid, z_mid + height/2):
        pts.append((0.0, 0.0, z))
        for r in (dia/4, dia/2):
            pts += [(r*math.cos(a), r*math.sin(a), z)
                    for a in (math.radians(d) for d in range(0, 360, 15))]
    return pts


def analyse(robot, z_mid, dia=20.0, height=10.0):
    """Hinge swings and worst-case error gain over the workspace, or None."""
    thetas, knees, sides, gain_xy, gain_z = [], [], [], 0.0, 0.0
    for p in workspace(z_mid, dia, height):
        ts = robot.ik(p)
        if ts is None:
            return None
        thetas += ts
        for t, az in zip(ts, AZIMUTHS):
            x, y, z = robot._leg_frame(p, az)
            fx = robot.offset + robot.arm*math.cos(t) - x
            fz = -robot.arm*math.sin(t) - z
            knees.append(math.atan2(fz, fx) + t)
            sides.append(abs(math.asin(y / robot.forearm)))
        j = robot.jacobian(p)
        for s in itertools.product((-1, 1), repeat=3):
            d = [sum(s[i]*j[i][k] for i in range(3)) for k in range(3)]
            gain_xy = max(gain_xy, math.hypot(d[0], d[1]))
            gain_z = max(gain_z, abs(d[2]))
    deg = math.degrees
    return {"theta_min": deg(min(thetas)), "theta_max": deg(max(thetas)),
            "hip_swing": deg(max(thetas) - min(thetas)),
            "knee_swing": deg(max(knees) - min(knees)), "side": deg(max(sides)),
            # mm of tool error if every arm is wrong by 1 deg in the worst direction
            "xy_per_deg": gain_xy * math.pi/180, "z_per_deg": gain_z * math.pi/180}


def hinge_strain(thickness, length, swing_deg):
    """Outer-fibre strain of a leaf bent +/- swing/2 from its printed shape."""
    return thickness * math.radians(swing_deg / 2) / (2 * length)


BASELINE, BASELINE_Z = Delta(offset=20, arm=40, forearm=80), -80.0
SERVO_TRAVEL = 150.0  # usable degrees, staying off the end stops


def report(robot=BASELINE, z=BASELINE_Z):
    a = analyse(robot, z)
    ratio = SERVO_TRAVEL / a["hip_swing"]
    print(robot, f"z_mid={z}")
    for k, v in a.items():
        print(f"  {k:11s} {v:7.2f}")
    print(f"  best reduction for {SERVO_TRAVEL:.0f} deg of servo travel: {ratio:.1f}:1")
    print("\n  effective servo error -> worst-case tool error (mm)")
    print("  servo deg   direct XY   direct Z   reduced XY   reduced Z")
    for e in (2.0, 1.0, 0.5, 0.25):
        print(f"  {e:9.2f}{e*a['xy_per_deg']:12.2f}{e*a['z_per_deg']:11.2f}"
              f"{e*a['xy_per_deg']/ratio:13.3f}{e*a['z_per_deg']/ratio:12.3f}")
    print("\n  hinge strain at 0.4 mm thick (hip / knee)")
    for length in (3, 5, 8):
        print(f"  {length} mm long: {100*hinge_strain(.4, length, a['hip_swing']):.2f} % / "
              f"{100*hinge_strain(.4, length, a['knee_swing']):.2f} %")


def search():
    rows = []
    for off, arm, fore in itertools.product((5, 10, 15, 20, 25), (20, 25, 30, 35, 40),
                                             (45, 50, 60, 70, 80)):
        for z in range(-100, -25, 5):
            r = Delta(off, arm, fore)
            a = analyse(r, z)
            if a and a["theta_min"] > -45 and a["theta_max"] < 80:
                # Error left after a reduction that uses the whole servo stroke. Scoring XY
                # alone picks near-singular poses with terrible Z, so score both.
                gain = math.hypot(a["xy_per_deg"], a["z_per_deg"])
                rows.append((gain*a["hip_swing"]/SERVO_TRAVEL, off, arm, fore, z, a))
    rows.sort(key=lambda r: r[0])
    print("score  XY     Z   (mm per servo deg) | offset arm forearm z | hip knee side (deg)")
    for e, off, arm, fore, z, a in rows[:20]:
        k = a["hip_swing"] / SERVO_TRAVEL
        print(f"{e:.3f} {a['xy_per_deg']*k:.3f} {a['z_per_deg']*k:.3f} | {off} {arm} {fore} {z}"
              f" | {a['hip_swing']:.0f} {a['knee_swing']:.0f} {a['side']:.0f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--search", action="store_true")
    search() if ap.parse_args().search else report()
