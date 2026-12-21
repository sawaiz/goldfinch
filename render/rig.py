"""Pose goldfinch in Blender from tool positions, bending the flexures as they really move.

Rigid links come from cad/build/links (python3 cad/build.py --links). Each leaf is redrawn per
pose as a curve that leaves both of its clamps square, so hinges bend instead of pivoting.
"""
import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
import design as G  # noqa: E402

D, LINKS = G.D, ROOT / "cad" / "build" / "links"


def plane_rot(cx, cz, ang, tx=0.0, tz=0.0):
    """Turn by ang (x towards z) about (cx, cz) in the leg plane, then shift."""
    c, s = math.cos(ang), math.sin(ang)
    return Matrix(((c, 0, -s, cx - c*cx + s*cz + tx), (0, 1, 0, 0),
                   (s, 0, c, cz - s*cx - c*cz + tz), (0, 0, 0, 1)))


def frame(o, d):
    """Forearm frame: columns u (along), v (tangential), w (outward)."""
    return Matrix(((d[0], 0, -d[1], o[0]), (0, 1, 0, 0), (d[1], 0, d[0], o[1]), (0, 0, 0, 1)))


NEUTRAL = frame(G.KNEE, G.FOREARM_DIR)


class Leg:
    """Link transforms of one leg in its own frame, for ankle-plane centre p (world)."""

    def __init__(self, p, i):
        az = G.AZIMUTHS[i]
        self.theta = D.ik(p)[i]
        self.dt = self.theta - G.THETA
        x, y, z = D._leg_frame(p, az)
        fa = D.forearm_angle(p, self.theta, az)
        knee = (G.HIP + D.arm*math.cos(self.theta), -D.arm*math.sin(self.theta))
        self.F = frame(knee, (math.cos(fa), math.sin(fa)))
        al = math.asin(y / D.rod)
        du = D.rod * (math.cos(al) - 1)
        inv = NEUTRAL.inverted()
        m = {"arm": plane_rot(G.HIP, 0, -self.dt), "fixed": Matrix(), "bar_top": self.F @ inv,
             "bar_bot": self.F @ Matrix.Translation((du, y, 0)) @ inv,
             "platform": Matrix.Translation((x, y, z - G.Z_MID))}
        for name, v in (("rod_a", -G.ROD_Y), ("rod_b", G.ROD_Y)):
            piv = Matrix.Translation((D.gap, v, 0))
            m[name] = self.F @ piv @ Matrix.Rotation(al, 4, "Z") @ piv.inverted() @ inv
        self.m, self.al, self.y, self.du = m, al, y, du


def bent(a, ta, b, tb, half, n=14, root=0.6):
    """2-D outline of a leaf from a to b, square to both clamps, with flared roots."""
    ln = (Vector(b) - Vector(a)).length
    a, b, ta, tb = Vector(a), Vector(b), Vector(ta).normalized()*ln, Vector(tb).normalized()*ln
    left, right = [], []
    for i in range(n + 1):
        s = i / n
        s = s if 0 < i < n else s
        p = (2*s**3-3*s*s+1)*a + (s**3-2*s*s+s)*ta + (3*s*s-2*s**3)*b + (s**3-s*s)*tb
        t = (6*s*s-6*s)*a + (3*s*s-4*s+1)*ta + (6*s-6*s*s)*b + (3*s*s-2*s)*tb
        nrm = Vector((-t.y, t.x)).normalized()
        w = half + max(0, root - min(s, 1 - s)*ln)
        left.append(p + nrm*w)
        right.append(p - nrm*w)
    return left, right


def ribbon(left, right, lift):
    """Closed mesh of a strip outline (two equal-length edges) between lift(p, 0) and lift(p, 1)."""
    n, v, f = len(left), [], []
    for l, r in zip(left, right):
        v += [lift(l, 0), lift(l, 1), lift(r, 1), lift(r, 0)]
    for i in range(n - 1):
        a, b = 4*i, 4*i + 4
        f += [(a+j, a+(j+1) % 4, b+(j+1) % 4, b+j) for j in range(4)]
    f += [(3, 2, 1, 0), (4*n-4, 4*n-3, 4*n-2, 4*n-1)]
    return v, f


def leaves(leg):
    """(name, colour part, verts, faces) for every leaf of a leg, in the leg frame."""
    out, h, m, d = [], G.LEAF_W/2, leg.m, G.FOREARM_DIR
    xz = lambda mat, p: (lambda q: (q.x, q.z))(mat @ Vector((p[0], 0, p[1])))
    dxz = lambda mat, q: (lambda q: (q.x, q.z))(mat.to_3x3() @ Vector((q[0], 0, q[1])))
    pt = lambda u: (lambda q: (q[0], q[2]))(G.fore_point(u, 0, 0))
    out.append(("knee", "Star", *ribbon(
        *bent(xz(m["arm"], pt(-G.K)), dxz(m["arm"], d), xz(m["bar_top"], pt(G.K)), dxz(m["bar_top"], d), G.LEAF_T/2, root=0),
        lambda p, e: (p.x, (-h, h)[e], p.y))))
    out.append(("ankle", "Star", *ribbon(
        *bent(xz(m["bar_bot"], pt(G.E - G.KA)), dxz(m["bar_bot"], d), xz(m["platform"], (G.PLAT - G.KA, G.Z_MID)),
              (-1, 0), G.LEAF_T/2, root=0),
        lambda p, e: (p.x, (-h, h)[e] + leg.y, p.y))))
    lift = lambda p, e: tuple(leg.F @ Vector((p.x, p.y, (G.W0, G.W1)[e])))
    c, s, k = math.cos(leg.al), math.sin(leg.al), G.KS
    for v in (-G.ROD_Y, G.ROD_Y):
        g, r = D.gap, D.rod
        out.append((f"side{v}", "Star", *ribbon(*bent((g-k, v), (1, 0), (g + k*c, v + k*s), (c, s),
                                                       G.SIDE_T/2, root=0), lift)))
        e = (g + r*c, v + r*s)
        out.append((f"side{v}b", "Star", *ribbon(*bent((e[0] - k*c, e[1] - k*s), (c, s), (e[0] + k, e[1]), (1, 0),
                                                        G.SIDE_T/2, root=0), lift)))
    return out


def screw_mesh(length):
    """M3 socket head cap screw: head base at the origin, shank along -z."""
    v, f, n = [], [], 24
    rings = [(1.5, -length), (1.5, 0), (2.75, 0), (2.75, 2.7), (2.5, 3.0), (1.45, 3.0), (1.45, 1.4)]
    for r, z in rings:
        for i in range(n):
            a = 2*math.pi*(i + .5)/n
            rr = r
            if r == 1.45:                 # hex socket
                rr = 1.25 / math.cos((a % (math.pi/3)) - math.pi/6)
            v.append((rr*math.cos(a), rr*math.sin(a), z))
    for k in range(len(rings) - 1):
        f += [(k*n+i, k*n+(i+1) % n, (k+1)*n+(i+1) % n, (k+1)*n+i) for i in range(n)]
    f += [tuple(range(n))[::-1], tuple(range((len(rings)-1)*n, len(rings)*n))]
    return v, f


def smooth(me, weld=False):
    """Smooth shading that keeps edges sharper than 30 degrees."""
    if weld:
        bm = bmesh.new()
        bm.from_mesh(me)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
        bm.to_mesh(me)
        bm.free()
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(30))


class Rig:
    """Blender objects for the whole machine. pose() moves them; `explode` offsets are optional."""

    def __init__(self, material=lambda part, color, mat: None):
        meta = json.loads((LINKS / "links.json").read_text())
        self.items, self.soft, self.disc = [], {}, {}
        self.mat = material
        self.color = {}
        for m in meta["links"]:
            self.color.setdefault(m["part"], (m["color"], m["mat"]))
            before = set(bpy.data.objects)
            bpy.ops.wm.stl_import(filepath=str(LINKS / m["file"]))
            ob = (set(bpy.data.objects) - before).pop()
            self._dress(ob, m["part"])
            link = "fixed" if m["link"] == "body" else m["link"]
            for i in (range(3) if m["legs"] else (None,)):
                o = ob if not i else ob.copy()
                if i:
                    bpy.context.collection.objects.link(o)
                o.name = f"{m['part']}|{link}|{'' if i is None else i}"
                self.items.append((o, m["part"], link, i, Matrix()))
                if link == "disc":
                    self.disc[o.name] = [tuple(v.co) for v in o.data.vertices]
        meshes = {}
        for n, s in enumerate(meta["screws"]):
            if s["len"] not in meshes:
                me = bpy.data.meshes.new(f"M3x{s['len']}")
                me.from_pydata(screw_mesh(s["len"])[0], [], screw_mesh(s["len"])[1])
                me.materials.append(self.mat("Screw", G.STEEL, "steel"))
                meshes[s["len"]] = me
            q = (-Vector(s["dir"])).to_track_quat("Z", "Y").to_matrix().to_4x4()
            local = Matrix.Translation(s["pos"]) @ q
            for i in (range(3) if s["legs"] else (None,)):
                o = bpy.data.objects.new(f"Screw|{s['link']}|{'' if i is None else i}|{n}", meshes[s["len"]])
                bpy.context.collection.objects.link(o)
                o["home"] = s["home"]
                self.items.append((o, "Screw", s["link"], i, local))
        for me in meshes.values():
            smooth(me)

    def _dress(self, ob, part):
        smooth(ob.data, weld=True)
        ob.data.materials.clear()
        ob.data.materials.append(self.mat(part, *self.color[part]))

    def pose(self, tip, press=0.0, explode=None, pull=0.0):
        """tip: tool tip (world). press: spring travel, mm. pull: screws backed out, mm."""
        p = (tip[0], tip[1], tip[2] + G.TOOL - press)
        legs = [Leg(p, i) for i in range(3)]
        shift = Matrix.Translation((p[0], p[1], p[2] - G.Z_MID))
        world = {"fixed": Matrix(), "platform": shift, "disc": shift,
                 "tool": Matrix.Translation((0, 0, press)) @ shift}
        off = explode or (lambda part, leg: Vector((0, 0, 0)))
        for o, part, link, i, local in self.items:
            if i is None:
                m = world[link]
            else:
                m = Matrix.Rotation(G.AZIMUTHS[i], 4, "Z") @ legs[i].m[link]
            home = o.get("home", part)
            o.matrix_world = Matrix.Translation(off(home, i)) @ m @ local
            if part == "Screw":
                o.matrix_world = o.matrix_world @ Matrix.Translation((0, 0, pull))
        for name, verts in self.disc.items():
            o = bpy.data.objects[name]
            for v, c in zip(o.data.vertices, verts):
                s = max(0.0, min(1.0, (12.4 - math.hypot(c[0], c[1])) / 5.2))
                v.co.z = c[2] + press * (3*s*s - 2*s**3)
            o.data.update()
        for i, leg in enumerate(legs):
            for name, part, v, f in leaves(leg):
                key = f"{part}|{name}|{i}"
                me = bpy.data.meshes.new(key)
                me.from_pydata(v, [], f)
                me.materials.append(self.mat(part, *self.color[part]))
                smooth(me)
                o = self.soft.get(key)
                if o is None:
                    o = self.soft[key] = bpy.data.objects.new(key, me)
                    bpy.context.collection.objects.link(o)
                else:
                    old, o.data = o.data, me
                    bpy.data.meshes.remove(old)
                o.matrix_world = Matrix.Translation(off(part, i)) @ Matrix.Rotation(G.AZIMUTHS[i], 4, "Z")
        return legs
