"""Moving-clearance check: no two links may touch, up to 0.5 mm beyond the work area.

    blender -b --factory-startup -P render/clearance.py -- 0/4     (run 0/4 .. 3/4 side by side)
"""
import math
import sys
from pathlib import Path

import bpy
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rig import G, Rig  # noqa: E402

part, parts = map(int, sys.argv[-1].split("/"))
bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete()
rig = Rig()
mid = G.Z_MID - G.TOOL
poses = [((r*math.cos(a), r*math.sin(a), mid + dz), 0.0) for dz in (-5.5, 0, 5.5) for r in (5, 10.5)
         for a in (math.radians(15*k) for k in range(24))]
poses += [((0, 0, mid + dz), 0.0) for dz in (-5, 0, 5, 8)]
poses += [((0, 0, mid + 8), k/12) for k in range(13)]                          # palette swinging in
poses += [((x, y, G.PZ0 + 1.6), 1.0) for x, y in G.WELLS] + [((x, y, mid + 8), 1.0) for x, y in G.WELLS]
geo = {}
for o, *_ in rig.items:
    if o.data.name not in geo:
        o.data.calc_loop_triangles()
        geo[o.data.name] = ([v.co.copy() for v in o.data.vertices], [tuple(t.vertices) for t in o.data.loop_triangles])
TOOL_WORK = {"Press-on tip", "Tip holder"}        # the tool is meant to reach these
hits, tested = {}, 0
for n, (tip, pal) in enumerate(poses):
    if n % parts != part:
        continue
    rig.pose(tip, pal)
    trees = []
    for o, name, link, i, _ in rig.items:
        v, f = geo[o.data.name]
        w = [o.matrix_world @ c for c in v]
        lo = [min(c[k] for c in w) for k in range(3)]
        hi = [max(c[k] for c in w) for k in range(3)]
        link = "arm" if link == "strap_block" else link      # bolted to the arm
        group = "fixed" if link == "fixed" else "platform" if link in ("platform", "disc") else (link, i)
        trees.append((o.name, name, group, lo, hi, w, f, []))
    for a in range(len(trees)):
        for b in range(a + 1, len(trees)):
            A, B = trees[a], trees[b]
            if A[2] == B[2] or any(A[3][k] > B[4][k] or B[3][k] > A[4][k] for k in range(3)):
                continue
            if {A[1], B[1]} & TOOL_WORK and "Dotting tool" in (A[1], B[1]):
                continue
            if {A[1], B[1]} & {"Spring disc lower", "Spring disc upper"} and ("tool", None) in (A[2], B[2]):
                continue                                 # hub clamped to the carrier on purpose
            for t in (A, B):
                if not t[7]:
                    t[7].append(BVHTree.FromPolygons(t[5], t[6]))
            tested += 1
            if A[7][0].overlap(B[7][0]):
                hits.setdefault((A[0], B[0]), []).append((tip, pal))
for pair, where in sorted(hits.items()):
    t, pal = where[0]
    print(f"[clear] HIT {pair[0]} x {pair[1]}: {len(where)} poses, first tip={[round(c, 1) for c in t]} palette={pal:.2f}")
print(f"[clear] part {part}/{parts}: {len(poses)} poses in all, {tested} close pairs tested, {len(hits)} colliding pairs")
