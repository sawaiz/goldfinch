"""Render goldfinch in Blender.

    blender -b --factory-startup -P render/scene.py -- --shot hero --out render/out/hero.png
    blender -b --factory-startup -P render/scene.py -- --shot loop --out render/out/loop/ --frames 0-95

Shots: hero, exploded, closeup, loop, flat (the star as it comes off the printer). Needs cad/build/links (python3 cad/build.py --links).
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rig import G, Rig  # noqa: E402

FPS = 24
ap = argparse.ArgumentParser()
ap.add_argument("--shot", choices=("hero", "exploded", "closeup", "loop", "flat"), required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--samples", type=int, default=128)
ap.add_argument("--scale", type=int, default=100, help="percent of full size")
ap.add_argument("--frames", default="", help="loop only: first-last")
ap.add_argument("--step", type=int, default=1)
ap.add_argument("--gpu", action="store_true")
arg = ap.parse_args(sys.argv[sys.argv.index("--") + 1:])

bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete()
scene = bpy.context.scene


def linear(hexcol):
    c = [int(hexcol[i:i+2], 16)/255 for i in (1, 3, 5)]
    return [x/12.92 if x <= .04045 else ((x + .055)/1.055)**2.4 for x in c] + [1]


def material(name, color, rough=.42, metal=0.0, bevel=.25, coat=0.0, sss=0.0):
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    n, link = m.node_tree.nodes, m.node_tree.links
    b = n["Principled BSDF"]
    b.inputs["Base Color"].default_value = linear(color)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Coat Weight"].default_value = coat
    b.inputs["Subsurface Weight"].default_value = sss
    b.inputs["Subsurface Radius"].default_value = (2, 1, .6)
    if bevel:
        e = n.new("ShaderNodeBevel")
        e.samples = 4
        e.inputs["Radius"].default_value = bevel
        link.new(e.outputs["Normal"], b.inputs["Normal"])
    return m


def dress(part, color, mat):
    if mat == "steel" or part == "Dotting tool":
        return material("steel", G.STEEL, .28, 1.0)
    if part == "Press-on tip":
        return material("nail", "#f0c9bd", .16, coat=1.0, bevel=0)
    if part == "Servo":
        return material("servo", G.SERVO, .3)
    return material(f"{color}", color, .5 if color == G.BLACK else .42, bevel=.12 if part == "Star" else .3)


rig = Rig(dress)
TIP0 = Vector((0, 0, G.TIP))

# --- nail art ------------------------------------------------------------------------------
GEL_Y, GEL_R, GEL_W = "#f6b80c", "#c8202c", "#fbfaf6"
DOTS = [(1.9*math.cos(a), 2.2 + 1.9*math.sin(a), .95, GEL_Y) for a in (math.radians(90 + 72*k) for k in range(5))]
DOTS += [(0, 2.2, .8, GEL_R), (-2.9, -1.6, .7, GEL_W), (-1.0, -2.5, .7, GEL_W), (1.0, -3.3, .7, GEL_W), (2.9, -4.2, .7, GEL_W)]


def on_nail(x, y):
    return Vector((x, y, G.ax + math.sqrt(G.NAIL_R**2 - x*x)))


dots = []
for x, y, r, col in DOTS:
    bpy.ops.mesh.primitive_uv_sphere_add(segments=32, ring_count=16)
    d = bpy.context.object
    bpy.ops.object.shade_smooth()
    d.data.materials.append(material("gel " + col, col, .08, coat=1.0, bevel=0))
    d.location = on_nail(x, y)
    d.rotation_euler = (0, math.asin(x/G.NAIL_R), 0)
    dots.append((d, r))


def show_dots(sizes):
    for (d, r), s in zip(dots, sizes):
        d.hide_render = s <= 0
        d.scale = (r*max(s, .01), r*max(s, .01), .32*r*max(s, .01))


# --- light, floor, camera --------------------------------------------------------------------
def area(loc, target, size, power, color=(1, 1, 1)):
    bpy.ops.object.light_add(type="AREA", location=loc)
    o = bpy.context.object
    o.data.size, o.data.energy, o.data.color = size, power, color
    o.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()


def camera(loc, target, lens, fstop=None, focus=None):
    bpy.ops.object.camera_add(location=loc)
    c = bpy.context.object
    c.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    c.data.lens, c.data.clip_end = lens, 5000
    if fstop:
        c.data.dof.use_dof = True
        c.data.dof.aperture_fstop = fstop
        c.data.dof.focus_distance = (Vector(focus or target) - Vector(loc)).length
    scene.camera = c
    return c


def stage(floor):
    """Paper sweep: flat floor that curves up into the background."""
    prof = [(-900, 0), (350, 0)] + [(350 + 260*math.sin(a), 260 - 260*math.cos(a)) for a in (math.radians(6*k) for k in range(1, 16))] + [(610, 1500)]
    v, f = [], []
    for y, z in prof:
        v += [(-2500, y, floor + z), (2500, y, floor + z)]
    f = [(2*i, 2*i+1, 2*i+3, 2*i+2) for i in range(len(prof) - 1)]
    me = bpy.data.meshes.new("sweep")
    me.from_pydata(v, [], f)
    me.shade_smooth()
    me.materials.append(material("paper", "#dfe3e4", .9, bevel=0))
    bpy.context.collection.objects.link(bpy.data.objects.new("sweep", me))


scene.world = scene.world or bpy.data.worlds.new("world")
scene.world.use_nodes = True
bg = scene.world.node_tree.nodes.get("Background") or scene.world.node_tree.nodes.new("ShaderNodeBackground")
bg.inputs[0].default_value, bg.inputs[1].default_value = (.85, .9, 1, 1), .35
area((-330, -300, 380), (0, 0, -40), 260, 6.5e6*.55, (1, .97, .92))
area((380, -160, 200), (0, 0, -40), 200, 6.5e6*.2, (.9, .95, 1))
area((60, 330, 330), (0, 0, -30), 180, 6.5e6*.28)

r = scene.render
r.engine = "CYCLES"
r.resolution_x, r.resolution_y, r.resolution_percentage = 1920, 1200, arg.scale
r.film_transparent = False
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
cy = scene.cycles
cy.samples, cy.use_denoising, cy.max_bounces = arg.samples, True, 8
cy.use_adaptive_sampling = True
cy.denoising_use_gpu = True
r.use_persistent_data = True
if arg.gpu:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    prefs.get_devices()
    for d in prefs.devices:
        d.use = d.type == "OPTIX"
    cy.device = "GPU"
    print("[scene] GPU:", [d.name for d in prefs.devices if d.use])


def ease(t):
    t = max(0.0, min(1.0, t))
    return t*t*t*(t*(6*t - 15) + 10)


# --- shots -----------------------------------------------------------------------------------
def still(path):
    r.filepath = str(Path(path).resolve())
    bpy.ops.render.render(write_still=True)


HOP, DIP, HOLD, HOVER = 9, 6, 3, 3.2        # frames, frames, frames, mm


def timeline():
    """[(frames, from, to, press0, press1, kind, dot index)] for one loop, starting and ending at home."""
    home, segs, here = TIP0 + Vector((0, 0, 4)), [], TIP0 + Vector((0, 0, 4))
    for i, (x, y, _, _) in enumerate(DOTS):
        p = on_nail(x, y)
        up = p + Vector((0, 0, HOVER))
        segs += [(HOP, here, up, 0, 0, "move", i), (DIP, up, p, 0, .3, "down", i), (HOLD, p, p, .3, .3, "hold", i),
                 (DIP, p, up, .3, 0, "up", i)]
        here = up
    return segs + [(2*HOP, here, home, 0, 0, "move", len(DOTS)), (24, home, home, 0, 0, "clear", len(DOTS))]


SEGS = timeline()
TOTAL = sum(s[0] for s in SEGS)


def pose_at(frame):
    t = frame % TOTAL
    for n, a, b, p0, p1, kind, i in SEGS:
        if t < n:
            break
        t -= n
    e = ease(t/n)
    tip = a.lerp(b, e)
    if kind == "move" and i and i < len(DOTS):
        tip.z += 1.2*math.sin(math.pi*e)
    rig.pose(tip, press=p0 + (p1 - p0)*e)
    done = [1.0 if k < i or (k == i and kind == "up") else 0.0 for k in range(len(DOTS))]
    if kind == "hold":
        done[i] = .6 + .4*t/n
    if kind == "clear" and t > 12:                       # wipe the nail so the loop closes
        done = [1 - ease((t - 12)/11)]*len(DOTS)
    show_dots(done)


if arg.shot == "hero":
    stage(G.Z0)
    x, y, _, _ = DOTS[7]
    rig.pose(on_nail(x, y) + Vector((0, 0, 1.2)))
    show_dots([1]*7 + [0]*3)
    camera((-235, -366, 66), (2, 0, -44), 58, 5.6, (0, -20, -45))
    still(arg.out)
elif arg.shot == "closeup":
    stage(G.Z0)
    x, y, _, _ = DOTS[8]
    rig.pose(on_nail(x, y), press=.3)
    show_dots([1]*9 + [0])
    camera((-130, -170, 2), (0, -14, -31), 62, 5.6, (-6, -34, -34))
    still(arg.out)
elif arg.shot == "exploded":
    stage(-160)
    lift = {"Base": -44, "Tip holder": -28, "Press-on tip": -14, "Star": -4, "Tool cup": 24, "Frame": 128, "Pico": 146,
            "Dotting tool": 74}
    out = {"Arm": (14, 0, 34), "Servo horn": (14, -20, 40), "Servo": (14, -34, 62)}       # radial, tangential, up

    def explode(part, leg):
        if part in out:
            a, t, up = out[part]
            return Vector((*G.rot((a, t, 0), G.AZIMUTHS[leg])[:2], up))
        return Vector((0, 0, lift.get(part, 0)))
    rig.pose(TIP0, explode=explode, pull=13)
    show_dots([0]*len(DOTS))
    camera((-300, -520, 120), (0, 0, 8), 62)
    r.resolution_x, r.resolution_y = 1500, 1700
    still(arg.out)
elif arg.shot == "flat":
    from rig import ROOT, smooth  # noqa: E402
    for o in list(bpy.data.objects):
        if o.type == "MESH":
            bpy.data.objects.remove(o)
    bpy.ops.wm.stl_import(filepath=str(ROOT / "cad" / "stl" / "star.stl"))
    star = bpy.context.selected_objects[0]
    smooth(star.data, weld=True)
    star.data.materials.append(dress("Star", G.YELLOW, "PETG"))
    star.location.z = G.Z0
    stage(G.Z0)
    camera((-45, -205, G.Z0 + 240), (0, -13, G.Z0), 46)
    r.resolution_x, r.resolution_y = 1600, 1100
    still(arg.out)
else:
    stage(G.Z0)
    camera((-178, -306, 30), (1, 0, -46), 58, 5.6, (0, -20, -48))
    r.resolution_x, r.resolution_y = 1280, 800
    first, last = map(int, arg.frames.split("-")) if arg.frames else (0, TOTAL - 1)
    print(f"[scene] loop is {TOTAL} frames, {TOTAL/FPS:.1f} s")
    for fr in range(first, min(last, TOTAL - 1) + 1, arg.step):
        pose_at(fr)
        still(Path(arg.out) / f"{fr:04d}.png")
        print(f"[scene] frame {fr} done", flush=True)
