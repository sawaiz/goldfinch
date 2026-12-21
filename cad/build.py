#!/usr/bin/env python3
"""Build goldfinch in SolidCraft from design.py.

    python3 cad/build.py            goldfinch.sc, goldfinch.step, stl/ (printed parts, laid on the bed)
    python3 cad/build.py --links    also build/links: rigid links for the animation and checks
"""
import argparse
import json
import math
import os
import struct
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import design as G

HERE = Path(__file__).resolve().parent
CLI = os.environ.get("SOLIDCRAFT_CLI", "/Applications/SolidCraft.app/Contents/MacOS/solidcraft-cli")


def r(v):
    return [round(x, 6) for x in v]


def solid(s, name, op, body):
    """SolidCraft commands for one solid. op: new, join or cut, on `body`."""
    tail = {"operation": op, "name": name}
    tail.update({"body_name": body} if op == "new" else {"targets": [body]})
    k = s["k"]
    if k == "cyl":
        return [("solid.cylinder", {"radius": s["r"], "height": s["h"], "base": r(s["o"]), "axis": r(s["a"]), **tail})]
    if k == "cone":
        return [("solid.cone", {"radius": s["r0"], "top_radius": s["r1"], "height": s["h"], "base": r(s["o"]), **tail})]
    if k == "ball":
        return [("solid.sphere", {"radius": s["r"], "center": r(s["o"]), **tail})]
    if k == "ring":
        return [("sketch.create", {"plane": {"origin": [0, 0, s["z0"]], "x_dir": [1, 0, 0], "y_dir": [0, 1, 0]}, "name": name + " sketch"}),
                ("sketch.circle.center", {"center": [0, 0], "radius": s["r0"]}),
                ("sketch.circle.center", {"center": [0, 0], "radius": s["r1"]}),
                ("sketch.finish", {}),
                ("solid.extrude", {"distance": s["z1"] - s["z0"], "profiles": [{"point": [(s["r0"] + s["r1"])/2, 0]}], **tail})]
    if k == "loft":
        out = []
        for key, z in (("lo", s["z0"]), ("hi", s["z1"])):
            out += [("sketch.create", {"plane": {"origin": [0, 0, z], "x_dir": [1, 0, 0], "y_dir": [0, 1, 0]}, "name": f"{name} {key}"}),
                    ("sketch.line", {"points": [r(p) for p in s[key]], "closed": True}), ("sketch.finish", {})]
        return out + [("solid.loft", {"sections": [{"sketch": f"{name} lo"}, {"sketch": f"{name} hi"}], **tail})]
    return [("sketch.create", {"plane": {"origin": r(s["o"]), "x_dir": r(s["x"]), "y_dir": r(s["y"])}, "name": name + " sketch"}),
            ("sketch.line", {"points": [r(p) for p in s["pts"]], "closed": True}),
            ("sketch.finish", {}), ("solid.extrude", {"distance": s["h"], **tail})]


def turned(s, az):
    s = dict(s)
    for key in ("o", "x", "y", "a"):
        if key in s:
            s[key] = list(G.rot(s[key], az))
    return s


def commands(split=False, parts=G.PARTS):
    """split=False: finished parts, leg parts patterned. split=True: leg 1's links in the leg frame."""
    cmds, bodies = [], {}
    for p in parts:
        # feature names are unique per body; leg parts are modelled at leg 1, then patterned
        place = (lambda s: turned(s, G.AZIMUTHS[0])) if p.legs and not split else (lambda s: s)
        seen = {}
        for op, items in (("join", p.add), ("cut", p.cut)):
            for i, (s, seg) in enumerate(items):
                if split and seg == "leaf":
                    continue
                body = f"{p.name}__{seg}" if split else p.name
                first = body not in seen
                seen.setdefault(body, 0)
                seen[body] += 1
                cmds += solid(place(s), f"{body} {op}{i+1}", "new" if first else op, body)
        for body in seen:
            bodies[body] = p
            cmds.append(("appearance.assign", {"bodies": [body], "color": p.color}))
    if not split:
        legs = [p.name for p in G.PARTS if p.legs]
        cmds.append(("solid.pattern.circular", {"bodies": legs, "axis": "Z", "count": 3, "name": "Three legs"}))
    return cmds, bodies


def run(cmds, script, *args):
    script.parent.mkdir(parents=True, exist_ok=True)
    script.write_text(json.dumps({"commands": [{"command": c, "params": p} for c, p in cmds]}))
    res = subprocess.run([CLI, "run", str(script), *map(str, args)], capture_output=True, text=True)
    if res.returncode:
        raise SystemExit(f"SolidCraft failed on {script.name}:\n{res.stderr[-3000:]}\n{res.stdout[-1500:]}")
    return res


def slug(s):
    return s.lower().replace(" ", "-").replace("(", "").replace(")", "")


def lay_flat(path, down):
    """Turn a binary STL so that `down` faces the bed, then sit it at z = 0, centred."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    dn = math.sqrt(sum(c*c for c in down))
    w = [-c/dn for c in down]                                    # becomes +z
    a = (1, 0, 0) if abs(w[0]) < 0.9 else (0, 1, 0)
    u = [a[1]*w[2]-a[2]*w[1], a[2]*w[0]-a[0]*w[2], a[0]*w[1]-a[1]*w[0]]
    un = math.sqrt(sum(c*c for c in u))
    u = [c/un for c in u]
    v = [w[1]*u[2]-w[2]*u[1], w[2]*u[0]-w[0]*u[2], w[0]*u[1]-w[1]*u[0]]
    tris = []
    for i in range(n):
        f = struct.unpack_from("<12f", data, 84 + 50*i)
        tris.append([[sum(m[k]*f[3*j+k] for k in range(3)) for m in (u, v, w)] for j in range(4)])
    pts = [p for t in tris for p in t[1:]]
    lo = [min(p[k] for p in pts) for k in range(3)]
    hi = [max(p[k] for p in pts) for k in range(3)]
    d = ((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, lo[2])
    out = bytearray(data[:84])
    for t in tris:
        out += struct.pack("<12fH", *t[0], *[p[k]-d[k] for p in t[1:] for k in range(3)], 0)
    path.write_bytes(out)
    return [h - l for h, l in zip(hi, lo)]


def build_parts(out):
    cmds, bodies = commands()
    cmds.append(("browser.visibility", {"folder": "sketches", "visible": False}))
    flat = {p.name for p in G.FLAT}
    stl = HERE / "stl"
    stl.mkdir(exist_ok=True)
    printed = [p for p in G.PARTS if not p.dummy and p.name not in flat]
    for p in printed:
        cmds.append(("file.export_stl", {"path": str(stl / f"{slug(p.name)}.stl"), "bodies": [p.name]}))
    run(cmds, out / "goldfinch.json", "--save", HERE / "goldfinch.sc", "--out", HERE / "goldfinch.step",
        "--json-out", out / "measure.json")
    rows = []
    for p in printed:
        down = G.rot(p.bed, G.AZIMUTHS[0]) if p.legs else p.bed
        rows.append((p, lay_flat(stl / f"{slug(p.name)}.stl", down)))
    return f"built {len(bodies)} parts, {len(cmds)} commands", rows


def build_flat(out):
    cmds, _ = commands(split=False, parts=G.FLAT)
    cmds = [c for c in cmds if c[0] != "solid.pattern.circular"]
    for p in G.FLAT:
        cmds.append(("file.export_stl", {"path": str(HERE / "stl" / f"{slug(p.name)}.stl"), "bodies": [p.name]}))
    (HERE / "stl").mkdir(exist_ok=True)
    run(cmds, out / "flat.json", "--quiet")
    return "built flat strap and loop", [(p, lay_flat(HERE / "stl" / f"{slug(p.name)}.stl", (0, 0, -1))) for p in G.FLAT]


def build_links(out):
    cmds, bodies = commands(split=True)
    (out / "links").mkdir(parents=True, exist_ok=True)
    meta = []
    for body, p in bodies.items():
        path = out / "links" / f"{slug(body)}.stl"
        cmds.append(("file.export_stl", {"path": str(path), "bodies": [body], "chord": 0.02}))
        meta.append({"file": path.name, "part": p.name, "link": body.split("__")[1], "legs": p.legs,
                     "color": p.color, "mat": p.mat})
    run(cmds, out / "links.json", "--quiet")
    (out / "links" / "links.json").write_text(json.dumps({"links": meta, "screws": G.SCREWS}, indent=1))
    return f"exported {len(meta)} links", []


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--links", action="store_true")
    jobs = [build_parts, build_flat] + ([build_links] if ap.parse_args().links else [])
    rows = []
    with ThreadPoolExecutor() as pool:            # separate SolidCraft processes
        for note, sizes in pool.map(lambda job: job(HERE / "build"), jobs):
            print(note)
            rows += sizes
    too_big = [p.name for p, d in rows if max(d[:2]) > 220 or d[2] > 270]
    lines = ["| Part | Qty | Material | Size on the bed (mm) |", "|---|---|---|---|"]
    lines += [f"| {p.name} | {p.qty} | {p.mat} | {d[0]:.0f} x {d[1]:.0f} x {d[2]:.1f} |" for p, d in rows]
    (HERE / "build" / "parts.md").write_text("\n".join(lines) + "\n")
    print(f"{len(rows)} printed parts, too big for a Core One: {too_big or 'none'}")


if __name__ == "__main__":
    main()
