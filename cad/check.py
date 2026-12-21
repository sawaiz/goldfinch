#!/usr/bin/env python3
"""Check the last build (cad/build.py --links): no overlapping parts, no missing or loose pieces."""
import json
import subprocess
import tempfile
from pathlib import Path

from build import CLI, HERE



def main():
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / "s.json").write_text('{"commands":[{"command":"inspect.interference","params":{}}]}')
        subprocess.run([CLI, "run", d / "s.json", "--in", HERE / "goldfinch.sc", "--results", "--quiet",
                        "--json-out", d / "r.json"], check=True, capture_output=True)
        found = json.loads((d / "r.json").read_text())[-1]
    assert not found["budget_exceeded"]
    bad = 0
    for i in found["interferences"]:
        bad += 1
        print("OVERLAP", i["a"], "|", i["b"], f"{i['volume_mm3']:.2f} mm3",
              [round(c, 1) for c in i["center"]])
    print(f"{bad} unintended overlaps")
    return bad + lost_pieces()


def lost_pieces():
    """Every printed part must be one closed solid holding all the material of its moving links."""
    out = HERE / "build"
    whole, flat, links = ({b["name"]: b for b in json.loads((out / f"{f}.json").read_text())["bodies"]}
                          for f in ("measure", "flat-measure", "links-measure"))
    per_leg = {m["part"] + "__" + m["link"]: 3 if m["legs"] else 1
               for m in json.loads((out / "links" / "links.json").read_text())["links"]}
    per_leg["Star__leaf"] = 3
    bad = 0
    for name, b in whole.items():
        need = sum(v["volume_mm3"]*per_leg[k] for k, v in links.items() if k.split("__")[0] == name)
        if name[-1] == ")" or not need:       # pattern copies
            continue
        have = b["volume_mm3"] * (3 if f"{name} (2)" in whole else 1)
        shells = b["kernel"]["shells"]
        if not b["closed"] or shells != 1 or have < .99*need:
            bad += 1
            print(f"BROKEN {name}: closed={b['closed']} shells={shells} volume {have:.0f} of at least {need:.0f} mm3")
    for name, b in flat.items():
        if abs(b["volume_mm3"]/whole[name]["volume_mm3"] - 1) > .005:
            bad += 1
            print(f"BROKEN {name}: the flat print and the folded part differ in volume")
    print(f"{bad} broken parts")
    return bad


if __name__ == "__main__":
    raise SystemExit(bool(main()))
