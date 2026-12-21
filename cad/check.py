#!/usr/bin/env python3
"""List overlapping parts in the saved design, ignoring surfaces that are meant to touch."""
import json
import subprocess
import tempfile
from pathlib import Path

from build import CLI, HERE

TOUCH = {frozenset(p) for p in (("Arm", "Strap"), ("Strap", "Drum"))}   # strap lies on faceted arcs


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
        pair = frozenset(n.split(" (")[0] for n in (i["a"], i["b"]))
        ok = pair in TOUCH and i["volume_mm3"] < 2
        bad += not ok
        print("contact " if ok else "OVERLAP ", i["a"], "|", i["b"], f"{i['volume_mm3']:.2f} mm3",
              [round(c, 1) for c in i["center"]])
    print(f"{bad} unintended overlaps")
    return bad


if __name__ == "__main__":
    raise SystemExit(bool(main()))
