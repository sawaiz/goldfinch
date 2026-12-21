# goldfinch

A small delta robot that dots gel polish onto a nail. Three 9 g servos drive it, and 3D-printed flexures replace every joint below them.

![goldfinch dotting a press-on nail](docs/img/hero.jpg)

**Status: designed and simulated, not built.** Nothing has been printed or measured yet.

![The robot dotting a flower](docs/img/loop.gif)

[Full-size clip (MP4)](docs/img/loop.mp4)

## The design

| | |
|---|---|
| Size | 120 mm across, 113 mm tall, plus the top of the tool |
| Printed pieces | 8 (6 different parts) |
| Hardware | 12 M3 screws, 11 heat-set inserts, and the small screws that come with the servos |
| Work area | 20 mm diameter, 10 mm tall (one nail) |
| Drive | servo horns bolted straight to the arms |
| Expected error | up to 0.38 mm sideways and 0.16 mm in height with MG90S servos, 0.76 mm and 0.32 mm with SG90s |
| Controller | Raspberry Pi Pico |

The error figures cover only the servo's dead band, with all three servos off in the worst direction. Gear play and flex will add to them, so plan for dots of about 1 mm at first.

The forearms and tool platform print flat as one piece, then fold up. [docs/design.md](docs/design.md) covers the parts, printing, assembly and what is still unproven.

## Where to look

- [docs/design.md](docs/design.md): how it works, parts list, printing and assembly
- [cad/stl/](cad/stl): files to print, already turned the right way up
- [docs/ideas.md](docs/ideas.md): background, alternatives and the test plan
- [cad/goldfinch.sc](cad/goldfinch.sc): the SolidCraft model, generated from [cad/design.py](cad/design.py)
- [sim/delta.py](sim/delta.py): motion, workspace, flexure strain and servo error

## Rebuild it

Needs Python 3 and SolidCraft. Rendering and the motion check also need Blender. The scripts expect macOS paths; set `SOLIDCRAFT_CLI` if yours differs.

```bash
python3 sim/delta.py                 # motion and error numbers
python3 cad/build.py --links         # model, STEP file and print-ready STLs in cad/stl/
python3 cad/check.py                 # overlapping parts, missing or loose pieces
blender -b --factory-startup -P render/clearance.py -- 0/1    # collisions while moving
cd sim && python3 -m unittest
```
