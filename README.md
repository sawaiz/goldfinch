# goldfinch

A small delta robot for nail art. It places dots of gel polish, and later brush strokes, using 9 g servos and 3D-printed flexures instead of bearings.

**Status: ideas and a kinematic model. Nothing has been printed or measured yet.**

![One leg of the proposed delta, to scale](docs/leg.svg)

## Target

| | |
|---|---|
| Work area | 20 mm diameter, 10 mm tall (one nail) |
| Dot placement | 0.15 mm repeatability, so 0.5 mm dots look deliberate |
| Actuators | three 9 g servos, metal gear preferred |
| Structure | PETG flexures, PLA frame, TPU where something should give |
| Hardware | M3 screws and heat-set inserts |
| Printer | Prusa Core One |

## Where to look

- [docs/ideas.md](docs/ideas.md): the concepts, the recommended one, the build order and open questions
- [sim/delta.py](sim/delta.py): kinematics, workspace, hinge strain and servo-error budget
- [sim/sketch.py](sim/sketch.py): regenerates the drawing above

```bash
python3 sim/delta.py
python3 sim/delta.py --search
cd sim && python3 -m unittest
```

No packages needed beyond Python 3.
