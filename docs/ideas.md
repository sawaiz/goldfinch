# Initial ideas

Numbers marked † are calculated by `sim/delta.py` or by hand from the stated inputs. Nothing here has been measured on hardware.

## The main problem is the servo, not the joints

Flexures remove play from the joints. They do nothing about the servo's own error, which is much larger.

- Third-party datasheets mostly list a dead band of 10 µs for the SG90 and 5 µs for the MG90S. At about 10.6 µs per degree, that is roughly 0.95° and 0.47°, before gear play.
- With a servo driving a 40 mm arm directly, 0.95° becomes up to **1.4 mm** at the tool†. That is wider than the dots.
- Link lengths hardly help. The best 20 layouts in the search are within about 1% of each other†.

Three things do help:

1. **Use the whole servo stroke.** The arm only swings 31° to cover a nail, while the servo has about 150° to give. A 4.9:1 reduction divides the error by 4.9†.
2. **Keep the work area nail-sized.** Shrinking it from 20 x 10 mm to 14 x 8 mm allows more reduction and cuts the error by another 28%†.
3. **Always pull against a spring.** If the load never changes direction, the gear play stays on one side and stops mattering.

| Actuator | Assumed step | Tool error, direct† | Tool error, 4.9:1† |
|---|---|---|---|
| SG90 | 0.95° | 1.4 mm | 0.28 mm |
| MG90S | 0.47° | 0.7 mm | 0.14 mm |
| 28BYJ-48 stepper (full step) | 0.18° | 0.26 mm | 0.05 mm |

These are worst-case XY errors with all three legs wrong at once. They cover step size only, so real results also depend on friction, creep and any play the spring does not take up.

## What we are borrowing

**[Zimeng Xiong's compliant micro-printer](https://x.com/zimengxiong/status/2134456787537686807).** The photo that started this project is from this December 2026 post. From the posts and photos, it uses leaf flexures for motion, with motors that look like steppers pulling straps wrapped on drums. The aim is ±5 mm of travel. Useful lessons:

- The drives come off as one unit with two screws and dowel pins, because the straps [break often](https://x.com/zimengxiong/status/2134524917278478783).
- The newer version makes the strap a separate, replaceable part.
- A likely cause of breakage is bending. A 0.4 mm strap on an 8 mm radius drum sees 2.5% strain, and a 0.2 mm strap sees 1.25%†.

**[DeltaZ](https://arxiv.org/abs/2207.00721) (Carnegie Mellon, [MIT-licensed files](https://github.com/ZoomLabCMU/DeltaZ)).** A delta with 9 g metal-gear servos, PLA links and a one-piece TPU 95A flexure section with 0.41 mm hinges. The authors describe it as precise but not accurate, which calibration can address. Their TPU version distorted at some heights, and their polypropylene version snapped.

## Concepts

### A. Strap-reduced flexure delta (recommended)

This is the drawing in the README. Each servo turns an 8 mm radius drum, and a strap pulls a 39 mm radius sector on the arm. A printed spring pulls the other way.

- **For:** it is the robot we want, all motors stay on the base, and the strap gives reduction without gear play.
- **Against:** straps wear out, there are many hinges to tune, and the three legs share every move, so errors combine.
- **Strap material:** PETG at 0.2 mm, or braided fishing line. TPU is out: a 0.8 x 6 mm strap would stretch about 1.4 mm under 3 N†.

### B. Direct-drive delta with a TPU centre

Essentially DeltaZ with a tool holder. Expect errors around 1 mm, but it prints quickly and lets us develop firmware, calibration and gel handling while A is being designed.

### C. Flexure XY stage with a separate Z

Closest to Zimeng's layout. X and Y do not share error, so the same servo step gives about 0.19 mm per degree on the diagonal, against 0.30 mm for A†. For ±10 mm of travel, 0.6 x 50 mm PETG leaves stay near 0.7% strain†. It is bigger and is not a delta, but it is the fallback if A misses its target.

### Add-ons for any of them

- **Swap the actuator.** Make the drum and strap a standard module, so a 28BYJ-48 geared stepper fits where a servo did. It is the cheapest large improvement in the table, but it needs homing.
- **Arm encoders.** An AS5600 magnetic sensor on each arm shows where the arm really is, so firmware can correct the servo.
- **Roll the finger.** The edge of a nail slopes 47° to 73° for published nail sizes†, and a delta keeps its tool vertical. A fourth servo could roll the finger rest so the tool meets the surface squarely.

## Putting down the gel

Start with dots. A dot only needs an accurate position at the moment of contact, while a brush stroke needs accuracy along the whole path, plus pressure control.

| Tool | Why | Watch out for |
|---|---|---|
| Ball-tip dotting tool | cheap, dot size set by ball size and dip | dots shrink until re-dipped |
| Fine liner brush | real strokes | bristles lag and bend, so needs its own path model |
| Syringe and blunt needle | no dipping | stringing, plus another actuator on the tool |

- **Springy tool holder.** Mount the tool on a soft vertical flexure. It absorbs Z error, limits force on the nail and can act as a touch sensor.
- **Palette that swings in.** Bring the gel wells under the raised tool with a small servo. Reaching out to fixed wells would enlarge the work area and cost precision.
- **Time.** Gel stays wet until cured, so there is no rush. A 12 x 16 mm nail at 0.6 mm spacing is about 530 dots†.
- **Keep the wells covered.** Stray UV or daylight will start curing them.

## Safety

- Uncured gel on skin can cause an [acrylate allergy](https://www.eczema.org.uk/support/nail-allergy-and-eczema). Wear nitrile gloves, keep a no-dot margin around the cuticle, and use the lamp specified for the gel.
- Work on press-on tips in a printed holder until dot placement is proven. A real finger comes last, with a breakaway tool and a stop button.

## Build order

Each step has a result that decides whether to continue.

1. **Servo bench test.** Tape a laser pointer to the horn, aim it at a wall 2 m away, and approach the same angle from both sides, with and without a rubber-band preload. *Go:* preloaded repeatability of 0.5° or better.
2. **Flexure and strap coupons.** Print hinges at 3, 5 and 8 mm long and straps at 0.2 and 0.4 mm, then cycle them on a servo until they break. *Go:* 10,000 cycles without cracking.
3. **One leg.** Strap, sector, spring and arm. *Go:* the arm returns to within 0.1°, which is about 0.15 mm at the tool†.
4. **Whole delta with a pen.** Dot a grid on paper, scan it, and fit the real link lengths to correct the model. *Go:* 0.15 mm repeatability.
5. **Gel on press-on tips.** Flat first, then curved, then line up by camera.
6. **A real nail.**

## Design notes

- **Print hinges on edge**, so filament runs along the leaf and not across it. One 0.4 mm nozzle line is about one hinge thickness.
- **Hinge length:** at 0.4 mm thick, the hip hinge sees 1.07% strain at 5 mm long and 0.67% at 8 mm†. Aim below 1% until the coupons give a real limit. PETG also creeps, so avoid parking it bent.
- **Hinges need two directions.** The forearms also tilt sideways by up to 7°†.
- **Skip the PCA9685 servo board.** At 50 Hz its step is 4.9 µs, about as coarse as the MG90S dead band. Drive the servos from hardware timers on an RP2040 or ESP32.
- **Not modelled yet:** link collisions, hinge stiffness, sag, and the way a flexure's pivot point shifts as it bends.

## Open questions

1. Which servos do we have, SG90 or MG90S? This decides whether 0.15 mm is realistic.
2. Is 9 g servos a firm rule, or is a small geared stepper acceptable if the servos fall short?
3. One nail at a time, or a whole hand without repositioning?
4. Which CAD tool should hold the source files?
5. Which licence? None has been chosen, so nobody else can reuse this yet.
