# Compact direct-drive design

Numbers marked † are calculated. Nothing here has been tested on hardware.

![Exploded view](img/exploded.jpg)

## How it works

- **Servo and arm.** Each servo's own horn sits in a pocket in a 16 mm arm. There are no straps, drums, springs or bearings to add.
- **Star.** The three forearms and the tool platform are one flat PETG print. Thin leaves act as the knees, the ankles and the sideways joints.
- **Tool cup.** The star and the cup each contain a spiral spring, 15 mm apart. Together they let the tool move up and down but not tilt, so a dot lands gently even if the height is slightly off.
- **Frame.** The deck, servo mounts and three legs are one print. A round base closes the bottom.
- **Nail holder.** Two screws hold it to the base. There is 30 mm between the base and the nail, which leaves room to swap in a finger rest later.

![Flexures up close](img/closeup.jpg)

## Compared with the first version

The first version used straps to gear the servos down. It is still in the history at commit `41cd906`.

| | First version | This one |
|---|---|---|
| Size | 184 x 197 mm | 120 x 113 mm |
| Printed pieces | 38 | 8 |
| M3 screws | 66 | 12 |
| Sideways error, MG90S dead band† | 0.14 mm | 0.38 mm |

Losing the straps costs precision. If dots turn out too scattered, the options are better servos, a sensor on each arm, or bringing the straps back.

## Parts

| Part | Qty | Material | How it prints |
|---|---|---|---|
| Frame | 1 | PLA | deck down, 103 mm tall |
| Base | 1 | PLA | flat |
| Tip holder | 1 | PLA | flat |
| Arm | 3 | PETG | on its side, horn pocket up |
| Star | 1 | PETG | flat, 131 x 151 mm |
| Tool cup | 1 | PETG | spiral down |

`cad/stl/` holds them already turned the right way up, and all fit a Prusa Core One. They are meant to print without supports, but this has not been tried in a slicer. The servo windows in the frame need a 23 mm bridge.

| Bought | Qty | Used for |
|---|---|---|
| 9 g servo with a single-arm horn | 3 | MG90S preferred |
| M3x8 cap screw | 6 | star to arms (3), tip holder (2), tool clamp (1) |
| M3x10 cap screw | 6 | base to frame (3), cup to star (3) |
| M3 heat-set insert, 4 mm hole | 11 | arms (3), star (3), frame legs (3), base (2) |
| M2 self-tapping screw | 8 | servos (6), Pico (2) |
| Horn screws, supplied with the servo | 6 | one through each horn's centre and one through its blade |
| Raspberry Pi Pico | 1 | |
| Dotting tool, 8 mm handle | 1 | |

**Check your servos first.** The model uses nominal MG90S sizes, and copies vary. Measure the body, tab holes and horn, then change `servo()` and `horn()` in `cad/design.py`.

## Printing the star

![The star as printed](img/flat.jpg)

- Use a 0.4 mm nozzle and 0.2 mm layers. The flat leaves are 0.4 mm thick, so two layers. The upright leaves are 0.45 mm, so one line wide.
- Run the lines in the flat leaves along the forearm. Lines across a leaf make it snap.
- Dry the filament. Expect to print spares.

**Set the folds once.** Dip one ankle leaf at a time in water at about 80 °C, fold that forearm up 54° from the platform, and hold it until it cools. The temperature is a starting guess based on PETG softening near there. The knee leaves stay straight.

## Assembly

1. Press the inserts into the arms, star, frame legs and base.
2. Push each servo into its window from behind and fix it with two M2 screws.
3. Centre each servo from the Pico. Seat its horn in the arm, screw through the blade, then fit the arm so the line from the servo shaft to the knee points 25° below level. Add the centre screw through the hole in the arm.
4. Screw the tool cup to the star.
5. Lift the star from below and screw its three tabs to the arms.
6. Screw the frame to the base from underneath, then add the tip holder.
7. Drop the tool in from the top and tighten the clamp screw.

The horn teeth only fit in steps of about 17°, so take up the rest as a zero offset in firmware.

## What has been checked

- The motion model reverses correctly across the whole work area.
- No parts overlap in the CAD model, and no moving part hits another in 148 positions. Those go 0.5 mm beyond the work area.
- Every printed part is one closed solid.
- Peak strain in the leaves is 1.28% at the knees, 1.09% at the side leaves and 0.62% at the ankles, not counting the fold†.

## What has not

- **Flexure life.** The knees bend through 59° in total, which is the hardest-working spot in the design. Test this first.
- **Stiffness and sag.** The arms, star and spirals have not been analysed for flex.
- **Pivot shift.** A leaf does not turn about a fixed point. Calibration should absorb some of this.
- **Gear play.** Direct drive has no spring to hold it to one side.
- **Power loss.** Only gear friction holds the arms up, so the tool may drop. Keep fingers out until that is known.
- **Wiring.** The model has no cables or power connector. Power the servos from a separate 5 V supply, not from the Pico.
