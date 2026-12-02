# GreenTech RC Plane

ok so this is my 3D printed RC plane. i designed the whole thing from scratch in Onshape using FeatureScript, so the plane is basically code. me and my friends printed it on 4 different printers and i'm building it with my dad.

the point isn't just to fly it. i want it to carry a little science pod with an IR thermometer and a GPS that log how hot the ground is, so i can make a heat map of a field. later it's also getting a seed drop bay.

![The whole plane](docs/images/renders/1_assembled.png)

## Specs

- **Wingspan:** 1.36 m, 7 wing pieces that slide onto two 8 mm carbon tubes
- **Material:** LW-PLA (it foams so it's lighter) for the big parts, normal PLA for hinges, keys, pegs and control surfaces
- **Weight:** around 1.8 kg ready to fly (based on the real part weights)
- **Motor:** Radial 2218 1180 kV, 40 A ESC, 10x4.5 prop, 4S 1500 mAh LiPo
- **Radio:** FlySky FS-TH9X in the plane, my dad's RadioLink R8EF for the sim
- **Look:** Cessna style high wing (the stab tip is shaped like a Cessna 400)

## What's in here

| Folder | What it is |
|---|---|
| `cad/featurescript/` | the CAD as code: `wing.fs`, `body.fs`, `tail.fs` |
| `cad/tools/onshape.py` | uploads the code to Onshape and exports STLs (you need your own API keys) |
| `print-files/` | every part as an STL, already rotated for printing, plus the print settings |
| `check-scripts/` | python scripts i run on the STLs before printing: floating parts, overhangs, hole fits, hinge swing |
| `electronics/sim-joystick/` | ESP32-S3 code that turns an RC receiver into a USB joystick so i can practice in a flight sim |
| `docs/` | how the design works, my build log, and pictures |

## How i build it

1. **design it in code.** every hole, rib and hinge is a number, so if something doesn't fit it's a one line fix
2. **fit test first.** my printers make holes like 0.3-0.4 mm too small, so i printed a test strip and sized every hole off that
3. **check before printing.** the scripts catch stuff that would print in mid air or need supports stuck inside a sealed part
4. **print it.** parts are split between my Ender 3 V3 KE and my friends' Bambus
5. **weigh everything.** real weights > guesses

## Printing

start with `print-files/READ ME FIRST - how to print.txt`.

- **LW-PLA:** 210 °C first layer then 205, bed 55, flow 0.98, retraction 1.0 mm, z-hop 0.4 mm
- **normal PLA (hinge parts):** 210 °C, bed 60, 4 walls, slow outer wall (60 mm/s) so the hinge gaps come out right
- **supports:** OFF on sealed parts (wing, stab, fin). if something needs one, only paint a small support and NEVER let it touch a hinge or a hole. i learned that the hard way (see `docs/images/13_stab_L_where_to_paint_support.png`)

## Where it's at (Dec 1, 2026)

- body, tail and wing are all printed. wing gets joined next with 8 keys and 16 screws
- the elevators were squeaky and out of sync so i redesigned them (v8) with bigger gaps and glue windows. printed and glued now, check `docs/build-log.md`
- the flight sim works with my dad's RadioLink and an ESP32
- next up: join the wing, bench test the electronics, balance it, then first flight

## Pictures

real photos of the build are coming soon. for now here's the CAD and the stuff i checked.

| | |
|---|---|
| ![exploded](docs/images/renders/2_exploded.png) | ![underside](docs/images/renders/3_underside.png) |
| all the parts pulled apart | from underneath |
| ![top](docs/images/renders/4_top_view.png) | ![pod](docs/images/pod_layout.png) |
| top view | what goes in the science pod |
| ![elevators](docs/images/12_smooth_elevators_old_vs_new.png) | ![tail v3](<docs/images/Tail v3 - dorsal ridge fix.png>) |
| old vs new (v8) elevators, way bigger gaps | Tail v3 |
| ![pegs](docs/images/tail_pegs.png) | ![nose](docs/images/nose_before_after.png) |
| stab pegs | nose before / after |

### wiring

![electronics](docs/images/renders/5_electronics.png)

the sim joystick wiring (RadioLink receiver to the ESP32, no resistors, power from 3V3):

![sim wiring](electronics/sim-joystick/WIRING.png)

## Onshape API keys

`onshape.py` reads `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` from the environment or from `cad/tools/onshape_keys.txt` (that file is git-ignored). don't ever commit your keys.
