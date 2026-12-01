# GreenTech RC Plane

This is my 3D-printed RC plane. I designed it from scratch in Onshape with FeatureScript, so the whole plane is basically code. I printed it with my friends on 4 different printers, and I'm building it with my dad.

The goal isn't just to fly. I want it to carry a small science pod: an IR thermometer and a GPS that log ground temperature, so I can make a heat map of a field. Later it also gets a seed-drop bay.

![The whole plane](docs/images/renders/1_assembled.png)

## Quick specs

- **Wingspan:** 1.36 m, printed in 7 wing pieces that slide onto two 8 mm carbon tubes
- **Material:** LW-PLA (foaming, lighter) for the big parts, regular PLA for hinges, keys, pegs and control surfaces
- **Weight:** about 1.8 kg ready to fly (estimated from real part weights)
- **Motor:** Radial 2218 1180 kV, 40 A ESC, 10x4.5 prop, 4S 1500 mAh LiPo
- **Radio:** FlySky FS-TH9X
- **Look:** Cessna-style high wing (the stab tip is shaped like a Cessna 400)

## What's in here

| Folder | What it is |
|---|---|
| `cad/featurescript/` | The plane's CAD as code: `wing.fs`, `body.fs`, `tail.fs` (Onshape FeatureScript) |
| `cad/tools/onshape.py` | Uploads the code to Onshape and exports STLs (needs your own API keys) |
| `print-files/` | Every part as an STL, already rotated for printing, plus print settings |
| `check-scripts/` | Python scripts I run on the STLs before printing: floating parts, overhangs, hole fits, hinge swing |
| `electronics/sim-joystick/` | ESP32-S3 code that turns an RC receiver into a USB joystick so I can practice in a flight sim |
| `docs/` | How the design works, the build log, and pictures |

## How I build it

1. **Design in code.** Every hole, rib and hinge is a number, so fixing a bad fit is a one-line change.
2. **Fit test first.** My printers make holes about 0.3–0.4 mm too small, so I printed a test strip and sized every hole from it.
3. **Check before printing.** The scripts catch anything that would print in mid-air or need supports trapped inside a sealed part.
4. **Print it.** The parts are split between my Ender 3 V3 KE and my friends' Bambus.
5. **Weigh everything.** Real weights replace the estimates.

## Printing

Start with `print-files/READ ME FIRST - how to print.txt`.

- **LW-PLA:** 210 °C first layer then 205 °C, bed 55 °C, flow 0.98, retraction 1.0 mm, Z-hop 0.4 mm
- **Regular PLA (hinged parts):** 210 °C, bed 60 °C, 4 walls, slow outer wall (60 mm/s) so the hinge gaps come out right
- **Supports:** OFF on sealed parts (wing, stab, fin). If a part needs one, only paint a small support, and never let it touch a hinge or a hole (see `docs/images/13_stab_L_where_to_paint_support.png`).

## Where it's at (Dec 1, 2026)

- Body, tail and wing are printed. The wing gets joined next with 8 printed keys and 16 screws.
- The elevators were rough and out of sync, so I redesigned them (v8) with bigger knuckle gaps and glue windows. They're printed and glued now. See `docs/build-log.md`.
- The flight sim works with my dad's RadioLink and an ESP32.
- Next: wing join, electronics bench test, balance check, then the first flight.

## Onshape API keys

`onshape.py` reads `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` from the environment or from `cad/tools/onshape_keys.txt` (git-ignored). Never commit keys.
