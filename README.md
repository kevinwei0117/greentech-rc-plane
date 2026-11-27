# GreenTech RC Plane

A 3D-printed RC plane, designed from scratch in Onshape FeatureScript, built to fly a small science mission
(an IR thermometer and GPS for surface-temperature data, plus a seed-drop bay).

- **Wingspan:** 1.36 m, printed in 7 wing pieces joined on two 8 mm carbon tubes
- **Material:** Polymaker LW-PLA (pre-foamed, 0.9 g/cm³) for the airframe, regular PLA for hinged and load-bearing small parts
- **Target weight:** about 2 kg ready to fly
- **Power:** brushless motor, 4S LiPo
- **Radio:** FlySky FS-TH9X

## What's in here

| Folder | What it is |
|---|---|
| `cad/featurescript/` | The whole plane as code: `wing.fs`, `body.fs`, `tail.fs` (Onshape FeatureScript) |
| `cad/tools/onshape.py` | Script that uploads the code to Onshape and exports STLs through the Onshape API |
| `print-files/` | Final v7 STLs, already rotated for printing, plus print settings |
| `check-scripts/` | Python checks run on every STL before printing: floating islands, overhangs, hole fits, hinge swing |
| `electronics/sim-joystick/` | ESP32-S3 sketch that turns the TH9X receiver into a USB joystick for flight-sim practice |
| `docs/` | Design overview and a dated progress log of every change and why |

## How it was built

1. **Design in code.** Every rib, hole and hinge is a parameter, so a fit problem is a one-line change.
2. **Fit test first.** A small test print measured how each printer really prints holes (tube, rod, steel wire, landing gear). Hole sizes in the CAD come from those measurements.
3. **Check before printing.** Scripts flag anything that would print in mid-air or need supports trapped inside sealed parts.
4. **Print across four printers** (two Ender 3 V3 KE, Bambu P1S, Bambu X2D), each part sent to the printer its holes were sized for.
5. **Weigh everything.** Real part weights replace estimates.

## Printing

Start with `print-files/READ ME FIRST - how to print.txt`. Key LW-PLA settings: 210 °C first layer / 205 °C after,
flow 0.98, max volumetric speed 8 mm³/s, normal (not tree) supports, and supports OFF on the sealed wing, stab and fin pieces.

## Onshape API keys

`onshape.py` reads keys from environment variables `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY`
or from `cad/tools/onshape_keys.txt`, which is git-ignored. Never commit keys.

## Status (Nov 26, 2026)

Tail and most of the body printed and weighed. The wing and nose are printing. First flight is after assembly and an electronics bench test.
