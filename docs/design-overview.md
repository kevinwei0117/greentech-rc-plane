# How the GreenTech plane is designed

## Why v2 looks the way it does

My first version flew on Nov 20 and a lot of things failed. Every failure turned into a rule for the redesign:

- **The wing twisted out of the center.** Now there are 2 carbon tubes per wing, plus screwed keys at every joint.
- **The landing gear fell off** because the epoxy let go. Now the gear wire goes up into solid printed pods with a screw clamp, and there's no glue.
- **The rudder was too hollow, the horns snapped and the pushrods bent.** Now the control surfaces are solid, the horns are thick with gussets, and the pushrods run through guides.
- **The hatches were too small and the floor was too thin for velcro.** Now there are big hinged hatches and 4 mm floors with ribs.

## Holes and fits

My printers make holes about 0.3–0.4 mm too small, so the CAD draws them bigger. I sized these from fit tests:

| For | Hole in the CAD |
|---|---|
| 8 mm carbon tube | 8.7 mm |
| #4 screw | 2.6 mm pilot, 3.5 mm clearance |
| Landing gear wire (about 3 mm) | 3.4 mm |
| M4 wing bolt | 4.8 mm |
| M3 heat-set insert | 4.4 mm |
| 1.2 mm steel hinge wire | 1.9–2.0 mm (1.8 on the Bambus) |
| 2 mm carbon stab/elevator rod | 2.75 mm |

Every print file is already rotated for printing. Wing pieces stand on their inner end, body pieces on their front face, stab pieces on their root, and elevators and ailerons lie flat.

## Wing

- 1.36 m span, 7 pieces: the center, two roots (R1/L1), two middles (R2/L2) and two tips (R3/L3).
- **Tubes:** two 8 mm carbon tubes per side at 19% and 52% of the chord. The right side sits 6.85 mm forward and the left 6.85 mm back, so the tubes can cross inside the center.
- **Joints:** at the center there are 8 loose PLA keys (24 × 8 × 3 mm), 4 top and 4 bottom, with 2 #4 screws each. The other joints use tabs printed on the inner piece.
- **Inside:** 4 webs along the span, and ribs shaped like 45° roofs so nothing inside needs support. 0.8 mm skin.
- **Main gear:** a streamlined pod on R1/L1. The wire goes 37 mm up a blind hole and one screw clamps it.
- **Aileron servo:** an SG90/FT9G lies flat in the wing under a low cover.
- **Mission pod** under the wing center, at the balance point: windows for a camera and the IR thermometer, plus room for the ESP32, GPS and SD card.

## Body

- Smooth "Stream" style fuselage in 5 pieces: Nose, Cockpit, Cabin, Tail cone, Tail. 1.0 mm skin (I kept it thicker for strength).
- Solid 4 mm battery/ESC floors with ribs. The battery strap runs under the floor.
- Two big hinged hatches: steel-pin hinge on one side, magnets on the other.
- Nose gear in a streamlined chin. The wing bolts on with 4 × M4 into heat-set inserts.
- Pushrods for the elevator and rudder run through guide posts and exit near the tail.

## Tail

- **Stab:** 3 pieces (center, L, R) joined by 2 internal PLA pegs per joint (16 × 6 × 2 mm) with M2 screws.
- **Elevator hinge:** one 2 mm carbon rod runs tip to tip through all the knuckles. It's glued into the elevator knuckles and free in the stab knuckles. The horn is only on the right elevator, and the rod turns the left one.
- **Elevators v8 (Nov 30):** the first ones squeaked and the left side lagged. I measured the files and found the knuckle ends were only 0.2 mm from the stab, so they rubbed. v8 has 0.8 mm end gaps, 0.55 mm around, slightly thinner knuckles, and 3 glue windows on each elevator so the epoxy goes inside the knuckle and not into the stab. They swing 49° each way without hitting anything.
- **Fin:** webs and ribs, with a solid 9 mm cap on top. The rudder hinges on a 1.2 mm steel wire.

## Checks I run before printing

- No two parts overlap, the tube and rod paths are clear, and every screw path misses the tubes.
- Keys and pegs have 0.25 mm of play.
- No floating islands and no overhang steeper than 45° (or a bridge longer than about 16 mm) inside sealed parts.
- Hinges and hatches swing through their full range without hitting anything.

## Weight and power

- Real weights so far: Nose 102 g, Cockpit 84, Cabin 94, Tail cone 57, Tail 26, hatches 18 + 11, fin 33, stab 19 + 19 + 11.
- About 1.8 kg ready to fly. It flies on 4S. 3S was too slow for this weight.
- The balance point (CG) should be 52–60 mm behind the wing's leading edge, aiming for 56.
