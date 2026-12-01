# How the plane is designed

## Why v2 looks like this

my first version flew on Nov 20 and a bunch of stuff broke. every failure turned into a rule for v2:

- **the wing twisted out of the center.** now there's 2 carbon tubes per side plus screwed keys at every joint
- **the landing gear fell off** because the epoxy let go. now the gear wire goes up into a solid printed pod with a screw clamp. no glue
- **the rudder was too hollow, the horns snapped and the pushrods bent.** now the control surfaces are solid, the horns are thick with gussets, and the pushrods go through guides
- **the hatches were too small and the floor was too thin for velcro.** now there's big hinged hatches and 4 mm floors with ribs

## Holes and fits

my printers make holes about 0.3-0.4 mm too small, so the CAD draws them bigger. i got these from fit tests:

| For | Hole in the CAD |
|---|---|
| 8 mm carbon tube | 8.7 mm |
| #4 screw | 2.6 mm pilot, 3.5 mm clearance |
| landing gear wire (about 3 mm) | 3.4 mm |
| M4 wing bolt | 4.8 mm |
| M3 heat-set insert | 4.4 mm |
| 1.2 mm steel hinge wire | 1.9-2.0 mm (1.8 on the Bambus) |
| 2 mm carbon stab/elevator rod | 2.75 mm |

all the print files are already rotated. wing pieces stand on their inner end, body pieces on their front face, stab pieces on their root, and elevators and ailerons lie flat.

## Wing

- 1.36 m span, 7 pieces: center, two roots (R1/L1), two middles (R2/L2), two tips (R3/L3)
- **tubes:** two 8 mm carbon tubes per side at 19% and 52% of the chord. the right side is 6.85 mm forward and the left 6.85 mm back so the tubes can cross inside the center
- **joints:** at the center there's 8 loose PLA keys (24 x 8 x 3 mm), 4 on top and 4 on the bottom, 2 #4 screws each. the other joints use tabs printed on the inner piece
- **inside:** 4 webs along the span and ribs shaped like 45° roofs so nothing inside needs supports. 0.8 mm skin
- **main gear:** streamlined pod on R1/L1. the wire goes 37 mm up a blind hole and one screw clamps it
- **aileron servo:** SG90/FT9G lying flat in the wing under a low cover
- **mission pod:** under the wing center right at the balance point. windows for a camera and the IR thermometer, plus room for the ESP32, GPS and SD card

## Body

- smooth "Stream" style fuselage in 5 pieces: Nose, Cockpit, Cabin, Tail cone, Tail. 1.0 mm skin (i kept it thicker for strength)
- solid 4 mm battery/ESC floors with ribs. the battery strap goes under the floor
- two big hinged hatches, steel pin hinge on one side and magnets on the other
- nose gear in a streamlined chin. the wing bolts on with 4 M4 bolts into heat-set inserts
- elevator and rudder pushrods go through guide posts and come out near the tail

## Tail

- **stab:** 3 pieces (center, L, R) joined by 2 PLA pegs inside each joint (16 x 6 x 2 mm) with M2 screws
- **elevator hinge:** one 2 mm carbon rod goes tip to tip through all the knuckles. it's glued in the elevator knuckles and free in the stab knuckles. the horn is only on the right elevator and the rod turns the left one
- **elevators v8 (Nov 30):** the first ones squeaked and the left side lagged. i measured the files and the knuckle ends were only 0.2 mm from the stab so they rubbed. v8 has 0.8 mm end gaps, 0.55 mm around, slightly thinner knuckles, and 3 glue windows on each elevator so the epoxy goes inside the knuckle and not into the stab. they swing 49° each way without hitting anything
- **fin:** webs and ribs with a solid 9 mm cap on top. the rudder hinges on a 1.2 mm steel wire

## Checks i run before printing

- no parts overlap, the tube and rod paths are clear, and every screw misses the tubes
- keys and pegs have 0.25 mm of play
- no floating bits and no overhang past 45° (or bridge longer than ~16 mm) inside sealed parts
- hinges and hatches swing all the way without hitting anything

## Weight and power

- real weights so far: Nose 102 g, Cockpit 84, Cabin 94, Tail cone 57, Tail 26, hatches 18 + 11, fin 33, stab 19 + 19 + 11
- about 1.8 kg ready to fly. it flies on 4S because 3S was too slow for this weight
- balance point (CG) is 52-60 mm behind the wing's leading edge, aiming for 56
