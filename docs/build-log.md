# Build log

- 2026-11-22: seed-bay work paused (couldn't reach Onshape that day, so nothing changed).
- 2026-11-23: friend's 1.36 m wing moved the aileron servo pocket to x 371, but the servo/pushrod MOCKUP (in body.fs, showWing) stayed at x 279 and stuck through the wing. Moved it (sx 371, zt -33.63, horn at x 419). Checked: wing ALL OK, real SG90 fits both pockets (top skin R 1.1 / L 0.96 mm), mockups hit nothing.
- 2026-11-23 checked the 1.36 m wing (live): 0 collisions among 23 wing parts; 4 tube holes continuous and straight, blind stops at +/-463.3 unchanged, no plastic in the tube paths, walls only thin in tiny spots (<30 mm3 each); 8 center keys fit with 0.25 mm play; every piece fits the bed (tallest 217 mm standing); servos fit. Not checked: tip-joint screws, floating islands, strength by test.
- 2026-11-23: bomb shoot gone, all 3 studios build OK. Added the pod wire hole through the body's wing shelf (12x7 mm at y -128.4); the path from pod to cabin is now open (0 mm3 plastic), and the cockpit hits no wing part. Doors swing 0-100 deg with no collisions (touch at 110), but the open gap is only 21.6 mm (drop channel ~22 mm): use seed balls 15 mm or smaller. Closed doors/cranks reach 46 mm below the belly and open doors 58 mm: ground clearance needs the real gear height measured.
- 2026-11-23: door hinge pin holes 2.3 -> 2.0 mm (1.2 mm steel wire, like the ailerons). Rear bay re-laid for an SG90 (tabs cut off, zip tie through 2 floor slots): shaft at (0,-44) through a 12.6 mm hole, one web at x -9.5..-8.5, IR window moved to (12.2,-35.5) with front/back zip slots. Checks: pod 1 piece, SG90 fits (0.4 mm clearance except ~0.2 at the rear bottom edge), IR board fits, horn r6 clear, pod hits no other part, wing ALL OK. Floor bridge now ~26 mm.

## Nov 23 night: pointed wing ribs + print split
- wing.fs: every flat internal rib in R1/R2/R3/L1/L2/L3 is now a row of 45-degree roofs between the chordwise walls (skin, webs at 30/40/62/78%, + 28/58% in the tip). Peaks kept >= 6 mm below the print joints.
- Checked: 0 islands, widest internal bridge ~10 mm (was ~24), tubes/servo mockups clear, 10 mm rod passes the servo-wire tunnel both sides, +4.9 cm3 total.
- Print set: ~/Downloads/GreenTech v7 PRINT Nov 23 — per-person folders + zips (Jeremy H2C LW wing; Kevin KE LW body+tail; Ethan P1S PLA hinged parts x2; Logan KE PLA keys/pegs/covers/lid/motor guard x2). Hole test strip for the Bambus.
- Nov 23 late: hole audit of all parts. Gear holes 2.75 (wing + nose), M3 guard/firewall/motor holes 3.6, hatch hinge pins 2.0 for 1.2 steel wire, servo cover holes 2.6, R1 gear block extended to the farther rear tube so R1 ~= L1 (3 cm3 apart).
- Nov 23 late: Kevin's Ender fit test: tube 8.7 good (8.5 snug, 8.9 wiggle); 1.2 wire 2.0 good; 2 mm rod 2.75 best; GEAR WIRE IS ~3 mm (fits only the 3.2-3.8 row, best 3.4). Gear holes -> 3.4 (wing R1/L1 + nose), clamp pilots moved to 2.5 mm off axis (~0.4-0.5 mm bite). Bambu-printed hinge holes (aileron/wing knuckles, horns, pod/door pins, door crank) -> 1.8. Final per-person zips rebuilt; Jeremy also prints Nose + Cockpit (2 LW rolls). Unresolved: the stab needs a 3 mm carbon rod (300 mm) that Kevin doesn't have.
- Nov 23 late: stab joiner changed to ONE 2 mm carbon rod x 300 mm (holes 2.75, cone stop unchanged; 300-301 mm rods fit). Only Kevin's stab files changed.
- Nov 24 night: overhang audit with a NEW checker (check scripts/ovh2.py: flags islands, cantilevers attached on one side, and bridges longer than ~16 mm; the old islands check missed sideways bars). Sealed parts fixed in CAD: wing tab-block + servo-pad 45-degree wedges, aileron/elevator outboard TE corners extended (45-degree end faces, hinge ends unchanged), fin cap underside sloped 45 degrees (rudder area 6071 -> 4625 mm2), rudder hinge pin 1.9 mm for 1.2 steel wire. Open parts (Nose, Cockpit, Cabin, Tail cone, Tail, hatches, pod, seed doors) print with slicer TREE supports. Final v2 zips rebuilt with supports ON/OFF per part.
- Nov 24: I chose the FULL rudder back; fin prints with a painted support under the cap only (sealed fin, no global supports). Rudder pin 1.9 for 1.2 steel wire kept.
- Nov 25: Cabin print failed: organic TREE supports in LW-PLA snapped. Fix: cabin tray guide posts lean 45 deg; 45-deg ribs (every 15 mm) under the cockpit ESC plate (st 240) and wing shelf (st 282). Body parts now use NORMAL supports only, which land outside (behind hatch openings + wing saddle). Tail cone printed fine.
- Nov 25: leaning tray posts rubbed both pushrods in front of the eyelets. Tray-post eyelet holes now +/-14 mm along the rod: both rods (2.0 and 2.4 mm tested) clear, each post still wraps its rod.
- Nov 25: tried 45-deg webs to hold the belly strip behind the wing TE; useless (the wing TE sits between shelf and strip), reverted. That strip is supported with a PAINTED support only (support off + enforcer).
- Nov 25: I didn't like the angled elevator ends -> straight elevators restored; Stab L/R print with a painted support under the tip over the elevator gap. Cabin belly strip: painted support only.
- Nov 25: ailerons straight again (I want tight straight gaps everywhere); R3/L3 tips need a painted support over the aileron gap.

## Nov 25 - first real weights (LW-PLA, Kevin Ender)
- Stab L 19 g, Stab R 19 g, Stab center 11 g (49 g total; file-based upper estimate was ~70 g). Prints feel sturdy. Profile: Polymaker LW-PLA, flow 0.98.

## Nov 28: the Tail tore, Tail v3
- My PETG Tail reprint tore at the front ring when I pulled the supports out. PETG supports weld to PETG. I checked the file: the Tail needs NO supports, so Tail v3 prints with supports off.
- The battery strap couldn't pass under the battery floor because a center rib was in the way. I cut a slit in the floor from the top and trimmed the side ribs.

## Nov 29: wing keys, gyro research, elevator trouble
- Printed the 8 wing keys (top keys have holes 9 mm apart, bottom keys 17 mm).
- The elevators were stiff, squeaked, and the left one lagged behind the right. The carbon rod twists about 15x more than steel wire would over the ~130 mm from the horn to the left elevator. Lube helped the squeak but not the lag.

## Nov 30: elevators v8
- My dad took the elevators off. Super glue doesn't stick to the smooth carbon rod or fill the gap, so I switched to epoxy on a sanded rod.
- Measured the old files: the elevator knuckle ends were only 0.2 mm from the stab, so the plastic rubbed. v8: 0.8 mm end gaps, 0.55 mm around, knuckles 3.9 mm wide, 3 glue windows per elevator. The stab files didn't change (checked: 0 difference). Swing is clear to 49 degrees both ways, and the overhang check shows 0 problems.
- Stab L broke and got reprinted. The painted support under the tip grew through the hinge knuckle slots, and that print was ruined. Rule now: paint support only 5 mm or more behind the knuckles, and check the preview for support near any hole. Never melt holes; drill them with a 2.5 mm bit by hand.
- Made a crash-test plate (2 hollow balls + 2 tubes, 1 mm skin) to test a rubber spray against bare plastic.

## Dec 1: sim with the RadioLink
- My FlySky radio eats AA batteries, so I hooked my dad's RadioLink R8EF receiver to the ESP32 sim bridge (CH1-4 signal to GPIO 4-7, power from 3V3). The receiver has to be in PWM mode (red light). The RadioLink sends left-stick up/down on CH2, so in the sim: throttle = axis 2 (inverted), elevator = axis 3, aileron = axis 1, rudder = axis 4, and pitch + yaw inverted.
- Everything on the elevators and Stab L is glued with epoxy and drying.
