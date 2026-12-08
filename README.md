Onshape (my CAD): https://cad.onshape.com/documents/eccbbccfc206dbbafecff0ff/w/12914e8a107c7de16e6711c6/e/01156038032d9cb7d9d406a1

# GreenTech RC Plane

This is my 3D printed RC plane. I designed the plane myself, and the Onshape CAD is a rough model that shows its overall shape.  the printed plane though is got help from ai. I’m building it with my dad, and my friends helped print the parts on four different printers. the plane is already printed we plaen on frlying it osmetime this weak.

I want to use the plane to carry a small science pod with an IR thermometer and GPS. It should record ground temperatures so I can make a heat map of a field. I’d also like to add a seed drop bay later. this is if the plane actually flys though

## Pictures

The Onshape link at the top opens my rough 3D model.

![My Onshape model](docs/images/my-cad.png)

There is no custom PCB in this project. I’m using store-bought boards and wiring them together.

![Wiring schematic](docs/images/wiring.svg)

## What broke on v1

The elevators on v1 squeaked and didn’t move together properly. I changed the design for v8 by making the gaps bigger and adding glue windows. I printed the new elevators and glued them on. I know its a lot of versions but it is becaues I kep tfindihgn erros inthe cad and also after some parts were done pritng ing I found internal supports beig put on the isnde and such. 

## Printing and what I learned

We printed the parts on my Ender 3 V3 KE and my friends’ Bambu printers. I learned that the holes came out about 0.3 to 0.4 mm too small, so I printed a test strip and adjusted the hole sizes before printing the rest. So then wehn we put in the carbonr odes and liek the weires and steel wires the holes would fit snug if I wanted it to and have a loose touch to it on th leevators and also the ruder so it can spin freely.

I keep supports off inside sealed parts like the wing, stabilizer, and fin. If a part needs support, I only add a small amount and keep it away from hinges and holesn because supports in those spots can get stuck or stop the parts from fitting.

For this plane, I swithced frok regular pla to  using LW-PLA for the big parts to keep them light, and regular PLA for hinges, keys, pegs, and control surfaces where the fit needs to be more exact. I didn’t use PETG for the main airframe in this version mostly ecaue I dont have a lot of petg snd also becaues no parts needded it to be suprt sturdy.

## Electronics

The plane setup includes a Radial 2218 1180 kV motor, a 40 A ESC, a 10x4.5 propeller, a 4S 1500 mAh LiPo battery, a FlySky FS-TH9X radio, and servos for the controls.

The science pod with its IR thermometer and GPS is still a future addition. I also made a separate flight simulator joystick using an ESP32-S3 and an RC receiver. My dad’s RadioLink R8EF is used with the simulator.

## What’s next

Next I need to  check the electronics, and balance the plane. and adf the landing gear. The first flight is planned for Wednesday but we have some conflicts with some friends and stuff about coming and stuff so its either going to be wednesday friday or msot likely saturday. 
