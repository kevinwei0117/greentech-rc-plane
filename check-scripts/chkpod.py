import numpy as np, manifold3d as m3, glob
from geo import load, cyl, box
from islands2 import orient, islands
P=load('W8_Mission_pod_camera_sensor_.stl'); C=load('W8_Wing_center.stl')
b=P.bounding_box(); zt=b[5]
print('pod size',[round(b[q+3]-b[q],1) for q in range(3)],'vol',round(P.volume()/1000,2),'cm3, pieces',len(P.decompose()))
others=m3.Manifold.batch_boolean([load(f) for f in glob.glob('W6_*.stl')+glob.glob('B7_*.stl')+glob.glob('B6_*.stl')+glob.glob('T6_*.stl') if 'Mission' not in f and 'Wing_center' not in f]+[C],m3.OpType.Add)
print('pod vs all other parts',round((P^others).volume(),3))
print('upside-down islands',islands(orient(P,'-z')))
# camera: RunCam Thumb Pro ~41.5 x 20.5 x 14.5, lens on the front face, tilted 10 deg down, front at the window
def tilted_box(L,W,H,front_y,zc,tilt):
    B=m3.Manifold.cube([W,L,H]).translate([-W/2,0,-H/2])
    B=B.rotate([-tilt,0,0])
    return B.translate([0,front_y,zc])
cam=tilted_box(41.5,20.5,14.5,-138.6,zt-8.2,10)
print('camera box hits pod:',round((cam^P).volume(),2),'| camera span y',[round(v,1) for v in cam.bounding_box()[1::3]],'z',[round(v,1) for v in (cam.bounding_box()[2],cam.bounding_box()[5])])
# IR sensor module 17 x 11 x 5 on the bottom over the window at y -85; PM sensor 38 x 35 x 12 against the top behind the camera; ESP32 board 21x18x5; GPS 15x15x6
irs=box([-8.5,-90.5,zt-24.6,8.5,-79.5,zt-19.6])
pm=box([-19,-96,zt-12.3,19,-61.5,zt-0.3])
esp=box([-10.5,-96,zt-19,10.5,-78,zt-14])
gps=box([-6,-77,zt-19.5,9,-62,zt-13.5])
for n,B in [('IR thermometer (over the down window)',irs),('PM2.5 sensor PMSA003I',pm),('ESP32 logger',esp),('GPS',gps)]:
    print(f'{n:38s} hits pod {round((B^P).volume(),2)} | hits camera {round((B^cam).volume(),2)}')
print('pm vs esp',round((pm^esp).volume(),2),'esp vs ir',round((esp^irs).volume(),2),'gps vs pm',round((gps^pm).volume(),2))
for (px,py) in [(-16,-124),(16,-124),(0,-56)]:
    print(f'screw ({px},{py}): path clear {round((cyl([px,py,b[2]-1],[px,py,zt+0.2],1.5)^P).volume(),3)}, insert hole open {round((cyl([px,py,-58.05],[px,py,-51.6],2.0)^C).volume(),2)}, head seat depth from top {6}')
