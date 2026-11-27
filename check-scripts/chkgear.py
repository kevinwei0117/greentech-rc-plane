import sys,numpy as np, manifold3d as m3
from islands2 import load, orient, islands
from geo import cyl
pre=sys.argv[1]
for side,s in [('R',1),('L',-1)]:
    M=load(pre+f'Wing_{side}1_root.stl')
    g=140*s; gy=-63.2091; zl=-51.5269
    wire=cyl([g,gy,zl-16],[g,gy,-28.4],1.05)
    ring=cyl([g,gy,zl-13.9],[g,gy,-29],3.3)-cyl([g,gy,zl-16],[g,gy,-27],1.3)
    top=cyl([g,gy,-28.0],[g,gy,-26.9],1.3)  # must be plastic above the hole end (blind)
    print(side,'wire path plastic',round((wire^M).volume(),3),'| ring missing',round((ring-M).volume(),2),'of',round(ring.volume()),'| blind cap plastic',round((top^M).volume(),2),'of',round(top.volume(),2))
    scr=cyl([s*150,gy+2,zl-7],[s*134,gy+2,zl-7],1.0)
    sring=cyl([s*149,gy+2,zl-7],[s*135,gy+2,zl-7],3.0)-cyl([s*151,gy+2,zl-7],[s*133,gy+2,zl-7],1.3)
    wirebite=(cyl([s*150,gy+2,zl-7],[s*134,gy+2,zl-7],1.3)^wire).volume()
    print('   clamp pilot clear',round((scr^M).volume(),3),'| screw wall missing',round((sring-M).volume(),2),'of',round(sring.volume()),'| bite into wire',round(wirebite,2),'mm3')
    b=M.bounding_box(); print('   bbox',[round(v,1) for v in b])
