import sys,numpy as np, manifold3d as m3
from islands2 import load
from geo import cyl
pre=sys.argv[1]
def box(x0,x1,y0,y1,z0,z1): return m3.Manifold.cube([x1-x0,y1-y0,z1-z0]).translate([x0,y0,z0])
for side,s in [('R',1),('L',-1)]:
    W=load(pre+f'Wing_{side}2.stl'); C=load(pre+f'Servo_cover_{side}.stl')
    cb=C.bounding_box(); sx=s*(abs(cb[0]+cb[3])/2); pc=(cb[1]+cb[4])/2
    # plate inner face = top of the cover (flat) -> tab lower face
    zt=cb[5]
    X=lambda a,b: (min(s*a,s*b)+sx*0, max(s*a,s*b))
    def sbox(a,b,y0,y1,z0,z1):
        # chordwise servo: servo length along y, width along x
        return box(sx-5.9,sx+5.9,pc+a,pc+b,z0,z1)
    # SG90: body 22.5 x 11.8, 15.9 above the tab top face, tabs 32.2 x 11.8 x 2.5, 4.3 of body below the tabs, round boss r5.9 4 mm below that
    body_in = sbox(-11.25,11.25,0,0,zt+2.5,zt+2.5+15.9)
    tabs    = sbox(-16.1,16.1,0,0,zt,zt+2.5)
    body_out= sbox(-11.25,11.25,0,0,zt-4.3,zt)
    boss    = cyl([sx,pc+5.8,zt-8.3],[sx,pc+5.8,zt-4.3],5.9)
    servo=body_in+tabs+body_out+boss
    print(side,'servo hits wing',round((servo^W).volume(),2),'| hits cover',round((servo^C).volume(),2))
    # top skin left above servo
    up=sbox(-11.25,11.25,0,0,zt+18.4,zt+40)
    print('   plastic above servo (top skin) in its footprint',round((up^W).volume()/ (22.5*11.8),2),'mm average')
    # screws: SG90 tab holes at +/-13.95, a 2 mm screw 8 mm long from the cover
    for e in [-1,1]:
        y=pc+e*14
        scr=cyl([sx,y,zt-1.2],[sx,y,zt+6.8],1.0)
        grip=(cyl([sx,y,zt+2.6],[sx,y,zt+6.8],1.4)^W).volume()
        wall=cyl([sx,y,zt+2.6],[sx,y,zt+9.5],2.25)-cyl([sx,y,zt],[sx,y,zt+12],1.05)
        wm=(wall-W).volume()
        print('   wall 1.55 mm round the screw missing',round(wm,2),'mm3 of',round(wall.volume(),1))
        print('   tab screw: path through cover+wing hole clear',round((scr^(W+C)).volume(),3),' plastic for thread (r1.0-1.4 ring above tabs)',round(grip,1),'of',round(3.1416*(1.96-1)*4.2,1),'mm3')
    print('   cover size',[round(v,1) for v in cb],' hump depth below skin',round(cb[5]-1.2-cb[2],1))
