import sys,numpy as np, manifold3d as m3
from islands2 import load
from chk4 import cyl
pre=sys.argv[1]
C=load(pre+'Wing_center.stl')
for side,s in [('R',1),('L',-1)]:
    W=load(pre+f'Wing_{side}1_root.stl'); both=C+W
    for t in ['top','bottom']:
        K=load(pre+f'Wing_key_{side}_{t}.stl'); b=K.bounding_box()
        yc=(b[1]+b[4])/2; z0,z1=b[2],b[5]
        grown=m3.Manifold.cube([b[3]-b[0]+0.5,b[4]-b[1]+0.5,b[5]-b[2]+0.5]).translate([b[0]-0.25,b[1]-0.25,b[2]-0.25])
        print(side,t,'key',[round(v,2) for v in b],'| key hits wing',round((K^both).volume(),3),'| plastic within 0.25 of key',round((grown^both).volume(),2),
              '| key half in centre',round(((C.bounding_box()[0]<=b[0]) or True) and (K^m3.Manifold.cube([200,400,400]).translate([-100 if s>0 else -100,-200,-200]) ^ m3.Manifold.cube([65,400,400]).translate([0 if s>0 else -65,-200,-200])).volume()/K.volume(),2))
        # screw holes: find key pilot centres by probing
        for xo in ([4.5] if t=='top' else [8.5]):
            for e in [-1,1]:
                x=s*65+e*xo
                top= t=='top'
                a=[x,yc,(z1+8) if top else (z0-8)]; z_end=(z0-12.7+ (z1+8-z1)) if top else 0
                # path of a 2.8 mm screw from the outer skin, 12.7 long
                skin_z = None
                # find the skin: march from outside inwards until plastic
                zz=np.arange(z1+12, z1-30, -0.2) if top else np.arange(z0-12, z0+30, 0.2)
                for z in zz:
                    probe=m3.Manifold.cube([0.3,0.3,0.3]).translate([x-1.9-0.15,yc-0.15,z-0.15])
                    if (probe^both).volume()>0.01: skin_z=z; break
                clr=cyl([x,yc,skin_z+(1 if top else -1)],[x,yc,(z1+0.1) if top else (z0-0.1)],1.6)
                pil=cyl([x,yc,z0+0.05],[x,yc,z1-0.05],1.2)
                print('    screw x',round(x,1),'skin at z',round(skin_z,1),'| clearance path plastic',round((clr^both).volume(),3),'| key pilot plastic',round((pil^K).volume(),3),'| screw length to key far side',round(abs(skin_z-(z0 if top else z1)),1))
