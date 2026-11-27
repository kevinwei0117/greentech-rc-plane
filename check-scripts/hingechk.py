import numpy as np, manifold3d as m
from islands2 import load
ax={}
for l in open('axes.txt'):
    p=l.strip().split(';')
    if len(p)==7: ax[p[0]]=(np.array(list(map(float,p[1:4]))),np.array(list(map(float,p[4:7]))))
def ins(M,p,s=0.2):
    b=m.Manifold.cube([s,s,s]).translate(np.array(p)-s/2); return (b^M).volume()>0.3*s**3
for nm,hatch,body in [('Canopy hatch','B_Canopy_hatch.stl',['B_Fuselage_2_-_Cockpit.stl','B_Fuselage_3_-_Cabin.stl']),('Battery hatch','B_Battery_hatch.stl',['B_Fuselage_1_-_Nose.stl','B_Fuselage_2_-_Cockpit.stl'])]:
    o,d=ax[nm]; d=d/np.linalg.norm(d); H=load(hatch); B=m.Manifold.batch_boolean([load(b) for b in body],m.OpType.Add)
    # perpendicular directions
    e1=np.cross(d,[0,0,1.0]); e1/=np.linalg.norm(e1); e2=np.cross(d,e1)
    hb=H.bounding_box(); 
    ts=np.arange(-40,240,0.25)
    rows=[]
    for t in ts:
        c=o+d*t
        if not (hb[1]-15<c[1]<hb[4]+15): continue
        centre=ins(H,c,0.3) or ins(B,c,0.3)
        # ring at r=1.4 (should be plastic in a knuckle), bore wall r=1.05 (must be empty for a 2.1 effective hole)
        r14h=sum(ins(H,c+1.45*(np.cos(a)*e1+np.sin(a)*e2),0.15) for a in np.linspace(0,2*np.pi,8,endpoint=False))
        r14b=sum(ins(B,c+1.45*(np.cos(a)*e1+np.sin(a)*e2),0.15) for a in np.linspace(0,2*np.pi,8,endpoint=False))
        r10=sum(ins(H,c+1.0*(np.cos(a)*e1+np.sin(a)*e2),0.1) or ins(B,c+1.0*(np.cos(a)*e1+np.sin(a)*e2),0.1) for a in np.linspace(0,2*np.pi,8,endpoint=False))
        tag='H' if r14h>=6 else ('B' if r14b>=6 else ('X' if centre else '.'))
        if r10>0 and tag in 'HB': tag=tag.lower()  # bore narrower than 2.0
        rows.append((t,tag))
    # compress
    segs=[]; 
    for t,tag in rows:
        if segs and segs[-1][2]==tag: segs[-1][1]=t
        else: segs.append([t,t,tag])
    print(nm,'along the hinge axis (H=hatch knuckle, B=body knuckle, .=air, X=plastic blocking the pin path, lowercase=bore under 2.0 mm):')
    print('   ',' '.join(f'{s[2]}[{s[0]:.1f}..{s[1]:.1f}]' for s in segs))
    gaps=[s for s in segs if s[2]=='.' and s[1]-s[0]<3]
    print('    knuckle gaps (mm):',[round(s[1]-s[0]+0.25,2) for s in gaps])
    # min clearance hatch-body at 0 deg: grow hatch
    for g in [0.2,0.3,0.4]:
        print(f'    hatch-body overlap if hatch grown {g} mm:',round((H.offset(g) if hasattr(H,'offset') else H)^B and 0,1) if False else '', end='')
    print()
