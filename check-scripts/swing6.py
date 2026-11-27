import numpy as np, manifold3d as m
from islands2 import load
def rotM(axis_o, axis_d, ang):
    d=np.array(axis_d)/np.linalg.norm(axis_d); a=np.radians(ang)
    K=np.array([[0,-d[2],d[1]],[d[2],0,-d[0]],[-d[1],d[0],0]]); R=np.eye(3)+np.sin(a)*K+(1-np.cos(a))*K@K
    o=np.array(axis_o); t=o-R@o; A=np.zeros((3,4)); A[:,:3]=R; A[:,3]=t; return np.array(A)
ax={}
for l in open('axes.txt'):
    p=l.strip().split(';')
    if len(p)==7: ax[p[0]]=(tuple(map(float,p[1:4])),tuple(map(float,p[4:7])))
for nm,hatch,body in [('Canopy hatch','B_Canopy_hatch.stl',['B_Fuselage_2_-_Cockpit.stl','B_Fuselage_3_-_Cabin.stl']),('Battery hatch','B_Battery_hatch.stl',['B_Fuselage_1_-_Nose.stl','B_Fuselage_2_-_Cockpit.stl'])]:
    o,d=ax[nm]; H=load(hatch); Bd=m.Manifold.batch_boolean([load(b) for b in body],m.OpType.Add)
    test=np.array([o[0]+40,o[1],o[2],1.0]); sgn=1 if (rotM(o,d,5)@test)[2]>o[2] else -1
    res=[]
    for ang in [0,1,2,4,8,15,30,45,60,75,90,100]:
        I=H.transform(rotM(o,d,ang*sgn).tolist())^Bd; res.append('%d:%.2f'%(ang,I.volume()))
        if ang in (0,2,4,8) and I.volume()>0.05:
            for p in sorted(I.decompose(),key=lambda p:-p.volume())[:3]:
                b=p.bounding_box(); print('    @%d %.2f mm3 x %.1f..%.1f s %.1f..%.1f z %.1f..%.1f'%(ang,p.volume(),b[0],b[3],b[1]+482.5,b[4]+482.5,b[2],b[5]))
    print(nm,'sign',sgn,'overlap mm3 by angle:',' '.join(res))
