import numpy as np, manifold3d as m3
from islands2 import load
def cyl(a,b,r,n=40):
    a=np.array(a,float); b=np.array(b,float); d=b-a; L=np.linalg.norm(d)
    C=m3.Manifold.cylinder(L,r,r,n); z=d/L; ax=np.cross([0,0,1],z); s=np.linalg.norm(ax)
    if s<1e-9: R=np.eye(3) if z[2]>0 else np.diag([1,-1,-1])
    else:
        ax/=s; ang=np.arctan2(s,z[2]); K=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]]); R=np.eye(3)+np.sin(ang)*K+(1-np.cos(ang))*K@K
    return C.transform(np.hstack([R,a.reshape(3,1)]))
def box(b,g=0): return m3.Manifold.cube([b[3]-b[0]+2*g,b[4]-b[1]+2*g,b[5]-b[2]+2*g]).translate([b[0]-g,b[1]-g,b[2]-g])
