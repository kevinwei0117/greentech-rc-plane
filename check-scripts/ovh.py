import sys,os,glob,numpy as np, manifold3d as m3
sys.path.insert(0,os.path.expanduser('~/Downloads/GreenTech handoff for Gemini/check scripts'))
from islands2 import load
ROT={'+z':[0,0,0],'-z':[180,0,0],'+x':[0,-90,0],'-x':[0,90,0],'+y':[90,0,0],'-y':[-90,0,0]}
def to_world(pt,ax,zmin):
    # inverse of: rotate(ROT[ax]) then translate z by -zmin
    p=m3.Manifold.cube([1e-3,1e-3,1e-3]).translate([pt[0],pt[1],pt[2]+zmin])
    R=ROT[ax]
    # inverse rotation: apply reversed euler (manifold rotates x then y then z)
    q=p.rotate([0,0,-R[2]]).rotate([0,-R[1],0]).rotate([-R[0],0,0])
    b=q.bounding_box(); return np.round([(b[0]+b[3])/2,(b[1]+b[4])/2,(b[2]+b[5])/2],1)
def scan(f,ax,D=6.0,minA=2.0):
    W=load(f); M=W.rotate(ROT[ax]); bb=M.bounding_box(); zmin=bb[2]; M=M.translate([0,0,-zmin]); top=bb[5]-bb[2]
    prev=None; out=[]
    for z in np.arange(0.3,top,0.2):
        cs=M.slice(z)
        if prev is not None:
            new=cs-prev.offset(0.25,m3.JoinType.Round)   # anything beyond ~50 deg overhang
            far=cs-prev.offset(D,m3.JoinType.Round)
            if far.area()>minA:
                for p in new.decompose():
                    fa=(p ^ far).area() if hasattr(p,'__xor__') else 0
                    if fa>minA:
                        b=p.bounds(); c=[(b[0]+b[2])/2,(b[1]+b[3])/2,z]
                        # contact: how many separate supported edges touch this new region
                        touch=(p.offset(0.4,m3.JoinType.Round) ^ prev)
                        out.append(dict(z=round(z,1),area=round(p.area(),1),far=round(fa,1),size=[round(b[2]-b[0],1),round(b[3]-b[1],1)],contacts=len(touch.decompose()),world=to_world(c,ax,zmin)))
        prev=cs
    return out
if __name__=='__main__':
    for arg in sys.argv[1:]:
        f,ax=arg.rsplit(':',1)
        r=scan(f,ax); print('==',os.path.basename(f),ax,len(r),'regions')
        for d in r[:25]: print('  ',d)
