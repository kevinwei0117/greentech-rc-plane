import numpy as np, manifold3d as m
from ailprep import save, tris, rot_to, apply
from islands2 import load
def orient(A):
    # "lay flat": the largest flat face of the convex hull goes on the bed (that's the top skin)
    H=A.hull(); T,n,a=tris(H)
    best=None
    for i in np.argsort(-a)[:400]:
        same=(n@n[i]>0.9995)&(np.abs((T[:,0]-T[i,0])@n[i])<0.05)
        ar=a[same].sum()
        if best is None or ar>best[0]: best=(ar,n[i])
    nn=best[1]
    R=rot_to(nn,np.array([0,0,-1.0])); B=apply(A,R)
    # long axis along x
    T2,_,_=tris(B); P2=T2.reshape(-1,3)[:,:2]; c2=P2.mean(0); u2,s2,vt2=np.linalg.svd(P2-c2); ax=vt2[0]
    ang=-np.degrees(np.arctan2(ax[1],ax[0])); B=B.rotate([0,0,ang])
    b=B.bounding_box(); B=B.translate([-(b[0]+b[3])/2,-(b[1]+b[4])/2,0])
    # lowest point of the fitted top skin -> bed
    b=B.bounding_box(); B=B.translate([0,0,-b[2]])
    return B
def lowest(M,y,xs):
    R=M.rotate([90,0,0]); polys=R.slice(y).to_polygons(); h=np.full(len(xs),np.inf)
    for p in polys:
        p=np.array(p); x1=p[:,0]; z1=-p[:,1]; x2=np.roll(x1,-1); z2=np.roll(z1,-1)
        for a,b,c,d in zip(x1,x2,z1,z2):
            if a==b: continue
            lo,hi=min(a,b),max(a,b); mm=(xs>=lo)&(xs<hi)
            if mm.any(): h[mm]=np.minimum(h[mm],c+(xs[mm]-a)*(d-c)/(b-a))
    return h
import sys
GAP=0.3; WALL=0.8; PITCH=2.5; SIDE=0.6
def prep(src,dst,title):
        A=load(src); A0=orient(A); bb=A0.bounding_box()
        # 1) flat base: fill everything under material that exists below 1.0 mm
        secs=[A0.slice(z) for z in np.arange(0.05,1.01,0.1)]
        cs=m.CrossSection.batch_boolean(secs,m.OpType.Add); base=m.Manifold.extrude(cs,1.0)
        # 2) snap-off walls under the rest (faces higher than 1 mm above the bed)
        xs=np.arange(bb[0]+0.6,bb[3]-0.6,0.25); walls=[]
        for yk in np.arange(bb[1]+1.2,bb[4]-1.2,PITCH):
            hs=np.min([lowest(A0,yy,xs) for yy in np.linspace(yk-WALL/2-SIDE,yk+WALL/2+SIDE,5)],axis=0)
            k=int(SIDE/0.25); hp=np.pad(hs,k,constant_values=np.inf); hmin=np.min([hp[i:i+len(hs)] for i in range(2*k+1)],axis=0)
            top=hmin-GAP; ok=np.isfinite(top)&(hmin>1.2)
            i=0
            while i<len(xs):
                if not ok[i]: i+=1; continue
                j=i
                while j+1<len(xs) and ok[j+1]: j+=1
                if j-i>=3:
                    pts=[(xs[i],0.0)]+[(xs[q],top[q]) for q in range(i,j+1)]+[(xs[j],0.0)]
                    w=m.Manifold.extrude(m.CrossSection([pts[::-1]]),WALL).rotate([90,0,0]).translate([0,yk+WALL/2,0]); walls.append(w)
                i=j+1
        W=m.Manifold.batch_boolean(walls,m.OpType.Add) if walls else m.Manifold()
        out=(A0+base+W).rotate([0,0,45]); b=out.bounding_box(); out=out.translate([-(b[0]+b[3])/2,-(b[1]+b[4])/2,-b[2]])
        print(dst,'tilt-fit bbox',[round(x,1) for x in out.bounding_box()],'base %.2f cm3 walls %d (%.2f cm3) wall-part overlap %.3f'%(base.volume()/1000,len(walls),W.volume()/1000,(W^A0).volume()))
        save(out,dst,title)
    
if __name__=='__main__':
    prep(sys.argv[1],sys.argv[2],sys.argv[3])
