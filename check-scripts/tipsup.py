import sys, numpy as np, manifold3d as m
from islands2 import load, orient
from ailprep import save, tris
f,ax,out=sys.argv[1],sys.argv[2],sys.argv[3]
M=orient(load(f),ax); b=M.bounding_box(); M=M.translate([-(b[0]+b[3])/2,-(b[1]+b[4])/2,0])
T,n,a=tris(M); zc=T.mean(1)[:,2]
sel=(n[:,2]<-0.75)&(zc>1.0)
# group downward facets into 2 mm height bands, keep big ones
bands={}
for i in np.where(sel)[0]: bands.setdefault(int(zc[i]//2),[]).append(i)
sups=[]
for k,idx in sorted(bands.items()):
    A=a[idx].sum()
    if A<40: continue
    zmin=T[idx][:,:,2].min()
    polys=[[(p[0],p[1]) for p in t] for t in T[idx]]
    cs=m.CrossSection.batch_boolean([m.CrossSection([pp]) if m.CrossSection([pp]).area()>0 else m.CrossSection([pp[::-1]]) for pp in polys],m.OpType.Add)
    # keep only the part of the footprint with NOTHING of the part below it (open to the bed), 0.5 mm clear sideways
    below=m.CrossSection.batch_boolean([M.slice(z) for z in np.arange(0.1,zmin-0.4,0.5)],m.OpType.Add)
    free=(cs - below.offset(0.5,m.JoinType.Round)).offset(-0.3,m.JoinType.Miter)
    if free.area()<5: print('band',k*2,'area',round(A),'no free footprint'); continue
    # snap-off: 0.8 mm walls every 2.5 mm across the free footprint (lighter than a solid block)
    fb=free.bounds(); walls=[]
    for y in np.arange(fb[1]+0.4,fb[3],2.5):
        strip=m.CrossSection.square([fb[2]-fb[0]+2,0.8]).translate([fb[0]-1,y-0.4]) ^ free
        if strip.area()>0.3: walls.append(strip)
    frame=free - free.offset(-0.8,m.JoinType.Miter)
    sec=m.CrossSection.batch_boolean(walls+[frame],m.OpType.Add)
    P=m.Manifold.extrude(sec,zmin-0.3)
    print('band %d mm: downward area %.0f mm2 at z=%.1f, support footprint %.0f mm2, clash %.3f mm3'%(k*2,A,zmin,free.area(),(P^M).volume()))
    sups.append(P)
if sups: M=M+m.Manifold.batch_boolean(sups,m.OpType.Add)
save(M,out,'GreenTech print file, pre-oriented, built-in snap-off supports')
print('bbox',[round(x,1) for x in M.bounding_box()])
