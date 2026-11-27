import sys,os,glob,numpy as np, manifold3d as m3
sys.path.insert(0,os.path.expanduser('~/Downloads/GreenTech handoff for Gemini/check scripts'))
sys.path.insert(0,os.path.dirname(__file__))
from islands2 import load
from ovh import ROT,to_world
def dmax(region,prev):
    lo,hi=0.0,80.0
    if (region-prev.offset(hi,m3.JoinType.Round)).area()>0.05: return 99
    for _ in range(12):
        mid=(lo+hi)/2
        if (region-prev.offset(mid,m3.JoinType.Round)).area()>0.05: lo=mid
        else: hi=mid
    return hi
def scan(M,ax,step=0.2):
    bb=M.bounding_box(); M=M.translate([0,0,-bb[2]]); top=bb[5]-bb[2]; zmin=bb[2]
    prev=None; out=[]
    for z in np.arange(0.3,top,step):
        cs=M.slice(z)
        if prev is not None:
            new=cs-prev.offset(0.25,m3.JoinType.Round)
            if new.area()>0.5:
                for p in new.decompose():
                    if p.area()<0.5: continue
                    d=dmax(p,prev)
                    if d<=2.0: continue
                    touch=(p.offset(0.4,m3.JoinType.Round) ^ prev)
                    nc=len([t for t in touch.decompose() if t.area()>0.05])
                    b=p.bounds()
                    out.append(dict(z=round(z,1),area=round(p.area(),1),reach=round(d,1),contacts=nc,size=[round(b[2]-b[0],1),round(b[3]-b[1],1)],world=to_world([(b[0]+b[2])/2,(b[1]+b[3])/2,z],ax,zmin)))
        prev=cs
    return out
def verdict(r):
    if r['contacts']==0: return 'ISLAND'
    if r['contacts']==1: return 'CANTILEVER' if r['reach']>3 else 'ok-small'
    return 'LONG BRIDGE' if r['reach']>8 else 'ok-bridge'
if __name__=='__main__':
    for arg in sys.argv[1:]:
        f,ax=arg.rsplit(':',1)
        r=scan(load(f).rotate(ROT[ax]),ax)
        bad=[x for x in r if verdict(x) not in ('ok-small','ok-bridge')]
        print('==',os.path.basename(f),ax,'problems',len(bad),'| all overhang regions',len(r),flush=True)
        for x in bad[:30]: print('   ',verdict(x),x,flush=True)
