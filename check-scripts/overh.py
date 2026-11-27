import sys, numpy as np
from islands2 import load, orient
def over(M, thr=0.75):
    m=M.to_mesh(); v=np.array(m.vert_properties)[:,:3]; t=np.array(m.tri_verts)
    a,b,c=v[t[:,0]],v[t[:,1]],v[t[:,2]]; n=np.cross(b-a,c-a); ar=np.linalg.norm(n,axis=1)/2; n=n/np.maximum(ar[:,None]*2,1e-12)
    zc=(a[:,2]+b[:,2]+c[:,2])/3
    sel=(n[:,2]< -thr)&(zc>0.3)
    # cluster by 2mm height bands
    bands={}
    for z,A in zip(zc[sel],ar[sel]): k=int(z//2)*2; bands[k]=bands.get(k,0)+A
    big=sorted([(k,round(A,1)) for k,A in bands.items() if A>3])
    return round(ar[sel].sum(),1), big
if __name__=='__main__':
    for arg in sys.argv[1:]:
        f,ax=arg.rsplit(':',1); M=orient(load(f),ax); tot,big=over(M); print(f.split('/')[-1],ax,'overhang mm2',tot); print('   ',big[:20])
