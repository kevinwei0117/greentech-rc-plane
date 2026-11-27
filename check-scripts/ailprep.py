import sys,struct,numpy as np, manifold3d as m
from islands2 import load
def save(M,f,title):
    me=M.to_mesh(); V=np.array(me.vert_properties)[:,:3]; F=np.array(me.tri_verts); T=V[F]
    n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); n/=np.linalg.norm(n,axis=1,keepdims=True)+1e-12
    rec=np.zeros(len(T),dtype=np.dtype([('n','<3f4'),('v','<9f4'),('x','<u2')])); rec['n']=n; rec['v']=T.reshape(-1,9)
    open(f,'wb').write(title.encode().ljust(80,b' ')+struct.pack('<I',len(T))+rec.tobytes())
def tris(M):
    me=M.to_mesh(); V=np.array(me.vert_properties)[:,:3]; F=np.array(me.tri_verts); T=V[F]
    n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); a=np.linalg.norm(n,axis=1)/2; n=n/(2*a[:,None]+1e-12); return T,n,a
def rot_to(u,v):
    u=u/np.linalg.norm(u); v=v/np.linalg.norm(v); c=np.cross(u,v); s=np.linalg.norm(c); d=np.dot(u,v)
    if s<1e-9: return np.eye(3)
    k=c/s; K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]]); ang=np.arctan2(s,d)
    return np.eye(3)+np.sin(ang)*K+(1-np.cos(ang))*K@K
def apply(M,R,t=(0,0,0)):
    A=np.zeros((3,4)); A[:,:3]=R; A[:,3]=t; return M.transform(A.tolist())
def lay_top_down(M):
    T,n,a=tris(M); sel=n[:,2]>0.6
    nt=(n[sel]*a[sel,None]).sum(0); nt/=np.linalg.norm(nt)
    R=rot_to(nt,np.array([0,0,-1.0])); M2=apply(M,R)
    # check flatness: lowest faces
    b=M2.bounding_box(); M2=M2.translate([-(b[0]+b[3])/2,-(b[1]+b[4])/2,-b[2]])
    return M2, np.degrees(np.arccos(-(-nt[2]) if False else nt[2]))
if __name__=='__main__':
    for s in 'RL':
        A=load('W_Aileron_%s.stl'%s); A2,tilt=lay_top_down(A)
        # how far each part of the top face is off the bed: distance of downward faces near bed
        T,n,a=tris(A2); low=(n[:,2]<-0.9); zc=T[low].mean(1)[:,2]
        print(s,'tilt %.1f deg'%tilt,'bbox',[round(x,1) for x in A2.bounding_box()],'down-face z spread: ',np.round(np.percentile(zc,[0,25,50,75,95,100]),2), 'area on bed(<0.05mm) %.0f mm2 of %.0f'%(a[low][zc<0.05].sum(),a[low].sum()))
        save(A2,'A_%s_flat.stl'%s,'flat')
