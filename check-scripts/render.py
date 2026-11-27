import sys, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
def tri(p):
    d=open(p,'rb').read(); n=int.from_bytes(d[80:84],'little')
    a=np.frombuffer(d[84:84+n*50],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]))
    return a['v'].reshape(-1,3,3).astype(float)
def render(files, out, views, clip=None, title=''):
    fig=plt.figure(figsize=(6*len(views),5.5))
    for k,(el,az) in enumerate(views):
        ax=fig.add_subplot(1,len(views),k+1,projection='3d')
        allT=[]
        for f,col in files:
            T=tri(f)
            if clip: 
                c=T.mean(1); T=T[(c[:,1]>clip[0])&(c[:,1]<clip[1])]
            n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); n/=np.linalg.norm(n,axis=1,keepdims=True)+1e-12
            L=np.array([0.4,-0.6,0.7]); L/=np.linalg.norm(L)
            sh=0.35+0.65*np.clip(n@L,0,1)
            cols=np.array(matplotlib.colors.to_rgb(col))[None,:]*sh[:,None]
            pc=Poly3DCollection(T,facecolors=cols,edgecolors='none'); ax.add_collection3d(pc); allT.append(T)
        A=np.concatenate(allT).reshape(-1,3); mn,mx=A.min(0),A.max(0); c=(mn+mx)/2; r=(mx-mn).max()/2
        ax.set_xlim(c[0]-r,c[0]+r); ax.set_ylim(c[1]-r,c[1]+r); ax.set_zlim(c[2]-r,c[2]+r)
        ax.view_init(el,az); ax.set_axis_off(); ax.set_box_aspect((1,1,1))
    fig.suptitle(title); plt.tight_layout(); plt.savefig(out,dpi=90)
if __name__=='__main__':
    render([('B_Fuselage_1_-_Nose.stl','#9cc3e0'),('B_Motor_guard.stl','#8fd16a')],'nose_now.png',[(10,-160),(20,-120),(0,-90)],clip=(-600,-280),title='current nose + motor guard')
