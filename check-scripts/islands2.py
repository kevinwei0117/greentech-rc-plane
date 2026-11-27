import sys, numpy as np, manifold3d as m3
def load(p):
    d=open(p,'rb').read(); n=int.from_bytes(d[80:84],'little')
    a=np.frombuffer(d[84:84+n*50],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]))
    v=a['v'].reshape(-1,3).astype(np.float64)
    q=np.round(v,4); u,inv=np.unique(q,axis=0,return_inverse=True)
    return m3.Manifold(m3.Mesh(vert_properties=u.astype(np.float32),tri_verts=inv.reshape(-1,3).astype(np.uint32)))
def orient(M,axis):
    # rotate so that `axis` ('+x','-x','+z','-z','+y','-y') points up (+z)
    R={'+z':[0,0,0],'-z':[180,0,0],'+x':[0,-90,0],'-x':[0,90,0],'+y':[90,0,0],'-y':[-90,0,0]}[axis]
    M=M.rotate(R); b=M.bounding_box(); return M.translate([0,0,-b[2]])
def islands(M,step=0.2,minA=0.5):
    b=M.bounding_box(); zs=np.arange(b[2]+0.1,b[5],step); prev=None; out=[]
    for z in zs:
        cs=M.slice(z)
        if prev is not None:
            for piece in cs.decompose():
                if piece.area()<minA: continue
                ov=(piece ^ prev).area() if hasattr(piece,'__xor__') else m3.CrossSection.batch_boolean([piece,prev],m3.OpType.Intersect).area()
                if ov<1e-3: c=piece.bounds(); out.append((round(z,1),round(piece.area(),1),[round(x,1) for x in c]))
        prev=cs
    return out
if __name__=='__main__':
    M=load(sys.argv[1]); print('valid',M.status(),'vol',round(M.volume()/1000,1),'genus',M.genus())
    O=orient(M,sys.argv[2]); b=O.bounding_box(); print('bbox',[round(x,1) for x in b])
    I=islands(O); print('islands',len(I)); [print(' ',i) for i in I[:12]]
