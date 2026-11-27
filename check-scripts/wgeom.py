import numpy as np
D=np.radians
halfW=65; halfSpan=610; cR=200; cT=100; leSt=340
yLE=leSt-482.5
def yt(f,t,c): return 5*t*(0.2969*np.sqrt(f)-0.126*f-0.3516*f**2+0.2843*f**3-0.1015*f**4)+f*(0.3/c)
def camb(f):
    m,p=0.02,0.4
    return m/p**2*(2*p*f-f*f) if f<p else m/(1-p)**2*((1-2*p)+2*p*f-f*f)
bellyZ=-58
root=dict(x=halfW,c=cR,yLE=yLE,zPiv=0,ang=D(3),t=0.14)
def toS(s,p):
    dY=p[0]-0.3*s['c']; dZ=p[1]; cs,sn=np.cos(s['ang']),np.sin(s['ang'])
    return np.array([s['yLE']+0.3*s['c']+dY*cs+dZ*sn, s['zPiv']-dY*sn+dZ*cs])
# zPiv so lowest point on belly
fs=np.linspace(0,1,400)
low=min(toS(root,(f*cR,(camb(f)-yt(f,0.14,cR))*cR))[1] for f in fs)
root['zPiv']=bellyZ-low
tip=dict(x=halfSpan,c=cT,yLE=yLE+0.35*(cR-cT),zPiv=root['zPiv']+(halfSpan-halfW)*np.tan(D(4)),ang=D(1),t=0.11)
def sec(x):
    f=(x-root['x'])/(tip['x']-root['x'])
    return {k:root[k]+(tip[k]-root[k])*f for k in root}|{'x':x}
def pt3(s,xs,f,dz):
    q=toS(s,(f*s['c'],dz)); return np.array([xs,q[0],q[1]])
def fromS(s,Y,Z):
    # inverse rotation -> chord frame (sx,sy)
    cs,sn=np.cos(s['ang']),np.sin(s['ang'])
    a=Y-(s['yLE']+0.3*s['c']); b=Z-s['zPiv']
    dY=a*cs-b*sn; dZ=a*sn+b*cs
    return dY+0.3*s['c'], dZ
def clearance(A,B,x0,x1,r):
    worst=(1e9,None)
    for x in np.linspace(x0,x1,200):
        P=A+(B-A)*((x-A[0])/(B[0]-A[0])); s=sec(x)
        sx,sy=fromS(s,P[1],P[2]); f=sx/s['c']
        up=(camb(f)+yt(f,s['t'],s['c']))*s['c']; lo=(camb(f)-yt(f,s['t'],s['c']))*s['c']
        cl=min(up-sy,sy-lo)-r
        if cl<worst[0]: worst=(cl,(round(x),round(f,3),round(up-lo,1)))
    return worst
def spar(f,xb_frac=0.78):
    xb=halfW+xb_frac*(halfSpan-halfW); sb=sec(xb)
    A=pt3(root,halfW,f,camb(f)*cR); B=pt3(sb,xb,f,camb(f)*sb['c']); return A,B
if __name__=='__main__':
    for f in [0.30,0.45,0.5,0.55,0.6,0.65]:
        A,B=spar(f)
        for xe in [428.3,463.3]:
            print(f,xe,'clear beyond 4.35 hole r:',clearance(A,B,halfW,xe,4.35))
