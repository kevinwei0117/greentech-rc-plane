import glob,json,numpy as np, manifold3d as m3
from geo import load, cyl, box
from wgeom import *
W=m3.Manifold.batch_boolean([load(f) for f in glob.glob('W6_*.stl') if 'MOCKUP' not in f and 'key' not in f and 'cover' not in f],m3.OpType.Add)
keys={f:load(f) for f in glob.glob('W6_Wing_key_*.stl')}
T=json.load(open('tubes_v4.json'))
tubes=[]
for f,s,A,B in T:
    A=np.array(A);B=np.array(B); d=(B-A)/np.linalg.norm(B-A); tubes.append(cyl(A-d*2,B+d*2,4.35))
tubesU=m3.Manifold.batch_boolean(tubes,m3.OpType.Add)
def surfz(x,y,up):
    # find the wing surface z at (x,y) by probing the solid W from outside
    zs=np.arange(10,-80,-0.1) if up else np.arange(-80,10,0.1)
    for z in zs:
        if (box([x-0.05,y-0.05,z-0.05,x+0.05,y+0.05,z+0.05])^W).volume()>1e-4: return z
    return None
panelLen=610-65; ribs=[65,65+panelLen/3]; jointsX=[65+panelLen/3,65+panelLen*2/3]
screws=[]
chords={1:[0.25,0.655],-1:[0.455,0.655]}
for s in [1,-1]:
    for f in chords[s]:
        # centre keys: top screws at 65 +- 4.5, bottom at 65 +- 8.5 (y = key centre at the root section)
        y=pt3(root,65,f,0)[1]
        for top in [True,False]:
            for e in [-1,1]:
                x=s*(65+e*(4.5 if top else 8.5)); screws.append(('centre f%.3f %s x%.1f'%(f,'top' if top else 'bot',x),x,y,top))
        for xj in jointsX:
            sc=sec(xj+5); y=pt3(sc,xj+5,f,0)[1]
            for top in [True,False]:
                x=s*(xj+(3.5 if top else 7.0)); screws.append(('joint x%.0f f%.3f %s'%(xj,f,'top' if top else 'bot'),x,y,top))
cyls=[]
bad=0
for name,x,y,top in screws:
    z0=surfz(x,y,top)
    if z0 is None: print('NO SURFACE',name); bad+=1; continue
    z1=z0-12.7 if top else z0+12.7
    c=cyl([x,y,z0],[x,y,z1],1.1)
    cyls.append((name,c,x,y,z0,z1))
    t=(c^tubesU).volume()
    if t>0.01: print('HITS TUBE',name,round(t,2)); bad+=1
for i in range(len(cyls)):
    for j in range(i+1,len(cyls)):
        if abs(cyls[i][2]-cyls[j][2])>5 or abs(cyls[i][3]-cyls[j][3])>5: continue
        v=(cyls[i][1]^cyls[j][1]).volume()
        g=(cyl([cyls[i][2],cyls[i][3],cyls[i][4]],[cyls[i][2],cyls[i][3],cyls[i][5]],1.5)^cyl([cyls[j][2],cyls[j][3],cyls[j][4]],[cyls[j][2],cyls[j][3],cyls[j][5]],1.5)).volume()
        if v>0.001 or g>0.001: print('SCREWS MEET/TOUCH',cyls[i][0],'|',cyls[j][0],round(v,3),round(g,3)); bad+=1
# screw passes through a key that isn't its own? only allowed for the key it fastens: check depth inside keys
print('screws checked',len(cyls),'problems',bad)
