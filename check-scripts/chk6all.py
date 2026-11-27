import glob, json, sys, numpy as np, manifold3d as m3
from geo import load, cyl, box
P={f:load(f) for f in sorted(glob.glob('W6_*.stl')+glob.glob('B6_*.stl')+glob.glob('T6_*.stl'))}
printed={k:v for k,v in P.items() if 'MOCKUP' not in k}
print('parts',len(printed))
# 1 collisions
ks=list(printed); hits=[]
bb={k:printed[k].bounding_box() for k in ks}
for i in range(len(ks)):
    for j in range(i+1,len(ks)):
        a,b=bb[ks[i]],bb[ks[j]]
        if any(a[q]>b[q+3] or b[q]>a[q+3] for q in range(3)): continue
        v=(printed[ks[i]]^printed[ks[j]]).volume()
        if v>0.01: hits.append((ks[i],ks[j],round(v,2)))
print('COLLISIONS',hits)
# 2 tubes
W=m3.Manifold.batch_boolean([v for k,v in printed.items() if k.startswith('W6_') and 'key' not in k and 'cover' not in k],m3.OpType.Add)
for f,s,A,B in json.load(open('tubes_v4.json')):
    A=np.array(A);B=np.array(B); d=(B-A)/np.linalg.norm(B-A)
    print('tube',f,s,'path plastic',round((cyl(A+d*0.5,B-d*0.5,4.0)^W).volume(),2),'wall ring missing',round(((cyl(A+d*2,B-d*2,5.65)-cyl(A,B,4.35))-W).volume(),1),'(~74 is mesh noise)')
# 3 keys + pegs fit
for k,K in printed.items():
    if 'key' in k or 'peg' in k:
        others=W if k.startswith('W6_') else m3.Manifold.batch_boolean([v for kk,v in printed.items() if kk.startswith('T6_') and 'peg' not in kk],m3.OpType.Add)
        b=K.bounding_box()
        print(k.split('6_')[1][:-4],'size',[round(b[q+3]-b[q],1) for q in range(3)],'| overlap',round((K^others).volume(),3),'| plastic within 0.25 mm',round((box(b,0.25)^others).volume(),2),'| holes(genus)',K.genus())
json.dump({k:[float(x) for x in v.bounding_box()] for k,v in P.items()},open('bbox6.json','w'))
