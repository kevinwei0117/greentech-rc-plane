#!/usr/bin/env python3
"""GreenTech Onshape helper. Keys: env ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY, or a file onshape_keys.txt next to this script
(line 1 = access key, line 2 = secret key).
Usage:
  python3 onshape.py status   wing|body|tail            -> build status of the part studio (ALL OK or failing features + error text)
  python3 onshape.py download wing|body|tail FILE.fs    -> save the current FeatureScript code to a file
  python3 onshape.py upload   wing|body|tail FILE.fs    -> upload code to the Feature Studio, wait, print the build status
  python3 onshape.py parts    wing|body|tail            -> list parts
  python3 onshape.py export   wing|body|tail REGEX OUTPREFIX -> export STL of parts whose name matches REGEX (mm)
  python3 onshape.py version  "name"                    -> save an Onshape version
"""
import sys, os, json, base64, struct, time, re, ssl, urllib.request, urllib.parse
try:
    import certifi
    CTX=ssl.create_default_context(cafile=certifi.where())
except Exception:
    CTX=ssl.create_default_context()
DOC='5dec6fcca444a30bb0a83c15'; WS='a1ce96125f5472d8e2cb4967'
FS={'wing':'f2871397021a13d32914bc21','body':'4edb0474388cbd5ef2c0c333','tail':'d7feb4b1615f951f35f95f5e'}
PS={'wing':'91329cc09eb9972941b9c36b','body':'aab6e7c9df8fa5aa0c88870d','tail':'da22d7d7a20c207da367e0cb'}
def keys():
    a,s=os.environ.get('ONSHAPE_ACCESS_KEY'),os.environ.get('ONSHAPE_SECRET_KEY')
    if not a:
        p=os.path.join(os.path.dirname(os.path.abspath(__file__)),'onshape_keys.txt')
        a,s=[l.strip().strip('.') for l in open(p).read().split('\n') if l.strip()][:2]
    return a,s
def req(method,path,body=None,accept='application/json'):
    a,s=keys(); h={'Authorization':'Basic '+base64.b64encode(f'{a}:{s}'.encode()).decode(),'Accept':accept}
    data=None
    if body is not None: data=json.dumps(body).encode(); h['Content-Type']='application/json'
    for attempt in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request('https://cad.onshape.com'+path,data=data,headers=h,method=method),timeout=180,context=CTX) as r:
                t=r.read(); return json.loads(t) if t else {}
        except urllib.error.HTTPError as e:
            if e.code==429: sys.exit('Onshape rate limit (429): wait a few hours. Retry-After: '+str(e.headers.get('Retry-After')))
            if attempt==2: sys.exit(f'HTTP {e.code}: {e.read()[:500]}')
            time.sleep(5)
def status(k):
    f=req('GET',f'/api/v6/partstudios/d/{DOC}/w/{WS}/e/{PS[k]}/features')
    bad=[fid for fid,v in f['featureStates'].items() if v['featureStatus']!='OK']
    if not bad: return 'ALL OK'
    out=[]
    for fid in bad:
        r=req('POST',f'/api/v6/partstudios/d/{DOC}/w/{WS}/e/{PS[k]}/featurescript',{'script':'function(context is Context, queries){ return getFeatureStatus(context, makeId("'+fid+'")); }','queries':{}})
        out.append(fid+': '+' | '.join(str(e['value']['value']) for e in r['result']['value']))
    return 'ERRORS:\n'+'\n'.join(out)
def main():
    cmd=sys.argv[1]
    if cmd=='status': print(status(sys.argv[2]))
    elif cmd=='download':
        j=req('GET',f'/api/v6/featurestudios/d/{DOC}/w/{WS}/e/{FS[sys.argv[2]]}'); open(sys.argv[3],'w').write(j['contents']); print('saved',len(j['contents']),'chars')
    elif cmd=='upload':
        k=sys.argv[2]; code=open(sys.argv[3]).read(); u=f'/api/v6/featurestudios/d/{DOC}/w/{WS}/e/{FS[k]}'
        j=req('GET',u); req('POST',u,{'contents':code,'serializationVersion':j['serializationVersion'],'sourceMicroversion':j['sourceMicroversion'],'rejectMicroversionSkew':False})
        print('uploaded',len(code),'chars; waiting for the rebuild...'); time.sleep(40); print(status(k))
    elif cmd=='parts':
        for p in req('GET',f'/api/parts/d/{DOC}/w/{WS}/e/{PS[sys.argv[2]]}'):
            if p.get('bodyType')=='solid': print(p['name'])
    elif cmd=='export':
        k,rx,pre=sys.argv[2],re.compile(sys.argv[3]),sys.argv[4]
        for p in req('GET',f'/api/parts/d/{DOC}/w/{WS}/e/{PS[k]}'):
            if p.get('bodyType')!='solid' or not rx.search(p['name']): continue
            j=req('GET',f'/api/partstudios/d/{DOC}/w/{WS}/e/{PS[k]}/tessellatedfaces?partId='+urllib.parse.quote(p['partId'],safe='')+'&chordTolerance=0.00002&angleTolerance=0.0872665','application/vnd.onshape.v1+json;charset=UTF-8;qs=0.1')
            tris=[]
            for b in j:
                for f in b['faces']:
                    for fc in f['facets']:
                        v=[[c*1000 for c in q] for q in fc['vertices']]; n=fc['normal']
                        e1=[v[1][i]-v[0][i] for i in range(3)]; e2=[v[2][i]-v[0][i] for i in range(3)]
                        cr=[e1[1]*e2[2]-e1[2]*e2[1],e1[2]*e2[0]-e1[0]*e2[2],e1[0]*e2[1]-e1[1]*e2[0]]
                        tris.append((n,v[0],v[2],v[1]) if sum(cr[i]*n[i] for i in range(3))<0 else (n,v[0],v[1],v[2]))
            fn=pre+re.sub(r'[^A-Za-z0-9]+','_',p['name'])+'.stl'
            with open(fn,'wb') as o:
                o.write(b'GreenTech'.ljust(80,b' ')+struct.pack('<I',len(tris)))
                for t in tris: o.write(b''.join(struct.pack('<3f',*x) for x in t)+b'\0\0')
            print('exported',fn,len(tris),'triangles')
    elif cmd=='version':
        print(req('POST',f'/api/v6/documents/d/{DOC}/versions',{'documentId':DOC,'workspaceId':WS,'name':sys.argv[2]}).get('name'))
if __name__=='__main__': main()
