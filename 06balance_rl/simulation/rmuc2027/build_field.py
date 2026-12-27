"""Convert the RMUC2027 GLBs into a local, static, Z-up MuJoCo scene.
Only the build uses embreex and fast_simplification. No downloads during simulation.
"""
import sys, hashlib, json, zipfile
from pathlib import Path
from collections import defaultdict
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D/'.build'))
SOURCE='https://github.com/hxyulin/rm-map-tools/releases/download/rm2027-assets-20261015/rm2027-glb-optimized.zip'
SHA='c9c3478189c3f417be6ab515b7f71e6b5f79b93f0d57992a1cd81bbc6ecef304'
import struct,numpy as np
def parse(b):
 ln=struct.unpack_from('<I',b,12)[0]
 j=json.loads(b[20:20+ln])
 def buf(idx):
    a=j['accessors'][idx]; v=j['bufferViews'][a['bufferView']]; start=ln+28+v.get('byteOffset',0)+a.get('byteOffset',0)
    typ={5126:'<f4',5125:'<u4',5123:'<u2'}[a['componentType']]
    n={'VEC3':3,'SCALAR':1}[a['type']]
    return np.frombuffer(b,dtype=typ,count=a['count']*n,offset=start).reshape(-1,3)
 for i,node in enumerate(j['nodes']):
    if 'mesh' not in node:continue
    m=np.reshape(node['matrix'],(4,4)).T
    for prim in j['meshes'][node['mesh']]['primitives']:
        v=buf(prim['attributes']['POSITION'])
        v=v@m[:3,:3].T + m[:3,3]
        f=buf(prim['indices'])
        c=j['materials'][prim['material']]['extras']['step_colour_srgb']
        yield i,node['name'],v,f,c

# Zero at the mid-point of the playing surface with the reference deck at Z=0.
OFFSET=np.array([.000007,1.62434365,-1.64134367])

def heights(glb):
    from embreex.rtcore_scene import EmbreeScene
    from embreex.mesh_construction import TriangleMesh
    s=EmbreeScene()
    for i,name,v,f,c in parse(glb):
        TriangleMesh(s,(v-OFFSET).astype('f'),f.astype('i'))
    x=np.linspace(-14,14,2801,dtype='f')
    y=np.linspace(-8,8,1601,dtype='f')
    z=np.zeros((len(y),len(x)),dtype='f')
    for k in range(0,len(y),50):
        X,Y=np.meshgrid(x,y[k:k+50])
        start=np.stack([X.ravel(),Y.ravel(),np.full(X.size,4.,'f')],1)
        dirs=np.zeros_like(start)
        dirs[:,2]=-1.
        dist=s.run(start,dirs,query='DISTANCE')
        z[k:k+50]=(4.-dist).reshape(X.shape)
    print('Uncovered points', (z<-1).sum(), 'Z extents',z[z>-1].min(),z.max())
    np.save(D/'terrain.npy',z)
    return z

def write_mesh(v,f):
    v=v.astype('<f4')
    f=f.astype('<i4')
    return struct.pack('<4i',len(v),0,0,len(f))+v.tobytes()+f.tobytes()

def visuals(glb,high):
    import fast_simplification as fs
    groups=defaultdict(list)
    raw=0
    for i,name,v,f,c in parse(glb):
        raw+=len(f)
        # Keep the walking surface and its seams in the lightweight view.
        detailed = high or name.startswith('centre-platform')
        threshold = 50000 if detailed else 1200
        if len(f)>threshold and not name.startswith(('floor_','red-road','blue-road')):
            uniq,idx,rev=np.unique(np.round(v,5),axis=0,return_index=True,return_inverse=True)
            f=rev.ravel()[f]
            v=v[idx]
            ok=np.all(f!=np.roll(f,1,axis=1),1)
            f=f[ok]
            if len(f)>threshold:
                count=int(max(26000,len(f)*.23) if detailed else max(440,len(f)*.065))
                v,f=fs.simplify(v.copy(),f.astype('i'),target_count=count,agg=6)
        if len(f):groups[tuple(c)].append((v-OFFSET,f))
    entries=[]
    size=0
    with zipfile.ZipFile(D/('detail.zip' if high else 'driving.zip'),'w',zipfile.ZIP_DEFLATED,compresslevel=3) as out:
        for k,(color,parts) in enumerate(groups.items()):
            v=np.vstack([a for a,b in parts])
            offsets=np.cumsum([0]+[len(a) for a,b in parts])
            f=np.vstack([b.astype(int)+off for (a,b),off in zip(parts,offsets)])
            if len(v)<4:continue
            key=f'uc{k:02d}.msh'
            size+=len(f)
            out.writestr(key,write_mesh(v,f))
            entries.append([key,color,len(f)])
        out.writestr('parts.json',json.dumps(entries))
    print('visuals',raw,size,len(entries))

if __name__=='__main__':
    src=D/SOURCE.rsplit('/',1)[1]
    if not src.is_file():
        import requests
        with requests.get(SOURCE,stream=True,timeout=120) as r:
            r.raise_for_status()
            with src.open('wb') as w:
                for chunk in r.iter_content(1024*1024):w.write(chunk)
    with src.open('rb') as stream:
        if hashlib.file_digest(stream,'sha256').hexdigest()!=SHA:raise ValueError('Unexpected GLB release checksum')
    with zipfile.ZipFile(src) as pkg:
        (D/'NOTICE.md').write_bytes(pkg.read('NOTICE.md'))
        (D/'manifest.json').write_bytes(pkg.read('rmuc2027/manifest.json'))
        if '--visual' not in sys.argv:heights(pkg.read('rmuc2027/full-map-collision.glb'))
        if '--terrain' not in sys.argv:
            glb=pkg.read('rmuc2027/full-map.glb')
            if '--driving' not in sys.argv:visuals(glb,True)
            visuals(glb,False)
