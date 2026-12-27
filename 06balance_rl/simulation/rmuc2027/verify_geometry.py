import struct,sys,json,zipfile
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D))
import build_field as f
from embreex.rtcore_scene import EmbreeScene
from embreex.mesh_construction import TriangleMesh
src=np.load(D/'terrain.npy')
def height(x,y):return float(src[round((8+y)*100),round((14+x)*100)])
for x in [-10,10,-9,9,-5.77,5.77]:
 print('height cm x=',x,[round(100*height(x,k),2) for k in [-3,-2,-1,0,1,2,3]])
print('deg',np.degrees(np.arctan((height(5.77,4.6)-height(5.77,3.2))/1.4)))
Y,X=np.mgrid[-7.975:8:.05,-13.975:14:.05]
p=np.stack([X.ravel(),Y.ravel(),np.full(X.size,4.)],axis=1).astype('f')
v=np.zeros_like(p);v[:,2]=-1
def measure(label,meshes):
 scene=EmbreeScene()
 n=0
 for vertices,faces in meshes:
    TriangleMesh(scene,vertices.astype('f'),faces.astype('i'));n+=len(faces)
 z=4.-scene.run(p,v,query='DISTANCE')
 print(label,n,'no ground',sum(z<-1))
 return z
def read_mesh(name):
 with zipfile.ZipFile(D/name) as z:
    for filename,_,_ in json.loads(z.read('parts.json')):
        data=z.read(filename)
        nv,_,_,nf=struct.unpack_from('<4i',data)
        yield np.frombuffer(data,'<f4',nv*3,16).reshape(-1,3),np.frombuffer(data,'<i4',nf*3,16+12*nv).reshape(-1,3)
with zipfile.ZipFile(D/f.SOURCE.split('/')[-1]) as archive:
 orig=measure('source',((a-f.OFFSET,b) for i,name,a,b,c in f.parse(archive.read('rmuc2027/full-map.glb'))))
for n in ['driving.zip','detail.zip']:
 x=measure(n,read_mesh(n))
 mask=(orig>-.3)&(orig<.5)
 print('available',mask.sum(),'gaps',sum(mask & (x<-1.)),'changed>2cm',sum(mask&(abs(x-orig)>.02)), 'changed>5cm',sum(mask&(abs(x-orig)>.05)))
 assert not (mask & (x<-1.)).any(), n + ' missing ground'
