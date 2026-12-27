"""Compare the rendered mesh to the raycast field over the incident corridor."""
from field71 import controller, ROOT, field, mj, np, zipfile, json
def local_triangles(name):
    with zipfile.ZipFile(field.HERE/name) as lib:
        for key,_,_ in json.loads(lib.read('parts.json')):
            z=lib.read(key)
            n=int.from_bytes(z[:4],'little')
            v=np.frombuffer(z,'<f4',count=3*n,offset=16).reshape(-1,3)
            f=np.frombuffer(z,'<i4',offset=16+12*n).reshape(-1,3)
            xyz=v[f]
            idx=((xyz[:,:,0].max(1)>-7.93)&(xyz[:,:,0].min(1)<-7.12)
                 &(xyz[:,:,1].max(1)>-1.20)&(xyz[:,:,1].min(1)<-.30)
                 &(xyz[:,:,2].max(1)>-.07)&(xyz[:,:,2].min(1)<.21))
            if idx.any():yield xyz[idx].astype(float)

def cast(tris,X,Y):
    z=np.full(X.shape,-1.)
    for a,b,c in tris:
        u,v=b-a,c-a
        det=u[0]*v[1]-u[1]*v[0]
        if abs(det)<1e-11:continue
        x,y=X-a[0],Y-a[1]
        s=(x*v[1]-y*v[0])/det
        t=(u[0]*y-u[1]*x)/det
        hit=(s>=-1e-8)&(t>=-1e-8)&(s+t<=1+1e-8)
        z=np.where(hit,np.maximum(z,a[2]+s*u[2]+t*v[2]),z)
    assert np.min(z)>-.1
    return z

if __name__=='__main__':
    p=controller('grid').p
    X,Y=np.meshgrid(np.linspace(-7.80,-7.20,5),np.linspace(-1.17,-.39,781))
    z=np.empty_like(X)
    for i,j in np.ndindex(X.shape):
        v=mj.mj_rayHfield(p.m,p.d,p.floor_id,np.array([X[i,j],Y[i,j],.5]),np.array([0.,0.,-1.]))
        assert v>0
        z[i,j]=.5-v
    data={}
    for name in ['driving.zip','detail.zip']:
        vis=cast(np.vstack(list(local_triangles(name))),X,Y)
        delta=1000*abs(z-vis)
        data[name]=dict(n=X.size,maximum_mm=float(delta.max()),p95_mm=float(np.quantile(delta,.95)))
    print(data)
    with (ROOT/'results/field71_visual.json').open('x') as f:json.dump(data,f,indent=2)
