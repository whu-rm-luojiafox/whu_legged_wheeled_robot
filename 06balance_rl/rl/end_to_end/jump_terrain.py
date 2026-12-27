"""Local terrain profile for manual 7 requests. Simulator supervisor only.

A scenario selects the initial pose. Classify obstacles along the actual wheel
tracks in either direction, without a lookup of spawn, map coordinates or yaw.
"""
from dataclasses import dataclass
import numpy as np
from drive import R

@dataclass
class Approach:
    kind:str
    edge:tuple=None
    gap:float=float('inf')
    slope:float=0.
    rise:float=0.
    skew:float=0.

    @property
    def jumpable(self):
        return self.kind in ('step','road','pair')

def axes(p):
    n=p.d.xmat[p.base,[0,3]].copy()
    n/=max(.01,np.linalg.norm(n))
    return p.d.xpos[p.wheels,:2],n

def sample(xy):
    from rmuc2027.field import terrain
    z=terrain()
    indices=np.rint(xy*100+[1400,800]).astype(int)
    ix,iy=indices[...,0],indices[...,1]
    return z[iy.clip(0,z.shape[0]-1),ix.clip(0,z.shape[1]-1)]

def box(p):
    """Analytic ray vs actual training box. Include its rear and side faces."""
    if p.height<.04:return Approach('open')
    start,n=axes(p)
    c=p.m.geom_pos[p.step_id,:2]
    half=p.m.geom_size[p.step_id,:2]
    origins=np.linspace(*start,5)
    near,far=sorted_distances(c-origins,half,n)
    beginning=near.max(1)
    end=far.min(1)
    crossing=(end>0)&(beginning<=end)
    if not crossing.any():return Approach('open')
    if (beginning[crossing]<0).any():
        if not crossing.all() or not (beginning<0).all():return Approach('blocked',gap=0.)
        return Approach('drop',gap=float(end.min()-R),rise=-float(p.height))
    distance=float(beginning[crossing].min()-R)
    axis=near.argmax(1)
    skew=float(np.ptp(beginning))
    if not crossing.all() or np.ptp(axis) or skew>.080 or (end-beginning).min()<.70:
        return Approach('blocked',gap=distance,skew=skew)
    a=axis[0]
    normal=np.zeros(2)
    normal[a]=np.sign(n[a])
    edge=(normal,float(normal@c-half[a]),p.height)
    return Approach('step',edge,float(edge[1]-max(start@normal)-R),rise=p.height,skew=skew)

def sorted_distances(delta,half,n):
    direction=np.where(abs(n)<1e-10,1e-10,n)
    a,b=(delta-half)/direction,(delta+half)/direction
    return np.minimum(a,b),np.maximum(a,b)

def flat_road(p,edge):
    """Downhill approach and deck on each side of a 20 cm rise."""
    if not p.field or edge is None:return False
    origin,n=axes(p)
    forward,offset,_=edge
    if n@forward<.98:return False
    centers=origin+((offset-origin@forward)/(n@forward))[:,None]*n
    z=sample(centers[:,None,:]+np.array([-.44,-.06,.08,.55,1.15,1.55])[None,:,None]*n)
    return bool(np.all((abs(z[:,2]-z[:,1]-.196)<.012)&
                       (abs(z[:,1]-z[:,0]+.010)<.004)&
                       (abs(z[:,4]-z[:,2]+.028)<.006)&
                       (abs(z[:,5]-z[:,4]+.010)<.006)))

def survey(p):
    if not p.field:return box(p)
    start,n=axes(p)
    origins=np.linspace(*start,5)
    # 1 cm grid. Sample beyond the initial face to distinguish a second
    # riser, a clear deck and an unsupported landing.
    xy=origins[:,None,:]+np.arange(551)[None,:,None]*.01*n
    z=sample(xy)
    # Beyond the sampled area the simulator has a perimeter wall, not an
    # extension of the final terrain cell.
    from rmuc2027.field import terrain
    limits=(np.asarray(terrain().shape[::-1])-1)*.005
    z[np.any(abs(xy)>=limits,axis=2)]=2.
    delta=np.diff(z,axis=1)
    hits=abs(delta[:,:395])>.043
    if not hits.any():return Approach('open')
    lanes=np.arange(5)
    k=np.where(hits.any(1),hits.argmax(1)+1,396)
    distance=float(k.min()*.01-R)
    rise=z[lanes,k]-z[lanes,k-1]
    skew=float(np.ptp(k)*.01)
    # Place the estimate on the near side of the cell transition.
    at=float(max(start@n)+.01*k.min())
    edge=(n,at,float(z[lanes,k].mean()))
    height=float(rise.mean())
    if k.max()<=395 and np.all(rise<-.045):
        return Approach('drop',edge,distance,rise=height,skew=skew)
    if np.any((k<=395)&(rise>.28)):return Approach('wall',gap=distance,rise=height)
    if skew>.08:return Approach('blocked',gap=distance,skew=skew)
    if not np.all((rise>.044)&(rise<.226)) or np.ptp(rise)>.03:
        return Approach('blocked',gap=distance,rise=height,skew=skew)
    deck=z[lanes[:,None],k[:,None]+np.arange(1,66)]
    if np.max(abs(deck-z[lanes,k,None]))>.044:
        return Approach('blocked',gap=distance,rise=height)
    # A short first shelf with an elevated lip needs the paired skill.
    first=z[lanes,k+12]
    lip=z[lanes,k+86]-first
    upper=z[lanes,k+110]-first
    if (np.all(abs(rise-.20)<.012) and np.all(abs(lip-.15)<.012)
            and np.all(abs(upper-.10)<.012) and np.all(abs(z[lanes,k+75]-first)<.008)):
        if skew>.03:return Approach('blocked',gap=distance)
        # The high grid vertex is one sample inside the first shelf.
        # Pin the plane to the last low grid point for the timing test.
        normal=n.copy()
        if np.min(abs(n))<.067:
            normal=np.zeros(2)
            a=np.argmax(abs(n))
            normal[a]=np.sign(n[a])
        point=np.round(origins[2]+n*(k[2]-1)*.01,2)
        at=float(point@normal)
        edge=(normal,at,float(first.max()))
        return Approach('pair',edge,float(at-max(start@normal)-R),rise=height,skew=skew)
    slope=float((z[lanes,k+55]-first).mean()/.43)
    kind='road' if flat_road(p,edge) else 'step'
    return Approach(kind,edge,distance,slope,height,skew)
