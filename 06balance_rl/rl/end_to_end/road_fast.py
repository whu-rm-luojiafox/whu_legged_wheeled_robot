"""Simulation-only eligibility for landing on a downhill deck."""
import numpy as np


def landing_brake(p,speed):
    """At k=14 use measured pitch to trim the final eight wheel targets."""
    from step_assist import road_brake
    params=road_brake(speed).copy()
    if speed>2.1:
        nose_down=-p.d.xmat[p.base,6]
        params[3]+=float(np.clip(155.*nose_down,0.,3.9))
    return params


def blocked_gap(p):
    """F-only diagnostic. Return rim gap to a steep >28 cm wall or None.

    Inspect both tire lanes and three intermediate paths under the nose.
    Limit rise accumulation to 12 cm so two separate center steps cannot
    add up to a wall. No camera observations or policy inputs are involved.
    """
    if p.field!='F':
        return None
    from rmuc2027.field import terrain
    from drive import R
    direction=p.d.xmat[p.base,[0,3]].copy()
    norm=np.linalg.norm(direction)
    if norm<.9:return None
    direction/=norm
    a,b=p.d.xpos[p.wheels,:2]
    origin=np.linspace(a,b,5)
    points=origin[:,None,:]+np.arange(401)[None,:,None]*.01*direction
    grid=terrain()
    ix=np.rint((points[:,:,0]+14)*100).astype(int).clip(0,grid.shape[1]-1)
    iy=np.rint((points[:,:,1]+8)*100).astype(int).clip(0,grid.shape[0]-1)
    z=grid[iy,ix]
    lane,prev=np.nonzero(z[:,12:]-z[:,:-12]>.28)
    if not len(prev):return None
    # Localize the first appreciable rise in each detected 12 cm interval.
    samples=z[lane[:,None],prev[:,None]+np.arange(1,13)]
    edge=prev+1+(samples>z[lane,prev,None]+.045).argmax(axis=1)
    return max(0.,float(edge.min()*.01-R))


def road_approach(p, ledge):
    from jump_terrain import flat_road
    return flat_road(p,ledge)


def road_ready(p, op, *, release=False):
    """Straight, settled 22 cm driving on the road approach at either speed."""
    wheel=.068*p.d.qvel[p.qv[1::3]].mean()
    return bool(('W' in op.held or release) and not op.spin and abs(op.turn)<.05
                and abs(op.speed-op.drive_speed)<.01 and abs(op.height-.22)<.003
                and abs(wheel-op.speed)<.09 and abs(p.d.sensor('chassis_gyro').data[1])<.15
                and -.017<p.d.xmat[p.base,6]<-.001 and abs(p.d.xmat[p.base,7])<.015
                and abs(p.d.sensor('chassis_gyro').data[2])<.2)
