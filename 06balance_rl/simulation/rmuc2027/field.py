"""RMUC 2027 static driving surface in metres. The world frame is Z up."""
import json
import math
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

import numpy as np

HERE = Path(__file__).resolve().parent
# Start X, start Y, initial yaw. J faces the rising edge of the red road.
SPAWNS = {'F':(-10.,-2.1,0.), 'J':(5.77,3.245,math.pi/2)}
ROAD_Y = 5.405
Z_BASE = -.24
RANGE = 3.8


@lru_cache(None)
def terrain():
    z=np.load(HERE/'terrain.npy')
    # Rays on the outermost CAD seam can miss. Fill only missing points.
    mask=(z < Z_BASE) | ~np.isfinite(z)
    if mask.any():
        from scipy.ndimage import distance_transform_edt
        indices=distance_transform_edt(mask,return_indices=True,return_distances=False)
        z[mask]=z[tuple(indices[:,mask])]
    return z


def level(x,y):
    return float(terrain()[int(np.clip(round((y+8)*100),0,1600)),
                           int(np.clip(round((x+14)*100),0,2800))])


# Four vertices on the deck, measured in full-map-collision.glb, node 39.
# The 1 mm paint layer is rendered only. Avoid treating its grid edges as bumps.
DECK_X=(5.18645,6.33478)
DECK_Y=(5.41000,7.49405)
DECK_Z=(.05840254,.00383)


# Symmetric approaches to the centre platform, full-map-collision.glb nodes
# 8/9 and their mirror. |X| decreases along the approach. Dimensions in m.
# Heights at the crown of the 1.5 degree crossfall, without 1 mm markings.
CENTRE_RUNS=(
    ('approach',4.82,6.28,0.),
    ('lower',4.02,4.82,.19996),
    ('lip',3.87,4.02,.35001),
    ('upper',2.04,3.87,.30000),
)
CENTRE_HALF_WIDTH=.54  # inside the straight portion on both sides of the map
CENTRE_ANGLE=math.radians(1.5)


def centre_slabs():
    """Each half slopes down from Y=0. Place its top, not its centre, at CAD Z."""
    w=CENTRE_HALF_WIDTH
    drop=w*math.tan(CENTRE_ANGLE)
    for end,sx in [('west',-1),('east',1)]:
        for side,sy in [('south',-1),('north',1)]:
            theta=-sy*CENTRE_ANGLE
            quat=(math.cos(theta/2),math.sin(theta/2),0.,0.)
            for part,inner,outer,z in CENTRE_RUNS:
                half=(z+.12)/(2*math.cos(theta))
                pos=(sx*(inner+outer)/2,sy*w/2+half*math.sin(theta),
                     z-drop/2-half*math.cos(theta))
                size=((outer-inner)/2,w/(2*math.cos(theta)),half)
                yield f'uc_{end}_{part}_{side}',pos,size,quat


def sink_centre(heights):
    """Retain the outside grid and perimeter vertices for the box/grid seams."""
    w=round(100*CENTRE_HALF_WIDTH)
    drop=np.abs(np.arange(-w,w+1))[:,None]*.01*math.tan(CENTRE_ANGLE)
    for sx in (-1,1):
        for part,inner,outer,z in CENTRE_RUNS:
            # Grid nodes exactly on a riser can select either side of its face.
            cols=1400+sx*np.arange(round(inner*100)+1,round(outer*100))
            samples=heights[800-w:801+w,cols]
            if np.max(np.abs(samples+drop-z))>.0012:
                raise ValueError(f'Centre {part} does not match RMUC 2027 V1 CAD')
        x0,x1=sorted((1400+sx*round(100*CENTRE_RUNS[0][2]),
                      1400+sx*round(100*CENTRE_RUNS[-1][1])))
        heights[801-w:800+w,x0+1:x1]=-.15
        # At the descending edge the grid samples the high side of the lip.
        # Lower only its two rim nodes to the adjacent deck. Otherwise the
        # boundary triangles protrude above the deck behind the exact face.
        lip=1400+sx*round(100*CENTRE_RUNS[-1][2])
        heights[[800-w,800+w],lip]=heights[[800-w,800+w],lip-sx]


def add_road_deck(world,sign=1):
    x0,x1=DECK_X
    y0,y1=DECK_Y
    z0,z1=DECK_Z
    theta=math.atan2(z1-z0,y1-y0)
    half=.075
    center=((x0+x1)/2,(y0+y1)/2+half*math.sin(theta),(z0+z1)/2-half*math.cos(theta))
    size=((x1-x0)/2,math.hypot(y1-y0,z1-z0)/2,half)
    center=(sign*center[0],sign*center[1],center[2])
    theta*=sign
    name='uc_red_deck' if sign==1 else 'uc_blue_deck'
    ET.SubElement(world,'geom',name=name,type='box',
        pos=' '.join(map(str,center)),size=' '.join(map(str,size)),
        quat=f'{math.cos(theta/2)} {math.sin(theta/2)} 0 0',
        contype='2',conaffinity='1',solref='.004 1',solimp='.98 .999 .0005')


# The straight sections on either side of the free-drive spawn are planar.
# Use the same crossfall as CAD. Hfield triangle edges can flip the tire contact normal.
# Grid-verified uninterrupted rectangle in centimetres, both orientations.
LANE_X=(451,1369)
LANE_Y=(135,320)

def flat_lanes():
    for sign in [1,-1]:
        theta=sign*CENTRE_ANGLE
        half=.075
        y=-sign*sum(LANE_Y)/200
        x=-sign*sum(LANE_X)/200
        yield (f'uc_lane_{sign:+}',(x,y+half*math.sin(theta),y*math.tan(theta)-half*math.cos(theta)),
               ((LANE_X[1]-LANE_X[0])/200,(LANE_Y[1]-LANE_Y[0])/200/math.cos(theta),half),
               (math.cos(theta/2),math.sin(theta/2),0.,0.))

def sink_lanes(heights):
    for sign in [1,-1]:
        x=1400-sign*np.arange(LANE_X[0],LANE_X[1]+1)
        y=800-sign*np.arange(LANE_Y[0],LANE_Y[1]+1)
        error=heights[np.ix_(y,x)]+abs(y-800)[:,None]*.01*math.tan(CENTRE_ANGLE)
        if np.max(abs(error))>.0012:
            raise ValueError('Free-drive lane differs from the CAD crossfall')
        heights[np.ix_(y[1:-1],x[1:-1])]=-.17

def configure(xml,detailed=True,centre=True,lanes=False):
    world=xml.find('worldbody')
    for name in ('step','floor'):
        world.find(f"geom[@name='{name}']").attrib.update(contype='0',conaffinity='0')
    asset=ET.SubElement(xml,'asset')
    ny,nx=terrain().shape
    ET.SubElement(asset,'hfield',name='uc_surface',nrow=str(ny),ncol=str(nx),size=f'14 8 {RANGE} .2')
    # Distributed contacts on the 10 mm height grid need lower constraint
    # impedance than a single planar support. Keep the calibrated tire law
    # on the road and all planar slabs. Neither setting depends on power.
    ET.SubElement(world,'geom',name='uc_ground',type='hfield',hfield='uc_surface',pos=f'0 0 {Z_BASE}',
                  contype='2',conaffinity='1',priority='1',solref='.004 1',solimp='.50 .70 .0005')
    for name in ('link_007','link_014'):
        tire=world.find(f".//body[@name='{name}']/geom[@type='cylinder']")
        if tire is not None:tire.set('priority','2')
    if detailed:
        add_road_deck(world)
        if centre:add_road_deck(world,-1)
    if detailed and centre:
        for name,pos,size,quat in (*centre_slabs(),*(flat_lanes() if lanes else ())):
            ET.SubElement(world,'geom',name=name,type='box',
                pos=' '.join(map(str,pos)),size=' '.join(map(str,size)),
                quat=' '.join(map(str,quat)),contype='2',conaffinity='1',
                solref='.004 1',solimp='.98 .999 .0005')
    for i,(x,y,u,v) in enumerate(((0,8.04,14.08,.04),(0,-8.04,14.08,.04),
                                    (-14.04,0,.04,8),(14.04,0,.04,8))):
        ET.SubElement(world,'geom',name=f'uc_limit{i}',type='box',pos=f'{x} {y} .8',
                      size=f'{u} {v} 1.1',contype='2',conaffinity='1')
    return xml


def install(plant,centre=True,lanes=False):
    m=plant.m
    heights=terrain()
    if plant.motors is not None:
        heights=heights.copy()
        road=heights[1341:1550,1919:2034]
        expected=np.interp(np.arange(541,750)/100,DECK_Y,DECK_Z)
        if np.max(np.abs(road-expected[:,None]))>.0012:
            raise ValueError('Road surface does not match RMUC 2027 V1 CAD')
        # Sink the duplicate grid under the slab. Preserve adjacent structures.
        road[:]=expected[:,None]-.20
        if centre:
            # The opposite road is the same CAD profile rotated by pi.
            blue=heights[51:260,767:882]
            if np.max(np.abs(blue-expected[::-1,None]))>.0012:
                raise ValueError('Blue road differs from mirrored CAD profile')
            blue[:]=expected[::-1,None]-.20
            sink_centre(heights)
        if centre and lanes:sink_lanes(heights)
    m.hfield_data[:]=((heights-Z_BASE)/RANGE).ravel()
    plant.floor_id=m.geom('uc_ground').id
    plant.surfaces={plant.floor_id,*(m.geom(f'uc_limit{i}').id for i in range(4))}
    plant.deck_id=m.geom('uc_red_deck').id if plant.motors is not None else plant.floor_id
    plant.surfaces.add(plant.deck_id)
    if plant.motors is not None and centre:
        plant.surfaces.add(m.geom('uc_blue_deck').id)
        plant.surfaces.update(m.geom(name).id for name,*_ in centre_slabs())
        if lanes:plant.surfaces.update(m.geom(name).id for name,*_ in flat_lanes())


def visuals(xml, meshes, high=False):
    world=xml.find('worldbody')
    asset=xml.find('asset')
    world.remove(world.find("geom[@name='floor']"))
    from .venue import surround
    surround(xml,meshes)
    with zipfile.ZipFile(HERE/('detail.zip' if high else 'driving.zip')) as library:
        for name,rgb,faces in json.loads(library.read('parts.json')):
            key=name[:-4]
            meshes[name]=library.read(name)
            ET.SubElement(asset,'mesh',name=key,file=name,inertia='shell',maxhullvert='32')
            floor=max(rgb)-min(rgb)<.005 and .19<rgb[0]<.27
            if floor:rgb=[rgb[0]*v for v in (.94,1.02,1.105)]
            if rgb==[1.,1.,1.]:rgb=[.84,.86,.89]
            color=' '.join(f'{v:.4f}' for v in rgb)
            geom=ET.SubElement(world,'geom',name=key,mesh=key,group='2',type='mesh',
                          contype='0',conaffinity='0',mass='0',rgba=color+' 1')
            if floor:geom.set('material','playing')
