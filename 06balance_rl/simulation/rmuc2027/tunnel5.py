"""Optional V5 collision insert for both RMUC 2027 V1 low passages.

Call configure immediately after field.configure and install after field.install.
The original height map and the renderer are shared with previous versions.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from . import field


# CAD centre-platform nodes 10 and 9, rotated by pi in the opposing half.
# Global coordinates in metres. The slope meets the road at the original deck.
SIDES = (('red', 1), ('blue', -1))
INNER = (4.2864475, 5.0864475)
X0, X1 = 4.24, field.DECK_X[0]
CREST, CREST_Z = field.DECK_Y[0], field.DECK_Z[0]
# Upper outer edge of the deck in nodes 39/42. The lower edge ends 5.2 mm earlier.
ROAD_END = 7.4992831
RAMP = math.radians(13.5)
TILT = field.CENTRE_ANGLE
COS, SIN = math.cos(TILT), math.sin(TILT)
# Portal coordinates in the plane of the 1.5 degree road crossfall.
FRONT, DEPTH = 5.0566923, .350
SOFFIT, TOP = .4598924, .5587112
CONTACT = dict(contype='2', conaffinity='1', solref='.004 1', solimp='.98 .999 .0005')


def _vec(values):
    return ' '.join(map(str, values))


def _ramp(y):
    return CREST_Z + (y - CREST) * math.tan(RAMP)


def _road(y):
    return CREST_Z - (y - CREST) * math.tan(TILT)


def level(x, y):
    """Ground for optional resets inside the passage, never an Actor input."""
    if x*y > 0 and INNER[0] < abs(x) < INNER[1] and 4.66 <= abs(y) <= ROAD_END:
        return _ramp(abs(y)) if abs(y) < CREST else _road(abs(y))
    return field.level(x, y)


def _roof(asset):
    # One convex roof. Preserve the CAD bevels above the opening. Clip the
    # inside shoulder at X0, where it joins the unmodified height field.
    join = DEPTH * (X0 - 4.047606) / (4.292678 - 4.047606)
    edge = TOP - (TOP - .464615) * (4.292678 - X0) / (4.292678 - 4.208362)
    vertices = [(x, u, SOFFIT) for u in (0., DEPTH) for x in (X0, X1)]
    vertices.extend([(X0, 0., TOP), (X0, join, TOP), (X0, DEPTH, edge),
                     (4.292678, DEPTH, TOP)])
    for u in (0., DEPTH):
        vertices.extend([(5.093016, u, TOP), (X1, u, .465280)])
    ET.SubElement(asset, 'mesh', name='uc_tunnel_roof',
                  vertex=_vec(np.asarray(vertices).ravel()))


def _slab(world, name, sign, right, y0, y1, profile):
    # Size and place by the two endpoints on the upper face. The underside
    # of the ramp extends into the exit slab, leaving a closed convex crest.
    z0, z1 = profile(y0), profile(y1)
    angle = math.atan2(z1-z0, y1-y0)
    half = .110
    center = (sign*(X0+right)/2, sign*((y0+y1)/2 + half*math.sin(angle)),
              (z0+z1)/2 - half*math.cos(angle))
    ET.SubElement(world, 'geom', name=name, type='box', pos=_vec(center),
                  size=_vec(((right-X0)/2, math.hypot(y1-y0, z1-z0)/2, half)),
                  quat=_vec((math.cos(angle/2), sign*math.sin(angle/2), 0, 0)), **CONTACT)


def configure(xml):
    """Add collision-only geometry before the MuJoCo broad phase is built."""
    world = xml.find('worldbody')
    _roof(xml.find('asset'))
    c, s = math.cos(TILT/2), math.sin(TILT/2)
    for color, sign in SIDES:
        prefix = f'uc_tunnel_{color}_'
        # A short buried lead-in intersects the original floor continuously.
        _slab(world, prefix+'ramp', sign, X1, 4.64, CREST, _ramp)
        deck = world.find(f"geom[@name='uc_{color}_deck']")
        _slab(world, prefix+'exit', sign, X1 if deck is not None else 5.19,
              CREST, ROAD_END, _road)
        quat = _vec((c, -s, 0, 0) if sign > 0 else (0, 0, -s, c))
        ET.SubElement(world, 'geom', name=prefix+'roof', type='mesh', mesh='uc_tunnel_roof',
                      pos=_vec((0, sign*FRONT*COS, -FRONT*SIN)), quat=quat, **CONTACT)
        u, z = FRONT + DEPTH/2, SOFFIT/2
        for side, lo, hi in (('inner', X0, INNER[0]), ('outer', INNER[1], X1)):
            center = (sign*(lo+hi)/2, sign*(u*COS + z*SIN), z*COS - u*SIN)
            ET.SubElement(world, 'geom', name=prefix+side, type='box', pos=_vec(center),
                          size=_vec(((hi-lo)/2, DEPTH/2, z)), quat=quat, **CONTACT)
    return xml


def install(plant):
    """Remove the solid height-field infill on this model only."""
    m = plant.m
    grid = m.hfield_data.reshape(field.terrain().shape)
    for color, sign in SIDES:
        # Only sink the interior nodes behind the new faces. Leave the rim,
        # both road decks and the neighbouring 20 cm jump line unchanged.
        x = 1400 + sign*np.arange(425, 519)
        y = 800 + sign*np.arange(467, 750)
        roof = grid[np.ix_(800+sign*np.arange(507, 541), 1400+sign*np.arange(430, 510))]
        expected = (TOP - SIN*np.arange(507, 541)[:, None]/100) / COS
        if np.max(np.abs(roof*field.RANGE + field.Z_BASE - expected)) > .0002:
            raise ValueError('Unexpected tunnel geometry, expected RMUC 2027 V1')
        rows = np.arange(542, 750)
        exit_surface = grid[np.ix_(800+sign*rows, x)]*field.RANGE + field.Z_BASE
        if np.max(np.abs(exit_surface - _road(rows[:, None]/100))) > .0012:
            raise ValueError('Passage exit differs from the RMUC 2027 V1 road')
        grid[np.ix_(y, x)] = (-.20-field.Z_BASE)/field.RANGE
        # Flatten the painted first row so the transition is set by the slab.
        grid[800+sign*466, x] = (-4.66*math.tan(TILT)-field.Z_BASE)/field.RANGE
        for part in ('ramp', 'exit', 'roof', 'inner', 'outer'):
            plant.surfaces.add(m.geom(f'uc_tunnel_{color}_{part}').id)
