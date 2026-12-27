"""V10 RMUC collision only. One convex crown per centre slab instead of a Y seam."""
from contextlib import contextmanager
from unittest.mock import patch
import math
import xml.etree.ElementTree as ET

def slabs(field):
    w=field.CENTRE_HALF_WIDTH
    fall=w*math.tan(field.CENTRE_ANGLE)
    for end,sx in [('west',-1),('east',1)]:
        for part,inner,outer,z in field.CENTRE_RUNS:
            # The two upper facets preserve the 1.5 degree cross slope and
            # the seam height. Bottom stays buried under the sunk grid.
            section=[(-w,-.12-fall),(w,-.12-fall),(w,z-fall),(0.,z),(-w,z-fall)]
            verts=[(sx*x,y,h) for x in (inner,outer) for y,h in section]
            yield f'uc_{end}_{part}_crown',verts

@contextmanager
def continuous():
    from rmuc2027 import field
    original=field.configure
    install=field.install
    def configure(xml,**kwargs):
        original(xml,**kwargs)
        if not kwargs.get('centre',True) or not kwargs.get('detailed',True):return
        world=xml.find('worldbody')
        asset=xml.find('asset')
        for name,verts in slabs(field):
            stem=name[:-len('_crown')]
            for half in ('north','south'):
                box=world.find(f"geom[@name='{stem}_{half}']")
                assert box is not None
                world.remove(box)
            vertex=' '.join(str(coord) for pt in verts for coord in pt)
            ET.SubElement(asset,'mesh',name=name,vertex=vertex)
            ET.SubElement(world,'geom',name=name,type='mesh',mesh=name,contype='2',
                          conaffinity='1',solref='.004 1',solimp='.98 .999 .0005')
    def register(plant,**kwargs):
        # Preserve the native hfield, object registry and surface bookkeeping.
        with patch.object(field,'centre_slabs',lambda:slabs(field)):
            install(plant,**kwargs)
    with patch.object(field,'configure',configure),patch.object(field,'install',register):
        yield
