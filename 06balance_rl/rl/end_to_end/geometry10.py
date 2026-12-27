"""Local XML switch for the V10 simulation. No modification to shared models."""
from contextlib import contextmanager
from unittest.mock import patch
from copy import deepcopy
from drive import ROOT
import sys
if str(ROOT/'simulation') not in sys.path:sys.path.insert(0,str(ROOT/'simulation'))
import body_proxy as proxy

# In the local base_link CAD frame, millimetres. All bounds rounded outwards.
# The central box, mounts, upper deck, payload, probe and flanks retain V9 coverage.
CORE=proxy.BASE_NAME
SECTIONS={
    CORE:(-160.,160.,-162.09,174.48,-67.38,88.29),
    'nose_plate':(160.,273.,-122.48,122.48,-67.38,-64.35),
    'nose_support':(160.,237.85,-126.52,126.52,-64.35,-10.),
    'nose_upper':(160.,273.68,-95.02,95.02,-10.,88.29),
    'tail_plate':(-266.04,-160.,-122.25,122.25,-67.38,-64.35),
    'tail_support':(-230.82,-160.,-126.08,126.08,-64.35,-10.),
    'tail_upper':(-228.2,-160.,-95.02,95.02,-10.,88.29),
    'belly_mid':(-86.25,107.51,-155.02,155.02,-94.1,-82.),
    'belly_low':(-66.35,73.30,-98.02,98.02,-100.,-94.1)
}
for side,span in [('left',(91.65,98.02)),('right',(-98.02,-91.65))]:
    SECTIONS['guide_mount_front_'+side]=(27.42,46.93,*span,-110.63,-100.)
    SECTIONS['guide_mount_rear_'+side]=(-37.81,-20.59,*span,-110.36,-100.)

def split(xml):
    body=xml.find(".//body[@name='base_link']")
    pad=body.find("geom[@name='belly_pad']")
    if pad is not None:body.remove(pad)
    main=body.find(f"geom[@name='{CORE}']")
    for name,box in SECTIONS.items():
        g=body.find(f"geom[@name='{name}']")
        if g is None:
            g=deepcopy(main)
            g.set('name',name)
            body.append(g)
        pairs=list(zip(box[::2],box[1::2]))
        g.set('pos',' '.join(f'{(a+b)*.0005:.10g}' for a,b in pairs))
        g.set('size',' '.join(f'{(b-a)*.0005:.10g}' for a,b in pairs))
    return xml

@contextmanager
def geometry(variant='split',rollers=None):
    """Use around plant creation. The MJLab and native paths both call proxy.apply."""
    if variant=='v9':
        yield
        return
    if variant not in ('split','guides'):raise ValueError(variant)
    if variant=='guides':
        from rollers10 import add,config
        rollers=config() if rollers is None else rollers
    base=proxy.apply
    def apply(xml):
        if xml.find(".//geom[@name='nose_plate']") is None:base(xml)
        split(xml)
        return add(xml,rollers) if variant=='guides' else xml
    with patch.object(proxy,'apply',apply):
        yield
