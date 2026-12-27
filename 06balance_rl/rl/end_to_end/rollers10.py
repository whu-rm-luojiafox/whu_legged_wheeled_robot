"""Eight unpowered rollers. No edits to legacy source assets, no controller signals."""
import json
import xml.etree.ElementTree as ET
from drive import ROOT

FILE=ROOT/'rl/rollers10.json'

def config():
    return json.loads(FILE.read_bytes())

def centers(c):
    for group in ('under','corner'):
        p=c[group]
        for end in ('front','rear'):
            for side,sign in [('left',1),('right',-1)]:
                yield f'roller_{group}_{end}_{side}',(p[end+'_x'],sign*p['abs_y'],p['z'])

def add(xml,c):
    base=xml.find(".//body[@name='base_link']")
    if base.find("body[@name='roller_under_front_left']") is not None:return xml
    # Native cylinder/box edge degeneracy. Keep multiccd enabled for the
    # main wheels, tighten convergence instead. See audit_ccd10.py.
    if 'ccd_iterations' in c or c.get('single_ccd',False):
        option=xml.find('option')
        if option is None:option=ET.SubElement(xml,'option')
        if 'ccd_iterations' in c:
            option.set('ccd_iterations',str(c['ccd_iterations']))
            option.set('ccd_tolerance',str(c['ccd_tolerance']))
    if c.get('single_ccd',False):
        flag=option.find('flag')
        if flag is None:flag=ET.SubElement(option,'flag')
        flag.set('multiccd','disable')
    r=c['diameter_mm']*.0005
    half=c['width_mm']*.0005
    mass=c['mass_kg_each']
    assert c['axis']==[0,1,0] and 0<r<.03 and 0<half<.015 and mass>0
    radial=mass*(3*r*r+4*half*half)/12
    axial=.5*mass*r*r
    for name,pos in centers(c):
        body=ET.SubElement(base,'body',name=name,pos=' '.join(f'{x*.001:.10f}' for x in pos))
        ET.SubElement(body,'inertial',pos='0 0 0',mass=str(mass),diaginertia=f'{radial} {axial} {radial}')
        ET.SubElement(body,'joint',name=name+'_hinge',type='hinge',axis='0 1 0',
                      limited='false',damping=str(c['bearing_damping_Nms']),frictionloss='0')
        # These passive bearings are independent. Their surface interacts only with world geometry.
        ET.SubElement(body,'geom',name=name,type='cylinder',size=f'{r} {half}',quat='1 -1 0 0',
                      mass='0',contype='1',conaffinity='2',rgba='.12 .18 .23 1',
                      solref='.004 1',solimp='.98 .999 .0005')
    key=xml.find('.//key')
    key.set('qpos',key.get('qpos')+' 0'*8)
    return xml
