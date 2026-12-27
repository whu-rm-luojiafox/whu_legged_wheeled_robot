"""Lightweight CAD and a visual heading reference for the live physics window."""
import zipfile
import xml.etree.ElementTree as ET
import mujoco as mj
from chassis import ROOT,model_xml

def visual_model(plant,high=False):
    xml=model_xml(plant.passive_payload)
    visual=ET.SubElement(xml,'visual')
    ET.SubElement(visual,'headlight',ambient='.58 .6 .62',diffuse='.55 .55 .55',specular='.08 .08 .08')
    ET.SubElement(visual,'rgba',haze='.68 .76 .84 1')
    asset=ET.SubElement(xml,'asset')
    ET.SubElement(asset,'texture',name='daylight',type='skybox',builtin='gradient',rgb1='.42 .62 .84',rgb2='.86 .90 .94',width='128',height='768')
    world=xml.find('worldbody')
    # Viewer-only approximation of a rigid onboard camera. X forward, Z up.
    ET.SubElement(world.find(".//body[@name='base_link']"),'camera',name='driver_fpv',
                  pos='.172 0 .282',xyaxes='0 -1 0 .22495 0 .97437',fovy='64')
    # Team render meshes may be local only. Keep the viewer usable with
    # collision proxies on a clean checkout. Physics lives in a separate model.
    meshes={}
    if (ROOT/'light_visuals.zip').is_file():
        with zipfile.ZipFile(ROOT/'light_visuals.zip') as archive:
            meshes={name:archive.read(name) for name in archive.namelist()}
    for body in world.iter('body'):
        name=body.get('name')
        if name.startswith('roller_'):
            tyre=body.find('geom')
            tyre.set('group','2')
            r,h=map(float,tyre.get('size').split())
            for radius,extra,color in ((.66,.00012,'.69 .74 .77 1'),(.24,.00025,'.18 .24 .31 1')):
                ET.SubElement(body,'geom',type='cylinder',size=f'{radius*r} {h+extra}',quat='1 -1 0 0',
                              rgba=color,group='2',mass='0',contype='0',conaffinity='0')
            continue
        if plant.passive_payload and name=='link_015':
            body.find('geom').set('group','0')
            ET.SubElement(body,'geom',type='box',pos='.08 0 .224',size='.026 .027 .004',rgba='1 .72 .08 1',group='0',contype='0',conaffinity='0',mass='0')
            continue
        if name+'.stl' not in meshes:
            for geom in body.findall('geom'):
                geom.set('group','2')
                geom.set('rgba','.16 .19 .24 1' if name in ('link_007','link_014') else '.59 .73 .84 1')
            continue
        for geom in body.findall('geom'):
            geom.set('group','3')
        ET.SubElement(asset,'mesh',name=name,file=name+'.stl',maxhullvert='32')
        color='.23 .29 .33 1' if name in ('link_007','link_014') else '.69 .74 .77 1'
        ET.SubElement(body,'geom',mesh=name,type='mesh',group='2',contype='0',conaffinity='0',rgba=color)
    ET.SubElement(asset,'texture',name='check',type='2d',builtin='checker',rgb1='.38 .43 .46',rgb2='.50 .55 .57',width='128',height='128')
    ET.SubElement(asset,'material',name='floor_mat',texture='check',texrepeat='3 3',texuniform='true')
    world.find("geom[@name='floor']").attrib.update(material='floor_mat',rgba='1 1 1 1')
    step = world.find("geom[@name='step']")
    if plant.height > 0:
        step.attrib.update(pos=' '.join(map(str, plant.m.geom('step').pos)), rgba='.22 .46 .49 1')
    else:
        world.remove(step)
    if getattr(plant,'field',None):
        from rmuc2027.field import visuals
        visuals(xml,meshes,high)
    else:ET.SubElement(world,'light',pos='1 -2 4',dir='-.1 .3 -1',directional='true',diffuse='.7 .69 .65',castshadow='false')
    return mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'),meshes)
