"""Display-only indoor surround and materials. Dimensions outside the CAD are illustrative."""
import struct
import zlib
import xml.etree.ElementTree as ET
import numpy as np


def carpet():
    # Neutral procedural carpet in world space for the dark playing surfaces.
    rng=np.random.default_rng(1505)
    n=512
    grain=rng.normal(0,9,(n,n))+rng.normal(0,2,(n//8,n//8)).repeat(8,0).repeat(8,1)
    pixels=np.clip(233+grain,196,255).astype('u1')
    rgb=np.repeat(pixels[:,:,None],3,2)
    def chunk(key,b):
        return struct.pack('>I',len(b))+key+b+struct.pack('>I',zlib.crc32(key+b))
    raw=b''.join(b'\0'+row.tobytes() for row in rgb)
    return (b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',n,n,8,2,0,0,0))
            +chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b''))


def surround(xml,meshes):
    world=xml.find('worldbody')
    asset=xml.find('asset')
    vis=xml.find('visual')
    ET.SubElement(xml,'statistic',center='0 0 .5',extent='34')
    ET.SubElement(vis,'quality',shadowsize='4096',offsamples='4')
    vis.find('rgba').set('haze','.15 .19 .24 1')
    ET.SubElement(vis,'map',znear='.0019',zfar='3',fogstart='.42',fogend='1.2',shadowclip='.58')
    xml.find(".//texture[@name='daylight']").attrib.update(rgb1='.022 .033 .06',rgb2='.115 .138 .18')
    meshes['carpet.png']=carpet()
    ET.SubElement(asset,'texture',type='2d',file='carpet.png',name='carpet')
    ET.SubElement(asset,'material',name='playing',texture='carpet',texuniform='true',
                  texrepeat='.84 .84',specular='.045',shininess='.28')
    for key,color,glow in [('hall','.032 .047 .073','0'),('steel','.135 .165 .218','0'),
                           ('lamp','.72 .86 1','.65'),('red','.91 .065 .065','.50'),
                           ('blue','.048 .34 .94','.50')]:
        ET.SubElement(asset,'material',name='venue_'+key,rgba=color+' 1',emission=glow,
                      specular='.13',shininess='.38')
    def box(xyz,half,mat):
        ET.SubElement(world,'geom',type='box',pos=' '.join(map(str,xyz)),size=' '.join(map(str,half)),
                      material='venue_'+mat,group='2',contype='0',conaffinity='0',mass='0')
    box([0,0,-.45],[15.9,9.9,.10],'hall')
    for sign in (-1,1):
        box([0,sign*9.55,1.82],[15.8,.12,2.2],'hall')
        box([sign*15.55,0,1.82],[.12,9.55,2.2],'hall')
        for end,mat in [(-1,'blue'),(1,'red')]:
            for z in (.16,1.68):
                box([end*7.58,sign*9.34,z],[7.49,.035,.023],mat)
            for x in (.9,2.8,4.7,6.6,8.5,10.4,12.3,14.2):
                box([end*x,sign*9.37,2.96],[.82,.046,.044],'lamp')
                box([end*x,sign*9.38,1.4],[.029,.04,1.72],'steel')
                box([end*x,sign*9.35,.93],[.75,.052,.28],'steel')
                box([end*x,sign*9.29,.935],[.73,.02,.25],'hall')
        for z in (.16,1.68):
            box([sign*15.32,0,z],[.035,9.39,.023],'blue' if sign<0 else 'red')
        for y in range(-8,9,2):
            box([sign*15.36,y,2.96],[.04,.83,.044],'lamp')
            box([sign*15.38,y,1.4],[.04,.029,1.72],'steel')
    ET.SubElement(world,'light',pos='-5 -8 15',dir='.32 .51 -1',type='directional',
                  diffuse='.70 .72 .78',specular='.19 .19 .20',castshadow='true')
    ET.SubElement(world,'light',pos='4 8 7',dir='-.3 -.7 -1',type='directional',
                  diffuse='.23 .25 .30',specular='.04 .04 .04',castshadow='false')
