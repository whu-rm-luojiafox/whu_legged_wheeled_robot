"""Millimetre projections from STL triangles, calibrated guide centres and XML boxes."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Circle,Rectangle
from matplotlib.font_manager import fontManager,FontProperties
from audit_contact9 import base_mesh
from audit_geometry10 import clip
from geometry10 import SECTIONS,CORE,ROOT
from rollers10 import config,centers
from body_proxy import SECTIONS as old

cn='C:/Windows/Fonts/msyh.ttc'
fontManager.addfont(cn)
plt.rcParams.update({'font.family':FontProperties(fname=cn).get_name(),'axes.unicode_minus':False,
                     'text.color':'#192e40','xtick.color':'#607182','ytick.color':'#607182'})
c=config()
fig=plt.figure(figsize=(13,7.6),dpi=126,facecolor='#f7fafb')
dark='#132c44'
blue='#006fc1'
orange='#c5660b'
green='#087e71'
red='#c6404d'
fig.text(.051,.925,'底盘碰撞几何核对',size=23,weight='bold')
fig.text(.951,.933,'V10   /   底盘局部坐标系   /   单位 mm',ha='right',size=11,color='#536c7c')
fig.text(.052,.87,'灰色为实际加载的简化网格，虚线为旧主碰撞盒，绿色为新包络。所有导轮均按直径约 27 mm 估算。',size=11)
mesh=base_mesh()*1000.
front=clip(clip(mesh,2,1,-60.),0,-1,145.)
side=clip(mesh,2,1,-22.)
def axes(rect,xlim,ylim,v):
    ax=fig.add_axes(rect,facecolor='white')
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.set_axisbelow(True)
    for sp in ax.spines.values():sp.set_color('#d3dfe5')
    ax.grid(color='#eaf0f4',lw=.7)
    ax.tick_params(length=0,pad=5,labelsize=8)
    ax.set_ylabel(v,rotation=0,labelpad=10)
    ax.set_xlabel('X',labelpad=-9,x=1.055)
    return ax
def plotbox(ax,b,k,color,linestyle):
    x,l=b[0],b[k]
    ax.add_patch(Rectangle((x,l),b[1]-x,b[k+1]-l,lw=1.75,linestyle=linestyle,fill=False,ec=color))
def dim(ax,x,y,h,color):
    ax.annotate('',(x,y+h),(x,y),arrowprops=dict(arrowstyle='<->',color=color,shrinkA=0,shrinkB=0,lw=1.2))
    ax.text(x+3,y+h/2,f'{h:.1f}',rotation=90,ha='center',va='center',color=color,size=10,
            bbox=dict(boxstyle='square,pad=.16',fc='white',ec='none'))
fig.text(.056,.806,'前底板俯视截面',size=14,weight='bold')
a=axes([.047,.136,.30,.63],(138,312),(-194,194),'Y')
a.add_collection(PolyCollection(front[:,:,[0,1]],facecolors='#b5c3ce',edgecolors='none'))
plotbox(a,old[CORE],2,red,'--')
plotbox(a,SECTIONS['nose_plate'],2,green,'-')
for name,(x,y,z) in centers(c):
    if 'corner_front' in name:
        a.add_patch(Rectangle((x-13.5,y-4.5),27,9,color=orange))
dim(a,298,old[CORE][2],old[CORE][3]-old[CORE][2],red)
dim(a,174,SECTIONS['nose_plate'][2],SECTIONS['nose_plate'][3]-SECTIONS['nose_plate'][2],green)
a.set_xticks([150,200,250,300])
fig.text(.392,.806,'底部侧视投影',size=14,weight='bold')
b=axes([.39,.505,.555,.25],(-300,300),(-145,-5),'Z')
b.add_collection(PolyCollection(side[:,:,[0,2]],facecolors='#adbcca',edgecolors='none'))
plotbox(b,old[CORE],4,red,'--')
for name,box in SECTIONS.items():
    if name==CORE or 'plate' in name or name.startswith('guide_mount_'):plotbox(b,box,4,green,'-')
for name,(x,y,z) in centers(c):
    if y<0:continue
    color=orange if 'corner' in name else blue
    b.add_patch(Circle((x,z),13.5,fc=color,alpha=.87,ec='white',lw=1.3))
    b.add_patch(Circle((x,z),3,fc='white',ec='none'))
b.set_yticks([-120,-80,-40])
fig.text(.392,.435,'四角导轮 × 4',color=orange,size=13,weight='bold')
fig.text(.392,.391,'四孔组中心用于估计平面位置，轴高暂定 −81.5。',size=11)
fig.text(.392,.317,'车底导轮 × 4',color=blue,size=13,weight='bold')
fig.text(.392,.273,'支架孔给出的轴心 X 为 −32.60 和 39.55，Z 为 −103.15。',size=11)
fig.text(.392,.192,'待实测',color=dark,size=13,weight='bold')
fig.text(.392,.148,'四角轴心、轮宽、装配间隙、质量、转动阻力和允许载荷。',size=11)
fig.text(.05,.045,'截面取 Z ≤ −60，侧视取 Z ≤ −22。侧视图中左右轮重叠。仅展示部分包络，未绘制腿部和驱动轮。',size=10,color='#59707f')
fig.savefig(ROOT/'results/geometry10_check.png')
