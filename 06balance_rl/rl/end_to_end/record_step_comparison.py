"""Render two independent native MuJoCo runs, aligned at the leading tire edge.

No generated poses. The physics paths are executed by the two benchmark functions
themselves. Sampling every 8 physics steps gives 100 Hz, displayed at 25 fps.
"""
from pathlib import Path
from unittest.mock import patch
from functools import lru_cache
import math

import imageio_ffmpeg as ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from arena import Arena
from compare_contact import trial as contact
from eval_active_step import trial as active
from drive import ROOT
from explore import cad

MODEL = ROOT/'runs/step02/step_120.onnx'
OUT = ROOT/'results/step_comparison.mp4'
W,H,PANEL = 1280,960,352
DT = .00125
DX = .068
FPS = 25
FONTS = Path('C:/Windows/Fonts')
INK,PALE,WHITE = '#14273d','#a3b8cb','#f6f9ff'
CYAN,AMBER = '#55e1c6','#ffc16f'


@lru_cache(maxsize=None)
def font(size,bold=False):
    return ImageFont.truetype(str(FONTS/('msyhbd.ttc' if bold else 'msyh.ttc')),size)


def text(draw,xy,label,size=20,color=WHITE,bold=False,anchor='lm'):
    draw.text(xy,label,font=font(size,bold),fill=color,anchor=anchor)


def simulate(jump):
    raw = Arena.substep
    poses,info = [],{}
    def tap(p):
        raw(p)
        poses.append((p.d.qpos.copy(),float(p.d.qvel[0])))
        nose = max(p.d.xpos[p.wheels,0])+DX
        if nose>=p.edge:
            info.setdefault('edge_tick',len(poses)-1)
        info['plant']=p
    with patch.object(Arena,'substep',tap):
        report = active('9',2.2,31,MODEL) if jump else contact('raise_tuck',.20,2.2,31)
    idx = info['edge_tick']
    print('active' if jump else 'contact',idx,report,flush=True)
    return info['plant'],poses,idx,report


def stage(rel,report,jump):
    if jump:
        if rel<report['arm_s']:return '加速接近'
        if rel<report['launch_s']:return '按下 7   ·   等待起跳'
        if rel<report['first_wheel_top_s']:return '收腿起跳'
        return '落地缓冲' if rel<report['release_s'] else '松开 W'
    if rel<report['tire_face_s']:return '先抬高至 34 cm'
    if rel<report['tire_face_s']+.14:return '碰阶后收腿'
    if rel<report['tire_face_s']+.60:return '重新伸腿'
    return '松开 W'


def setup(p):
    m=cad(p)
    m.vis.global_.offwidth=W
    m.vis.global_.offheight=PANEL
    m.vis.global_.orthographic=1
    m.vis.global_.fovy=1.08
    m.vis.quality.offsamples=2
    m.vis.headlight.ambient[:]=.42
    m.vis.headlight.diffuse[:]=.31
    # Finite display extent prevents checker aliasing at the grazing angle.
    m.geom('floor').size[:2]=[16.,1.]
    m.geom('floor').matid[0]=-1
    m.geom('floor').rgba[:]=[.38,.52,.60,1.]
    m.geom('step').rgba[:]=[.16,.42,.52,1.]
    opt=mj.MjvOption()
    opt.geomgroup[3:]=0
    opt.sitegroup[:]=0
    opt.tendongroup[:]=0
    cam=mj.MjvCamera()
    cam.orthographic=1
    cam.azimuth,cam.elevation,cam.distance=90.,-1.4,6.
    return m,mj.MjData(m),cam,opt


def frame(renderer,setup_data,traces,time):
    m,d,cam,opt=setup_data
    canvas=Image.new('RGB',(W,H),INK)
    draw=ImageDraw.Draw(canvas)
    text(draw,(28,37),'20 cm 台阶越障对比',30,WHITE,True)
    text(draw,(438,39),'速度指令 2.2 m/s     |     初始腿长设定 22 cm     |     侧视',19,PALE)
    text(draw,(W-28,38),'0.25×  慢放',22,CYAN,True,'rm')
    for i,(p,poses,idx,report) in enumerate(traces):
        jump=bool(i)
        tick=idx+round(time/DT)
        q,vx=poses[tick]
        rel=tick*DT
        d.qpos[:]=q
        mj.mj_forward(m,d)
        # Same orthographic scale, smoothly follow each independent run.
        mid=.25*np.tanh((q[0]-p.edge)/.5)
        cam.lookat[:]=[q[0]-mid+.17,0.,.408]
        renderer.update_scene(d,cam,scene_option=opt)
        y=76+i*(PANEL+52)
        foundation=renderer.scene.geoms[renderer.scene.ngeom]
        mj.mjv_initGeom(foundation,mj.mjtGeom.mjGEOM_BOX,np.array([16.,1.,.12]),
                       np.array([0.,0.,-.121]),np.eye(3).ravel(),np.array([.21,.34,.45,1.],np.float32))
        renderer.scene.ngeom+=1
        canvas.paste(Image.fromarray(renderer.render()),(0,y+52))
        color=CYAN if jump else AMBER
        draw.rectangle((0,y,W,y+51),fill='#1b354c')
        draw.rectangle((0,y,7,y+51),fill=color)
        text(draw,(28,y+25),'B   主动跳跃' if jump else 'A   接触收腿',23,color,True)
        text(draw,(250,y+25),stage(rel,report,jump),20,WHITE)
        text(draw,(588,y+25),f'车速  {vx:+.2f} m/s',20,WHITE)
        tilt=math.degrees(math.acos(np.clip(d.xmat[p.base,8],-1.,1.)))
        text(draw,(834,y+25),f'倾角  {tilt:04.1f}°',20,WHITE)
        body=report['nonwheel_step_s']
        hit=body is not None and rel>=body
        text(draw,(W-25,y+25),'非轮部件已碰阶' if hit else '非轮部件未碰阶',19,'#ffb78c' if hit else PALE,True,'rm')
        # Scale bar in the vertical plane of motion. Both views use a 1.08 m FOV.
        px=PANEL/float(m.vis.global_.fovy)
        bottom=round(y+52+PANEL/2+px*cam.lookat[2]*math.cos(math.radians(cam.elevation)))
        high=round(bottom-.2*px*math.cos(math.radians(cam.elevation)))
        draw.rounded_rectangle((W-119,high-11,W-16,bottom+11),9,fill=INK)
        draw.line((W-101,high,W-101,bottom),fill=WHITE,width=2)
        for z in (high,(bottom+high)//2,bottom):
            draw.line((W-107,z,W-95,z),fill=WHITE,width=2)
        text(draw,(W-87,(bottom+high)//2),'20 cm',17,WHITE,True)
    text(draw,(28,920),'独立仿真    ·    同一初始种子 31    ·    以轮胎前缘到达台阶立面为零时刻',18,PALE)
    text(draw,(W-30,920),f'相对时间   {time:+.2f} s',21,WHITE,True,'rm')
    return canvas


def main():
    traces=[simulate(False),simulate(True)]
    data=setup(traces[0][0])
    with mj.Renderer(data[0],PANEL,W) as renderer:
        writer=ffmpeg.write_frames(str(OUT),(W,H),fps=FPS,codec='libx264',pix_fmt_out='yuv420p',
                                  quality=None,macro_block_size=16,output_params=['-crf','18','-preset','veryfast','-movflags','+faststart'])
        writer.send(None)
        try:
            for i in range(-155,149):
                img=frame(renderer,data,traces,i*.01)
                writer.send(np.asarray(img).tobytes())
        finally:
            writer.close()
    print('Wrote',OUT,ffmpeg.count_frames_and_secs(str(OUT)),flush=True)


if __name__=='__main__':
    main()
