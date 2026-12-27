"""Record one Live('T') run without resetting or overwriting any plant state.

At 25 fps each frame represents a 20 ms control tick (half-speed). The CAD
renderer replays joint coordinates. The inset plots the near wheel's measured
centre and the static field profile at y=0, at equal horizontal/vertical scale.
"""
import argparse
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import imageio_ffmpeg as ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from drive import ROOT, R
from explore import cad
from live_control import Live
from rmuc2027.field import terrain

OUT = ROOT/'results/double_step.mp4'
WIDTH, HEIGHT, HEADER, VIEW = 1280, 800, 68, 544
FPS = 25
INK, PALE, WHITE, MINT, GOLD = '#102238', '#a5bbd1', '#f4f7fc', '#5ee6cb', '#ffd18a'


@dataclass
class Sample:
    q: np.ndarray
    wheel: np.ndarray
    vx: float
    tilt: float
    t: float


def sample(p):
    wheels = p.d.xpos[p.wheels]
    near = wheels[np.argmin(wheels[:,1])]
    return Sample(p.d.qpos.copy(), near.copy(), float(p.d.qvel[0]), p.tilt(), float(p.d.time))


def simulate(seed, trigger):
    s = Live('T',seed=seed)
    if s.p.field != 'F':
        raise RuntimeError('T must be the full RMUC field')
    frames = []
    key = release = fire = None
    s.key('W')
    for _ in range(340):
        now = s.p.d.time
        if key is None and s.gap <= trigger:
            key = now
            print(f'7 at {key:.3f} s, tire gap {s.gap:.3f} m',flush=True)
            s.key('7')
        if fire is None and s.jump_time is not None:
            fire = s.jump_time
            print(f'Launch command at {fire:.3f} s',flush=True)
        if release is None and s.phase == 'JUMP' and s.index > 30:
            release = now
            s.key('7',False)
            s.key('W',False)
        frames.append(sample(s.p))
        if fire is not None and now >= fire + 3.-1e-6:
            break
        s.tick()
    if key is None or fire is None or release is None:
        raise RuntimeError(f'Incomplete run: {s.phase} {s.event} {key=} {fire=} {release=}')
    print('Final',s.event,'wheel',frames[-1].wheel,'tilt',frames[-1].tilt,flush=True)
    return s.p, frames, key, release


@lru_cache(None)
def font(size,bold):
    return ImageFont.truetype(str(Path('C:/Windows/Fonts')/('msyhbd.ttc' if bold else 'msyh.ttc')),size)


def label(draw,x,y,txt,size=20,color=WHITE,bold=False,anchor='lm'):
    draw.text((x,y),txt,fill=color,font=font(size,bold),anchor=anchor)


def setup(p):
    m = cad(p)
    m.vis.global_.offwidth = WIDTH
    m.vis.global_.offheight = VIEW
    m.vis.global_.orthographic = 1
    m.vis.global_.fovy = 1.18
    m.vis.quality.offsamples = 2
    m.vis.headlight.ambient[:] = .40
    m.vis.headlight.diffuse[:] = .25
    opt = mj.MjvOption()
    opt.geomgroup[3:] = 0
    opt.sitegroup[:] = 0
    opt.tendongroup[:] = 0
    cam = mj.MjvCamera()
    cam.orthographic = 1
    cam.azimuth, cam.elevation, cam.distance = 81., -10., 1.05
    return m, mj.MjData(m), cam, opt


# West-side, forward +X run. The static cross section shows the 15 cm-wide
# lip on the second step and the 5 cm drop behind it.
def point(x,z):
    return round(32+(x+6.50)*212), round(762-z*212)


@lru_cache(None)
def ground():
    xs = np.arange(-650,-193)
    return [point(x/100.,z) for x,z in zip(xs,terrain()[800,xs+1400])]


def profile(draw,frames,i):
    path = [point(f.wheel[0],f.wheel[2]) for f in frames[:i+1]]
    edge = ground()
    draw.polygon([*edge,(edge[-1][0],HEIGHT),(edge[0][0],HEIGHT)],fill='#223d56')
    draw.line(edge,width=2,fill=PALE)
    draw.line(path,fill=MINT,width=3)
    x,y = path[-1]
    r = round(R*212)
    draw.ellipse((x-r,y-r,x+r,y+r),outline=MINT,width=3)
    draw.ellipse((x-4,y-4,x+4,y+4),fill=MINT)
    a,b = point(-4.82,0)[0],point(-4.02,0)[0]
    draw.line((a,758,b,758),fill=WHITE,width=2)
    for u in (a,b):
        draw.line((u,752,u,764),fill=WHITE,width=2)
    label(draw,(a+b)//2,745,'80 cm',17,WHITE,True,'mm')
    label(draw,32,HEADER+VIEW+27,'近侧轮心轨迹   /   赛场中线剖面',18,MINT,True)
    draw.line((1022,642,1022,770),fill='#31516a',width=2)
    label(draw,1049,654,'一级高度',18,PALE)
    label(draw,1248,654,'20 cm',20,WHITE,True,'rm')
    label(draw,1049,704,'二级凸缘再升',18,PALE)
    label(draw,1248,704,'15 cm',20,WHITE,True,'rm')
    label(draw,1049,754,'凸缘后回落',18,PALE)
    label(draw,1248,754,'5 cm',20,WHITE,True,'rm')


def render(renderer,data,frames,key,release,i):
    f = frames[i]
    m,d,cam,opt = data
    d.qpos[:] = f.q
    mj.mj_forward(m,d)
    x = f.q[0]
    # Pan with the chassis, holding scale and inclination through both jumps.
    cam.lookat[:] = [x+.36,0.,.46+.26/(1.+np.exp(-3.7*(x+4.53)))]
    renderer.update_scene(d,cam,scene_option=opt)
    renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
    img = Image.new('RGB',(WIDTH,HEIGHT),INK)
    img.paste(Image.fromarray(renderer.render()),(0,HEADER))
    draw = ImageDraw.Draw(img)
    label(draw,28,33,'RMUC 2027  ·  两级台阶连跳',25,WHITE,True)
    if f.t < key:
        stage = '按住 W 接近'
    elif f.t < release:
        stage = '按住 W 和 7'
    else:
        stage = '松开 W 制动'
    label(draw,426,34,stage,21,GOLD,True)
    label(draw,591,34,f'纵向速度  {f.vx:+.2f} m/s',19)
    label(draw,818,34,f'倾角  {f.tilt:.1f}°',19)
    label(draw,992,34,f'{f.t:.2f} s',19,PALE)
    label(draw,1250,34,'0.5× 慢放',22,MINT,True,'rm')
    profile(draw,frames,i)
    return img


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--seed',type=int,default=31)
    cli.add_argument('--gap',type=float,default=.65)
    cli.add_argument('--out',type=Path,default=OUT)
    args = cli.parse_args()
    p,frames,key,release = simulate(args.seed,args.gap)
    data = setup(p)
    with mj.Renderer(data[0],VIEW,WIDTH) as renderer:
        writer = ffmpeg.write_frames(str(args.out),(WIDTH,HEIGHT),fps=FPS,codec='libx264',
                                     pix_fmt_out='yuv420p',quality=None,
                                     output_params=['-crf','18','-preset','veryfast','-movflags','+faststart'])
        writer.send(None)
        try:
            for i in range(len(frames)):
                img = render(renderer,data,frames,key,release,i)
                writer.send(img.tobytes())
        finally:
            writer.close()
    count,seconds = ffmpeg.count_frames_and_secs(str(args.out))
    if count != len(frames):
        raise RuntimeError(f'Expected {len(frames)} frames, got {count}')
    print('Wrote',args.out,count,seconds,flush=True)


if __name__ == '__main__':
    main()
