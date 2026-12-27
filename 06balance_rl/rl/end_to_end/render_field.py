"""Reproducible native preview for the driving mesh and the 05 road skill."""
from live_control import Live, OUT
import mujoco as mj
(OUT/'rmuc2027').mkdir(exist_ok=True)
from explore import cad,follow_camera,gas_overlay
import imageio.v2 as iio
s=Live('F');p=s.p
for _ in range(80):s.tick()
m=cad(p)
m.vis.global_.offwidth=1104
m.vis.global_.offheight=640
d=mj.MjData(m)
opt=mj.MjvOption()
opt.geomgroup[3:]=0
opt.tendongroup[:]=0
opt.sitegroup[:]=0
cam=mj.MjvCamera()
with mj.Renderer(m,640,1104) as r:
 for k in ('drive','field','road'):
    if k=='road':
        s=Live('J')
        for _ in range(80):s.tick()
        p=s.p
    d.qpos[:]=p.d.qpos
    mj.mj_forward(m,d)
    follow_camera(cam,s,False)
    if k=='field':
        cam.lookat[:]=[0,0,0]
        cam.distance=26.5
        cam.azimuth=104
        cam.elevation=-56
    r.update_scene(d,cam,scene_option=opt)
    gas_overlay(r.scene,p)
    iio.imwrite(OUT/('rmuc2027/'+k+'_24.jpg'),r.render(),quality=93)
