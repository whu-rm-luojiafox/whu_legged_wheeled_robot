"""Render the exact attached driver camera into a hidden OpenGL context."""
import numpy as np
from drive import ROOT
import glfw
import mujoco as mj
from explore import cad
from manual_v5 import ManualV5
from PIL import Image
if __name__=='__main__':
    assert glfw.init()
    glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
    win=glfw.create_window(960,600,'FPV check',None,None)
    glfw.make_context_current(win)
    s=ManualV5('T')
    for _ in range(75):s.tick()
    m=cad(s.p,True)
    d=mj.MjData(m)
    d.qpos[:]=s.p.d.qpos
    mj.mj_forward(m,d)
    cam=mj.MjvCamera()
    cam.type=mj.mjtCamera.mjCAMERA_FIXED
    cam.fixedcamid=m.camera('driver_fpv').id
    scene=mj.MjvScene(m,maxgeom=500)
    opt=mj.MjvOption()
    opt.geomgroup[3:]=0
    opt.sitegroup[:]=0
    opt.tendongroup[:]=0
    ctx=mj.MjrContext(m,mj.mjtFontScale.mjFONTSCALE_100)
    rect=mj.MjrRect(0,0,960,600)
    mj.mjv_updateScene(m,d,opt,None,cam,mj.mjtCatBit.mjCAT_ALL,scene)
    scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=1
    mj.mjr_render(rect,scene,ctx)
    pixels=np.zeros((600,960,3),dtype=np.uint8)
    mj.mjr_readPixels(pixels,None,rect,ctx)
    assert pixels.std()>10 and not np.all(pixels==pixels[0,0])
    Image.fromarray(pixels[::-1]).save(ROOT/'results/fpv5.png')
    ctx.free()
    glfw.destroy_window(win)
    glfw.terminate()
