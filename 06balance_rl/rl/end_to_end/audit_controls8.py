"""Exercise the rendered V8 buttons via the actual GLFW callbacks, without a visible window."""
import argparse
from unittest.mock import patch

import glfw
import mujoco as mj
import numpy as np
from PIL import Image

import explore
from controls8 import Controls, IDS
from drive import ROOT
from explore_perch8 import PreviewPerch


def check(capture=False):
    view=PreviewPerch()
    # A no-op between clicks keeps simulation time advancing.
    view.smoke_keys='-------'
    draw=Controls.draw
    frames=[]

    def inspect(ui,s,ctx,rect,preview,info,fpv):
        draw(ui,s,ctx,rect,preview,info,fpv)
        index=len(frames)
        window=glfw.get_current_context()
        if capture and index in (0,1,3):
            pixels=np.empty((rect.height,rect.width,3),dtype=np.uint8)
            mj.mjr_readPixels(pixels,None,rect,ctx)
            file=ROOT/'results'/f'controls8_frame_{index}.png'
            Image.fromarray(pixels[::-1]).save(file)

        def click(event):
            x,y,r,b,_=next(target for target in ui.hit if target[-1]==event)
            w,h=glfw.get_window_size(window)
            cursor=((x+r)*w/(2*rect.width),(y+b)*h/(2*rect.height))
            callback=glfw.set_mouse_button_callback(window,None)
            glfw.set_mouse_button_callback(window,callback)
            with patch.object(glfw,'get_cursor_pos',return_value=cursor):
                for action in (glfw.PRESS,glfw.RELEASE):
                    callback(window,glfw.MOUSE_BUTTON_LEFT,action,0)

        if index==0:
            assert s.course=='9' and not s.perch.armed
            click('F')
        elif index==1:
            assert s is frames[0] and s.perch.armed and s.op.length==.32
            click('F')
        elif index==2:
            assert s is frames[0] and not s.perch.armed and s.op.length==s.perch.previous_length
            click('menu')
        elif index==3:
            assert ui.open and s is frames[0]
            click('下落')
        elif index==4:
            assert ui.open and IDS[ui.index]==',' and s is frames[0]
            click('常用')
        elif index==5:
            assert ui.open and ui.index==0
            click(IDS.index('='))
        elif index==6:
            assert not ui.open and s.course=='=' and abs(s.p.height-.05)<1e-6
            glfw.set_window_should_close(window,True)
        frames.append(s)

    with patch.object(Controls,'draw',inspect):
        explore.main(smoke=True,initial='9',preview=view)
    assert len(frames)==7
    for kind in ('perch','terrain'):
        ui=Controls(kind,[])
        for key in '012345689=,-./GHIJKLMNOPTUVY':
            assert ui.route(key,True,'9') is None,key
        assert ui.route('F',True,'9')==(('climb',True) if kind=='perch' else None)
        ui.route('menu',True,'9')
        assert ui.route('W',False,'9')==('W',False)
        assert ui.route(IDS.index('F'),True,'9')==('F',True)
        ui.route('menu',True,'9')
        assert ui.route('escape',True,'9') is None and not ui.open
        assert ui.route('escape',True,'9')==('quit',True)
    print('PASS V8 mouse arm/cancel, menu scene selection, retired keys, F routing and Esc')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--capture',action='store_true')
    check(parser.parse_args().capture)
