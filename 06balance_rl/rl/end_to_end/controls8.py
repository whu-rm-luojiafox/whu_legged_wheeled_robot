"""Compact simulation viewer. All scene changes require a deliberate menu selection."""
from functools import lru_cache
from pathlib import Path
import os
import glfw
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

# Internal menu ids match the old scene builder. They aren't keyboard shortcuts.
PAGES={
    '常用': (('restart','重開本場'),('F','RMUC 賽場'),('T','二級台階'),
             ('1','平地'),('=','5 cm 小階'),('9','20 cm 台階')),
    '其他地形': (('K','2 cm 小階'),('P','3 cm 小階'),('L','4 cm 小階'),
                ('0','6 cm 小階'),('8','10 cm 台階'),('J','公路區'),
                ('Y','連續四階'),('U','連續五階')),
    '下落': ((',','下落 4 cm'),('I','下落 10 cm'),('.','下落 15 cm'),
             ('O','下落 20 cm'),('/','下落 30 cm')),
    '自救': (('2','前倒'),('3','後倒'),('4','倒扣'),('5','左側倒'),('6','右側倒')),
    '對照與顯示': (('M','切換對照版本'),('N','換一組初態'),('G','氣彈簧顯示'),
                  ('V','賽場俯視'),('H','場地細節'),('B','切換視角')),
}
ITEMS=[item for page in PAGES.values() for item in page]
IDS=[key for key,_ in ITEMS]
NAV={glfw.KEY_TAB:'menu',glfw.KEY_UP:'up',glfw.KEY_DOWN:'down',
     glfw.KEY_LEFT:'left',glfw.KEY_RIGHT:'right',glfw.KEY_ENTER:'enter',
     glfw.KEY_KP_ENTER:'enter',glfw.KEY_ESCAPE:'escape'}
OPERATE={'W','A','S','D','Q','E','X','C','Z','7','B','R',' ','SHIFT'}
FONT_DIR=Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'


@lru_cache(maxsize=12)
def font(size,bold=False):
    for name in (('msjhbd.ttc','msyhbd.ttc') if bold else ('msjh.ttc','msyh.ttc')):
        if (FONT_DIR/name).is_file():return ImageFont.truetype(str(FONT_DIR/name),size)
    return ImageFont.truetype('DejaVuSans.ttf',size)


@lru_cache(maxsize=96)
def panel(width,height,items):
    canvas=Image.new('RGB',(width,height),'#111b27')
    draw=ImageDraw.Draw(canvas)
    for left,top,right,bottom,label,style in items:
        if style in ('action','option','selected'):
            color={'action':'#65efd0','option':'#243447','selected':'#abdcff'}[style]
            draw.rounded_rectangle((left,top,right-1,bottom-1),radius=6,fill=color)
        fg={'action':'#09201e','selected':'#0e2233','muted':'#c2ced9','warn':'#ffd083'}.get(style,'#f1f7fe')
        size=16 if style!='muted' else 14
        f=font(size,style in ('action','selected','title'))
        while size>10 and draw.textlength(label,font=f)>right-left-6:
            size-=1
            f=font(size)
        draw.text(((left+right)//2,(top+bottom)//2),label,font=f,anchor='mm',fill=fg)
    return np.ascontiguousarray(np.asarray(canvas)[::-1]).reshape(-1,1)


class Controls:
    def __init__(self,kind,events):
        self.kind=kind
        self.events=events
        self.open=False
        self.index=0
        self.hit=[]
        self.last_size=(0,0)

    def attach(self,win,camera):
        def mouse(w,key,action,mods):
            if key==glfw.MOUSE_BUTTON_LEFT and action==glfw.PRESS:
                wx,wy=glfw.get_window_size(w)
                if not wx or not wy:return
                x,y=glfw.get_cursor_pos(w)
                fw,fh=self.last_size
                x,y=x*fw/wx,y*fh/wy
                for a,b,c,d,event in reversed(self.hit):
                    if a<=x<c and b<=y<d:
                        camera.drag=None
                        self.events.append((event,True))
                        if event=='F':self.events.append(('F',False))
                        return
                if self.open:
                    self.events.append(('menu',True))
                    return
            camera.button(w,key,action,mods)
        glfw.set_mouse_button_callback(win,mouse)

    def route(self,key,down,course):
        if key=='menu':
            if down:
                self.open=not self.open
                self.index=0
            return
        if key=='escape':
            if down:
                if self.open:self.open=False
                else:return 'quit',True
            return
        if self.open and down:
            if key in PAGES:
                self.index=IDS.index(PAGES[key][0][0])
                return
            if key in ('up','down','left','right'):
                self.index=(self.index+dict(up=-3,down=3,left=-1,right=1)[key])%len(ITEMS)
                return
            if key=='enter' or isinstance(key,int):
                selected=IDS[self.index if key=='enter' else key]
                self.open=False
                return (course if selected=='restart' else selected),True
        # Only the operator can arm climbing. No direct scene/diagnostic hotkeys.
        if key=='F' and self.kind=='perch':
            if down:self.open=False
            return 'climb',down
        if key in OPERATE:
            if down:self.open=False
            return key,down

    def draw(self,s,ctx,rect,preview,info,fpv):
        w,h=rect.width,rect.height
        localize=getattr(preview,'ui_text',None)
        self.last_size=(w,h)
        self.hit=[]
        if w<260 or h<160:return
        def show(x,y,width,height,entries):
            draws=[]
            for a,b,c,d,label,style,event in entries:
                if localize:label=localize(label)
                draws.append((a,b,c,d,label,style))
                if event is not None:self.hit.append((x+a,y+b,x+c,y+d,event))
            mj.mjr_drawPixels(panel(width,height,tuple(draws)),None,mj.MjrRect(x,h-y-height,width,height),ctx)

        a=getattr(s,'perch',None)
        enabled=s.op.enabled and not s.guard and s.phase=='DRIVE'
        custom=getattr(preview,'operator_panel',None)
        if not custom and self.kind=='perch':
            tag='V7 對照' if preview.compare else 'V8 攀爬'
            label='F   升腿準備' if preview.compare else 'F   升腿攀爬'
            hint='按 F 或點左側按鈕升至 32 cm     W 前進    7 跳躍'
            if a is not None and a.armed:
                label='F   取消'
                if a.k:hint='正在攀爬，保持 W'
                elif not a.raised():hint='升腿中，請稍候'
                elif abs(float(s.p.d.ten_length[:2].mean())-.32)>.012 or abs(s.p.d.sensor('chassis_gyro').data[1])>.35:
                    hint='姿態調整中'
                else:hint='已升腿，按住 W 前進' if 'W' not in s.op.held else '保持 W 前進'
            elif a is not None and a.k==len(a.seq) and a.k:
                hint='動作結束，請確認平衡'
            if preview.compare:hint='V7 對照，只升腿、不攀爬'
        elif not custom:
            tag='V7.1 對照' if preview.trial==preview.old else 'V8 行駛'
            label='X 升腿 / C 降腿'
            hint='WASD 行駛    7 跳躍    空白鍵 停車'
        if s.guard:hint='傾角保護，按 R 失能'
        elif not s.op.enabled:hint='已失能，按 R 使能'
        elif s.phase!='DRIVE':hint='跳躍或恢復中' if s.phase in ('JUMP','LAND','PRELOAD') else s.phase
        elif s.driver is None:hint='自救測試，請從選單切換場景'
        elif getattr(s.driver,'brake',False):hint='撞擊保護，鬆開 W 或按 S 後退'
        # Keep power, notices and impact diagnostics visible even when the menu is closed.
        lines=info.splitlines()
        lines=[v.replace('1 for manual driving','Tab for scenes') for v in lines
               if v.startswith(('MANUAL','FPV','Body now','Gas springs','Sim wheel rise',
               'Excess tilt','7 unavailable','Climb unavailable','Landing not confirmed')) or v==s.notice]
        if custom:
            tag,label,hint,enabled,lines=custom(s,lines)
        if lines:
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL,mj.mjtGridPos.mjGRID_TOPLEFT,rect,'\n'.join(lines),'',ctx)
        width=min(w-16,850)
        left=8
        key=min(160,width//4)
        menu=min(114,width//5)
        clickable=a is not None and enabled
        show(left,h-62,width,54,[
            (7,7,key,47,label,'action' if clickable else 'title','F' if clickable else None),
            (key+5,5,width-menu-5,49,hint,'warn' if s.guard or not enabled else 'title',None),
            (width-menu,7,width-7,47,'Tab   關閉' if self.open else 'Tab   選單','option','menu')])
        scene=dict(ITEMS).get(s.course,s.course)
        header=f'{tag}    {scene}    |    僅供模擬'
        if fpv:header+='    第一人稱'
        if w>=510:show(w-306,8,298,33,[(2,1,296,32,header,'muted',None)])
        if not self.open:return
        width=min(w-16,560)
        page=next(name for name,items in PAGES.items() if ITEMS[self.index] in items)
        rows=(len(PAGES[page])+2)//3
        help_height=54 if h>=325 else 0
        row=min(41,(h-142-help_height)//rows)
        if row<16:return
        height=72+rows*row+help_height
        entries=[(6,1,width-6,29,'切換場景會重開   ·   點選或用方向鍵和 Enter','muted',None)]
        col=(width-12)//len(PAGES)
        for i,name in enumerate(PAGES):
            entries.append((6+i*col,30,3+(i+1)*col,62,name,'action' if name==page else 'option',name))
        for i,(code,name) in enumerate(PAGES[page]):
            x=6+i%3*((width-12)//3)
            y=68+i//3*row
            index=IDS.index(code)
            entries.append((x,y,x+(width-12)//3-4,y+row-3,name,'selected' if index==self.index else 'option',index))
        y=70+rows*row
        if help_height:
            entries.extend([(5,y,width-5,y+25,'WASD 行駛    Shift 加速    Q/E 旋轉    X/C 升降    Z 復位    B 視角','muted',None),
                            (5,y+24,width-5,y+49,'7 跳躍，長按連跳    空白鍵 停車    R 使能／失能    Esc 關閉選單','muted',None)])
        show(left,h-height-70,width,height,entries)
