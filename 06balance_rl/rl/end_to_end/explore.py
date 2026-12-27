"""Interactive MuJoCo viewer. Only course keys and N create a new plant."""
import time
from functools import lru_cache

import glfw
import mujoco as mj
import numpy as np

from live_control import Arena, Live, MODEL, POSE_KEYS, STEPS, SPAWNS
from light_view import visual_model


def cad(p,high=False):
    m = visual_model(p,high)
    m.vis.headlight.ambient[:] = .44
    m.vis.headlight.diffuse[:] = .45
    if p.field:
        m.vis.headlight.ambient[:]=.34
        m.vis.headlight.diffuse[:]=.16
    for j in np.flatnonzero(m.geom_group == 2):
        b = m.body(m.geom_bodyid[j]).name
        if b in ('link_001','link_002','link_005'):
            m.geom_rgba[j,:3] = [.95,.42,.10]
        if b in ('link_008','link_009','link_012'):
            m.geom_rgba[j,:3] = [.04,.46,.8]
    return m


def gas_overlay(scene, p):
    # Diagnostic barrel/rod markers between the actual pins. No collision shapes.
    for a, b in p.spring_sites:
        x, y = p.d.site_xpos[[a,b]]
        joint = x+.095*(y-x)/max(.105,np.linalg.norm(y-x))
        for start, end, radius, color in [(x,joint,.012,[.1,.18,.19,1]),(joint,y,.006,[.99,.77,.20,1])]:
            g = scene.geoms[scene.ngeom]
            typ = mj.mjtGeom.mjGEOM_CAPSULE
            mj.mjv_initGeom(g,typ,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array(color,np.float32))
            mj.mjv_connector(g,typ,radius,start,end)
            scene.ngeom += 1


def status(s, show_gas, high=False, *, manual=True):
    """Keep the manual display independent of the legacy distance and route helpers."""
    if not manual:
        return legacy_status(s,show_gas,high)
    p=s.p
    speed=float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]])
    gyro=p.d.sensor('chassis_gyro').data
    lines=[
        f'{"V5" if hasattr(s,"drop_count") else "V4"}   MANUAL   {s.phase}    vx {speed:+.2f} m/s    yaw {gyro[2]:+.2f} rad/s'
        f'    leg {100*np.mean(p.d.ten_length[:2]):.1f} / {100*s.op.length:.1f} cm',
    ]
    if s.phase=='DRIVE' and s.driver:
        lines.append(f'DRIVE 06   H{s.driver.h}    ref {s.op.speed:+.2f} m/s    {s.op.turn:+.2f} rad/s')
    elif s.phase=='PRELOAD':
        why=('adjusting leg height' if abs(s.op.height-.22)>=.002 else
             'waiting for posture and wheel speed')
        lines.append(f'7 accepted   |   {why}   {s.preparing*.02:.2f} s   |   Space cancels')
    elif s.phase in ('JUMP','LAND'):
        step=('Crouch / takeoff' if s.index<9 else 'Jump') if s.phase=='JUMP' else 'Landing recovery'
        if s.event=='TOUCHDOWN':step='Load detected / absorbing'
        lines.append(f'{step}   |   {s.event}')
    if s.button.down or s.button.count:
        state=('7 held   |   repeat after balance' if s.button.repeat else '7 held   |   repeat stopped') if s.button.down else '7 released   |   no repeat'
        lines.append(f'Jumps started {s.button.count}   |   {state}')
    if s.guard and hasattr(s,'drop_count'):
        lines.append('TILT LOCK    |   R off, R recover' if s.severe else 'TILT LOCK    |   stop, wait for stable posture or R off')
    elif getattr(s,'drop_index',-1)>=0:
        lines.append('DESCENT   |   recovering, 7 temporarily blocked')
        if s.notice_ticks and s.notice.startswith('7 '):lines.append(s.notice)
    elif s.notice_ticks:
        lines.append(s.notice)
    elif s.phase=='OFF':
        lines.append('R to enable and stand up')
    elif s.phase=='SETTLING':
        lines.append('Waiting for linkage to settle')
    elif s.phase=='DRIVE' and not s.button.down:
        if not s.driver:
            lines.append('Self-righting test   |   1 for manual driving')
        elif s.guard or s.cooldown:
            lines.append('7 unavailable   |   check balance')
        else:
            ready='Ready' if s.launch_mode() is not None else 'Will prepare'
            lines.append(f'{ready}   |   tap 7 once or hold for repeated jumps')
    # Observed heights and collision loads are post-step simulation diagnostics.
    if s.jump_time is not None:
        rise=f'Sim wheel rise {100*s.peak:.1f} cm'
        if s.lift_time is not None and s.key_time is not None and s.button.count==1:
            rise+=f'   |   7 to lift {1000*(s.lift_time-s.key_time):.0f} ms'
        lines.append(rise)
    f=s.footing
    if f.impact:
        now=f.current or 'clear'
        lines.append(f'Body now {now}  |  history {f.name}  peak {f.worst:.0f} N   longest {1000*f.longest*p.m.opt.timestep:.1f} ms')
    if show_gas:
        lines.append('Gas springs   L / R   '+ ' / '.join(f'{f:.0f} N' for f in p.d.actuator_force[6:]))
    return '\n'.join(lines)


def legacy_status(s, show_gas, high=False):
    p = s.p
    speed = float(np.dot(p.d.qvel[:2],p.d.xmat[p.base,[0,3]]))
    terrain = {'T':'RMUC 2027   Two steps','F':'RMUC 2027   Free drive','J':'RMUC 2027   Red road'}.get(s.course, f'Step {p.height*100:.0f} cm' if p.height else 'Flat')
    lines = [f'LIVE   {terrain}   {s.phase}    vx {speed:+.2f} m/s    yaw {p.d.qvel[5]:+.2f} rad/s    leg {100*np.mean(p.d.ten_length[:2]):.1f} / {100*s.op.length:.1f} cm    1x target']
    if s.driver and s.driver.active:
        lines.append(f'DRIVE 06   H{s.driver.h}    ref {s.op.speed:+.2f} m/s    {s.op.turn:+.2f} rad/s')
    elif s.fast_flat or s.shelf_stop is not None:
        lines.append('06   |   '+('First shelf brake' if s.shelf_stop else 'Quick flat jump'))
    elif s.skill:
        lines.append('CENTRE 06   |   20 cm + 15 cm lip   |   hold 7 for both' if s.paired else
                     'STEP 06   |   active jump   |   PPO + launch reference')
    else:
        lines.append('05 skill / reference controller')
    if s.footing.impact:
        f=s.footing
        lines.append(f'BODY   {f.name}   peak point load {f.worst:.0f} N   longest {1000*f.longest*p.m.opt.timestep:.1f} ms')
    if s.button.count or s.flat_wait or s.phase=='ARMED':
        mode=('SECOND' if s.button.count>=2 else 'HOLD 7 for second' if s.button.repeat else 'SINGLE')
        lines.append(f'{mode}   |   '+('waiting for posture' if s.flat_wait else '7 down' if s.button.down else '7 released'))
    if s.guard and s.phase=='DRIVE':
        lines.append('BODY LOAD STOP   |   release controls and inspect   |   R to disable')
    elif s.stop_tick is not None:
        lines.append(f'BRAKING   |   {s.event}   |   Release W, wait for balance')
    elif s.forward_lock:
        lines.append('Forward locked   |   release W before driving again')
    elif s.phase=='ARMED':
        action='centre approach' if s.pair_edge is not None else 'quick jump' if s.quick else 'crouch'
        lines.append(f'7 queued  |  keep W held  |  {s.gap*100:.0f} cm to edge  |  {action}')
    elif s.notice_ticks:
        lines.append(s.notice)
    elif s.phase == 'OFF':
        lines.append('R to enable and stand up')
    elif s.phase == 'SETTLING':
        lines.append('Waiting for linkage to settle')
    elif s.phase == 'PRELOAD':
        phase = 'Crouch' if s.index <= len(s.heights)-(22 if s.stair and not s.skill else 8) else 'Extending'
        if s.skill:
            lines.append(phase+('   |   brake on landing' if s.release_requested else '   |   release W now to stop on top'))
        else:
            lines.append(phase+('   |   keep holding W' if s.jump_speed >= .42 else ''))
    elif s.phase=='JUMP' and s.paired:
        part='Hop 1' if s.index<=22 else 'Hop 2'
        lines.append(part+('   |   release W to stop on top' if 'W' in s.op.held else '   |   brake on landing'))
    elif s.phase == 'JUMP':
        lines.append('RELEASE W NOW   |   short platform' if s.short_deck and s.skill and 'W' in s.op.held
                     else f'Jump    {(p.d.time-s.jump_time)*1000:.0f} ms')
    elif s.driver and s.phase=='DRIVE' and not s.cooldown:
        from jump_terrain import survey
        from step_assist import launch_gap,PROMPT,LATE
        r=survey(p)
        if r.kind=='pair':
            cue='Tap 7 for one   |   hold 7 for both' if r.gap>=.53 and s.op.speed<1.875 else 'Outside two-step range'
        elif r.jumpable:
            margin=r.gap-launch_gap(s.op.height,s.op.drive_speed)
            cue='PRESS 7' if -LATE<=margin<=PROMPT else ('Too late' if margin<0 else 'Hold W')
            if abs(s.op.height-.22)<.003 and r.gap>=s.quick_min(r.edge) and margin<-LATE and (
                    r.kind=='road' or abs(r.slope)<.012):
                cue='Quick jump   |   PRESS 7'
        else:
            cue='Release W   |   insufficient clearance'
        if r.kind!='open':lines.append(f'{r.kind.upper()}   {100*r.gap:.0f} cm    {cue}')
        else:lines.append('Open    |    7 to jump    |    hold 7 to request a second')
    elif s.profile and s.phase=='DRIVE' and s.gap>0:
        lines.append(f'Tire gap {100*s.gap:.1f} cm   |   '+('PRESS 7' if s.ready else 'Approach straight'))
    if s.p.field:
        lines.append(f'X {p.d.qpos[0]:+.2f} m    Y {p.d.qpos[1]:+.2f} m    H Detail  '+('ON' if high else 'OFF'))
    if s.jump_time is not None and s.phase != 'PRELOAD':
        text = (f'Overall rise {s.peak*100:.1f} cm' if s.paired else f'Wheel rise {s.peak*100:.1f} cm')
        if not s.stair and s.lift_time is not None and s.key_time is not None and s.button.count==1:
            text+=f'   7 to lift {(s.lift_time-s.key_time)*1000:.0f} ms'
        if s.stair and s.key_gap is not None:
            text += f'    key {100*s.key_gap:.0f} cm   start {100*s.last_gap:.0f} cm'
            if s.skill and p.monitor:
                check=p.monitor
                if s.lift_time is not None and s.key_time is not None:
                    text+=f'   7 to lift {(s.lift_time-s.key_time)*1000:.0f} ms'
                if check.body:text+='   BODY CONTACT'
                elif check.face:text+='   TIRE HIT EDGE'
                elif check.ok:text+='   LANDED'
                elif s.event=='MISSED':text+='   Not settled'
                elif check.touched:text+='   Settling'
                if check.crest or check.crest_back:text+='   LIP TOUCH'
            elif s.top_ticks >= 25:
                text += '    BOTH WHEELS ON TOP'
            elif p.d.time-s.jump_time > 2.4:
                text += '    No stable top contact'
        lines.append(text)
    if show_gas:
        lines.append('Gas springs   L / R   '+ ' / '.join(f'{f:.0f} N' for f in p.d.actuator_force[6:]))
    return '\n'.join(lines)


def follow_camera(cam,s,overview):
    xyz=s.p.d.qpos[:3]
    if overview:
        cam.lookat[:]=[0.,0.,.15]
        cam.azimuth,cam.elevation,cam.distance=90.,-89.9,24.8
    elif s.p.field:
        yaw=s.op.yaw
        cam.lookat[:]=xyz+[.46*np.cos(yaw),.46*np.sin(yaw),.12]
        cam.azimuth,cam.elevation,cam.distance=np.degrees(yaw)+47.,-23.,2.45
    else:
        cam.azimuth,cam.elevation,cam.distance=111.,-15.,1.95
        cam.lookat[:]=[xyz[0]+(.23 if s.profile else .08),xyz[1],.32+np.clip(xyz[2]-.33,0.,.2)]


class CameraInput:
    """Persistent offsets relative to the moving look-at point. One pose per view."""
    def __init__(self,cam):
        self.cam=cam
        self.top=False
        self.drag=None
        self.pose={}
        self.reset()

    def reset(self):
        self.pose[self.top]=[0.,0.,1.,np.zeros(3)]
        self.drag=None

    def apply(self,s,overview):
        if overview!=self.top:
            self.top=overview
            self.drag=None
        if self.top not in self.pose:self.reset()
        follow_camera(self.cam,s,overview)
        az,el,zoom,pan=self.pose[overview]
        self.cam.azimuth+=az
        self.cam.elevation=float(np.clip(self.cam.elevation+el,-89.9,55))
        self.cam.distance*=zoom
        self.cam.lookat[:]+=pan

    def move(self,win,x,y):
        if self.drag is None:return
        key,u,v=self.drag
        dx,dy=x-u,y-v
        self.drag=key,x,y
        view=self.pose[self.top]
        if key==glfw.MOUSE_BUTTON_LEFT:
            view[0]=(view[0]-.32*dx)%360.
            change=np.clip(self.cam.elevation-.27*dy,-89.9,55)-self.cam.elevation
            view[1]=float(np.clip(view[1]+change,-90.,150.))
        else:
            a,e=np.radians([self.cam.azimuth,self.cam.elevation])
            right=np.array([np.sin(a),-np.cos(a),0.])
            up=np.array([-np.sin(e)*np.cos(a),-np.sin(e)*np.sin(a),np.cos(e)])
            view[3]+=(dy*up-dx*right)*self.cam.distance/max(1,glfw.get_window_size(win)[1])

    def scroll(self,win,dx,dy):
        view=self.pose[self.top]
        view[2]=float(np.clip(view[2]*np.exp(-.13*dy),.025 if self.top else .25,2. if self.top else 15.))

    def button(self,win,key,action,mods):
        if key==glfw.MOUSE_BUTTON_MIDDLE and action==glfw.PRESS:
            self.reset()
        elif key in (glfw.MOUSE_BUTTON_LEFT,glfw.MOUSE_BUTTON_RIGHT):
            self.drag=(key,*glfw.get_cursor_pos(win)) if action==glfw.PRESS else None

    def attach(self,win):
        glfw.set_cursor_pos_callback(win,self.move)
        glfw.set_mouse_button_callback(win,self.button)
        glfw.set_scroll_callback(win,self.scroll)


def locator(scene,s):
    # View-only marker above the car on the overview map.
    xyz=s.p.d.qpos[:3].copy()
    xyz[2]+=1.0
    g=scene.geoms[scene.ngeom]
    mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_ARROW,np.ones(3),xyz,np.eye(3).ravel(),np.array([1.,.82,.02,1.],np.float32))
    mj.mjv_connector(g,mj.mjtGeom.mjGEOM_ARROW,.19,xyz,xyz+1.15*s.p.d.xmat[s.p.base].reshape(3,3)[:,0])
    scene.ngeom+=1


def main(smoke=False,initial='1',baseline=False,legacy_jump=False,v4=False,fpv=False,*,preview=None):
    manual=not (baseline or legacy_jump)
    if preview is not None:
        Controller=preview.controller
    elif manual and not v4:
        from manual_v5 import ManualV5 as Controller
    elif manual:
        from manual_live import ManualLive as Controller
    else:
        Controller=Live
    if not glfw.init():
        raise RuntimeError('GLFW unavailable')
    if smoke:
        glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
    glfw.window_hint(glfw.SAMPLES,4)
    label=('Manual jump V4' if v4 else 'Manual jump V5') if manual else 'Baseline 05' if baseline else 'Local terrain'
    if preview is not None:label=preview.title
    win = glfw.create_window(1160,720,'Balance 06 | MuJoCo | '+label,None,None)
    if not win:
        raise RuntimeError('OpenGL window unavailable')
    glfw.make_context_current(win)
    glfw.swap_interval(1)
    opt = mj.MjvOption()
    opt.geomgroup[3:] = 0
    opt.sitegroup[:] = 0
    opt.tendongroup[:] = 0
    cam = mj.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 1.95, 111, -15
    camera=CameraInput(cam)
    camera.attach(win)
    events = []
    ui=None
    if getattr(preview,'compact8',None):
        from controls8 import Controls, NAV, IDS
        ui=Controls(preview.compact8,events)
        ui.attach(win,camera)

    def press(w,key,scan,action,mod):
        if ui and key in NAV:
            if action==glfw.PRESS:events.append((NAV[key],True))
            return
        if action == glfw.PRESS and key == glfw.KEY_HOME:
            camera.reset()
            return
        if action == glfw.PRESS and key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(w,True)
        if glfw.KEY_KP_0 <= key <= glfw.KEY_KP_9:
            key += glfw.KEY_0-glfw.KEY_KP_0
        if key in (glfw.KEY_LEFT_SHIFT,glfw.KEY_RIGHT_SHIFT) and action!=glfw.REPEAT:
            events.append(('SHIFT',action==glfw.PRESS))
        if 32 <= key <= 90 and action != glfw.REPEAT:
            events.append((chr(key),action == glfw.PRESS))

    glfw.set_key_callback(win,press)

    @lru_cache(maxsize=5)
    def display(h,edge,field,high):
        m = cad(Arena(h,edge,field='F' if field else None),high)
        return m, mj.MjData(m), mj.MjvScene(m,maxgeom=500), mj.MjrContext(m,mj.mjtFontScale.mjFONTSCALE_150)

    from motion_trace import MotionTrace
    new_trace=preview.trace if preview is not None else MotionTrace
    trace=None if smoke else new_trace()
    seed = 31
    s = Controller(initial,seed=seed,use_drive=not baseline)
    overview=high=False
    def focus(win,focused):
        if not focused:
            camera.drag=None
            events.append(('7',False))
            events.append((' ',True))
    glfw.set_window_focus_callback(win,focus)
    current = display(s.p.height,s.p.edge,bool(s.p.field),high and bool(s.p.field))
    show_gas = ui is None
    acc = 0.
    prev = time.perf_counter()
    script = list('1XCZ7RR2RN3R4R5R6R08GG9W7 FVVHHJWV7V '+('' if baseline else 'TW7 ')+'1') if smoke else []
    if smoke and manual:
        # Test both 7 keys, release, focus loss and power interruption on flat
        # ground. The remaining course changes only check the renderer.
        script=list('1XCZ17u1W7fR2RN3R4R5R6R08GG9 FBVBVHHJVV TB1B')
        if preview is not None:script[:0]=preview.smoke_keys
    try:
        while not glfw.window_should_close(win):
            glfw.poll_events()
            if smoke:
                if not script:
                    break
                key = smoke_key = script.pop(0)
                if manual and key=='7':
                    for _ in range(50):s.tick()
                    assert not s.button.down and s.jump_time is None
                    keycode=glfw.KEY_KP_7 if 'W' in s.op.held else glfw.KEY_7
                    press(win,keycode,0,glfw.PRESS,0)
                    press(win,keycode,0,glfw.REPEAT,0)
                elif manual and key=='u':
                    press(win,glfw.KEY_7,0,glfw.RELEASE,0)
                elif manual and key=='f':
                    focus(win,False)
                elif ui and key=='@':
                    before_climb=s
                    was_armed=s.perch.armed
                    press(win,glfw.KEY_F,0,glfw.PRESS,0)
                    press(win,glfw.KEY_F,0,glfw.REPEAT,0)
                    press(win,glfw.KEY_F,0,glfw.RELEASE,0)
                elif ui and key in IDS and key!='B':
                    press(win,glfw.KEY_TAB,0,glfw.PRESS,0)
                    for _ in range(IDS.index(key)):
                        press(win,glfw.KEY_RIGHT,0,glfw.PRESS,0)
                    press(win,glfw.KEY_ENTER,0,glfw.PRESS,0)
                else:
                    press(win,ord(key),0,glfw.PRESS,0)
                if not manual and key == '7' and s.course in ('9','J','T'):
                    for _ in range(230):
                        if s.ready:
                            break
                        s.tick()
                    assert s.ready and s.jump_time is None
            for key,down in events:
                if ui:
                    routed=ui.route(key,down,s.course)
                    if routed is None:continue
                    key,down=routed
                    if key=='quit':
                        glfw.set_window_should_close(win,True)
                        continue
                    if key=='climb':
                        if trace:trace.key('F',down)
                        s.key('F',down)
                        continue
                switch=preview is not None and key==preview.switch_key
                if down and (key in SPAWNS or key in POSE_KEYS or key in STEPS or key in ('1','N') or (key=='T' and not baseline)
                             or switch or (preview is not None and key in preview.steps)):
                    if trace:trace.flush()
                    if switch:preview.switch()
                    else:seed = seed+1 if key == 'N' else 31
                    if trace:trace=new_trace()
                    s = Controller(s.course if key == 'N' or switch else key,seed,use_drive=not baseline)
                    current = display(s.p.height,s.p.edge,bool(s.p.field),high and bool(s.p.field))
                    overview=False
                    acc = 0.
                    prev = time.perf_counter()
                elif down and key=='B':
                    fpv=not fpv
                    overview=False
                elif down and key == 'V' and s.p.field:
                    fpv=False
                    overview=not overview
                elif down and key=='H' and s.p.field:
                    high=not high
                    current=display(s.p.height,s.p.edge,True,high)
                    prev=time.perf_counter()
                elif down and key == 'G':
                    show_gas = not show_gas
                else:
                    if trace:trace.key(key,down)
                    s.key(key,down)
            events.clear()
            now = time.perf_counter()
            acc += min(.25,now-prev)
            prev = now
            if smoke:
                acc = .02
            while acc >= .02:
                s.tick()
                if trace:
                    trace.frame(s)
                    if trace.warning:
                        print(trace.warning,flush=True)
                        trace.warning=''
                acc -= .02
            if smoke and manual:
                if ui and smoke_key=='@':
                    assert s is before_climb and s.perch.armed!=was_armed
                elif smoke_key=='7':
                    assert s.button.down and s.phase in ('PRELOAD','JUMP'),(s.phase,s.event,s.notice)
                elif smoke_key in ('u','f'):
                    assert not s.button.down
                    if smoke_key=='u':
                        for _ in range(140):s.tick()
                        assert s.button.count==1
                elif smoke_key=='R' and s.course=='1':
                    assert s.phase=='OFF' and not s.button.down and np.all(s.last_u==0.)
            elif smoke and key == '7':
                if s.flat_wait:
                    for _ in range(125):
                        if not s.flat_wait:break
                        s.tick()
                if s.phase=='ARMED':
                    for _ in range(175):
                        if s.phase!='ARMED':break
                        s.tick()
                if s.course=='T':
                    assert s.paired and s.phase=='JUMP'
                    for i in range(201):
                        if i==30:
                            s.key('W',False)
                            s.key('7',False)
                        s.tick()
                    assert s.event=='TOP' and s.p.monitor.lower_ticks>=8 and s.p.tilt()<6
                else:
                    s.key('7',False)
                    assert s.phase in ('PRELOAD','JUMP')
                if s.course in ('9','J'):
                    for i in range(205):
                        if i == (6 if s.skill else 72):
                            s.key('W',False)
                        s.tick()
                    assert (s.p.monitor.ok and not s.p.monitor.body and s.p.on_top()) if s.skill else s.top_ticks>=25
            m,d,sc,ctx = current
            p = s.p
            d.qpos[:] = p.d.qpos
            mj.mj_forward(m,d)
            camera.apply(s,overview)
            if smoke and key=='G':
                before=cam.azimuth,cam.elevation,cam.distance
                camera.drag=glfw.MOUSE_BUTTON_LEFT,10.,10.
                camera.move(win,132.,50.)
                camera.scroll(win,0,2)
                camera.apply(s,overview)
                after=cam.azimuth,cam.elevation,cam.distance
                assert all(a!=b for a,b in zip(before,after))
                camera.apply(s,overview)
                assert after==(cam.azimuth,cam.elevation,cam.distance)
                camera.drag=glfw.MOUSE_BUTTON_RIGHT,0.,0.
                camera.move(win,23.,-12.)
                target=cam.lookat.copy()
                camera.apply(s,overview)
                assert not np.allclose(target,cam.lookat)
                press(win,glfw.KEY_HOME,0,glfw.PRESS,0)
                camera.apply(s,overview)
                assert before==(cam.azimuth,cam.elevation,cam.distance)
            if fpv:
                cam.type=mj.mjtCamera.mjCAMERA_FIXED
                cam.fixedcamid=m.camera('driver_fpv').id
            else:
                cam.type=mj.mjtCamera.mjCAMERA_FREE
            mj.mjv_updateScene(m,d,opt,None,cam,mj.mjtCatBit.mjCAT_ALL,sc)
            if preview is not None:preview.add_geometry(s,sc)
            sc.flags[mj.mjtRndFlag.mjRND_SHADOW]=int(bool(p.field and high))
            if overview:
                locator(sc,s)
            elif show_gas and not fpv:
                gas_overlay(sc,p)
            rect = mj.MjrRect(0,0,*glfw.get_framebuffer_size(win))
            if rect.width and rect.height:
                mj.mjr_render(rect,sc,ctx)
                info=status(s,show_gas,high,manual=manual)
                if fpv:
                    state='TILT LOCK   R off / recover' if s.guard else ('DESCENT' if getattr(s,'drop_index',-1)>=0 else s.phase)
                    if not s.guard and s.phase=='JUMP':state=s.event
                    info=f'FPV   {state}    {s.op.speed:+.1f} m/s ref    {s.op.height*100:.0f} cm ref'
                    if s.notice_ticks and not s.guard:info+='\n'+s.notice
                if preview is not None:info=preview.status(s,info)
                if ui:
                    ui.draw(s,ctx,rect,preview,info,fpv)
                    glfw.swap_buffers(win)
                    continue
                mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL,mj.mjtGridPos.mjGRID_TOPLEFT,rect,info,'',ctx)
                jump_help='7 Tap / hold to repeat' if manual else '7 Tap / hold x2'
                helptext = (f'1 Flat     0 / 8 / 9 Steps 6 / 10 / 20 cm     {jump_help}     N New seed\n'
                            'W/S Drive   Shift Fast   A/D Steer   Q/E Spin   X/C Height   Z 22 cm   R Power   Space Stop\n'
                            '2-6 Fallen poses   G Springs   Esc Quit\n'
                            'F RMUC 2027   J Red road   T Two steps   V Overview   B First person   H Detail\n'
                            'Mouse: left orbit   right pan   wheel zoom   middle / Home reset')
                if fpv:helptext='B Follow    V Overview    7 Jump    Space Stop    R Power'
                if preview is not None:helptext=preview.help+'\n'+helptext
                mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL,mj.mjtGridPos.mjGRID_BOTTOMLEFT,rect,helptext,'',ctx)
                glfw.swap_buffers(win)
    finally:
        if trace:trace.flush()
        display.cache_clear()
        glfw.destroy_window(win)
        glfw.terminate()
    if smoke:
        if manual:
            print('PASS manual 7 / keypad 7, release, focus loss, power, camera and course changes')
        else:
            print('PASS mouse orbit/pan/zoom/reset, controls, power, standard step and live RMUC road jump')


if __name__ == '__main__':
    import sys
    main('--smoke' in sys.argv, 'T' if '--double' in sys.argv and '--baseline' not in sys.argv else 'F' if '--rmuc' in sys.argv else 'J' if '--road' in sys.argv else '1','--baseline' in sys.argv,'--legacy-jump' in sys.argv,'--v4' in sys.argv,'--fpv' in sys.argv)
