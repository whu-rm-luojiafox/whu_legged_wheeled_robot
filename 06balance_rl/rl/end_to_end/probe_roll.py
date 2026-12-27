"""Offline left-right impact matching. No run-time access to terrain."""
from check_manual_replay import *
from landing_feedback import Feedback
from manual_support import Support
def run(i):
 s=configuration(i,selected_manual())[0];s.key('7');s.key('7',False)
 p=s.p;d=p.d
 while s.phase!='JUMP':s.tick()
 initial=p.d.xmat[p.base,7]
 while s.index!=18:s.tick()
 rec=(d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),s.residual.hist.copy(),d.ctrl.copy(),d.time)
 ans=[]
 for gain in (0.,.25,.5,.75,1.,1.25,1.5,1.75,2.,2.5,3.):
  d.qpos[:],d.qvel[:],d.qacc_warmstart[:],s.residual.hist[:],d.ctrl[:],d.time=rec
  p.envelope.update();mj.mj_forward(p.m,d)
  s.phase="JUMP";s.index=18;s.guard=False;s.motion=True;s.driver.clear()
  s.op.turn=s.op.speed=0.;s.op.height=s.op.length=.22
  s.footing.reset();s.support=Support();s.support.airborne=True;s.support.landed=True
  s.since_launch=18;s.tilt_ticks=0
  fun=s.feedback.apply
  def apply(p,t,base,u):
   a=fun(p,t,base,u)
   if 18<=t<24:
    e=np.clip(gain*(d.xmat[p.base,7]-1.15*initial),-.08,.08)
    a+=np.array([e,0,-e,-e,0,e])
   return a
  s.feedback.apply=apply
  peak=0
  for j in range(57):
   s.tick()
   peak=max(p.tilt(),peak)
   if s.footing.impact or peak>40:break
  ans.append(round(peak,1) if not s.footing.impact else -round(peak,1))
  s.feedback.apply=fun
 return (i,round(initial,4)),ans
if __name__=='__main__':
 with ProcessPoolExecutor(max_workers=4) as pool:
  for i,row in pool.map(run,[0,1,6,17,32,43,46,5,7,9,18,25]):print(i,row,flush=True)
