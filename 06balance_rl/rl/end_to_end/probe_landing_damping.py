"""Offline ablation on local impact cases. Negative peaks indicate body contact."""
from check_manual_replay import *
from landing_feedback import Feedback
from manual_support import Support
def run(i):
 s=configuration(i,selected_manual())[0];s.key('7');s.key('7',False)
 p=s.p;d=p.d
 while s.index!=22 or s.phase!='JUMP':s.tick()
 rec=(d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),s.residual.hist.copy(),d.ctrl.copy(),d.time)
 ans=[]
 for c,e,w in [(0,0,0),(-.07,0,0),(.07,0,0),(0,-.07,0),(0,.07,0),(0,0,5),(0,0,-5),(.05,-.06,3),(-.05,-.06,3),(.06,.06,3),(-.06,.06,3)]:
  d.qpos[:],d.qvel[:],d.qacc_warmstart[:],s.residual.hist[:],d.ctrl[:],d.time=rec
  p.envelope.update();mj.mj_forward(p.m,d)
  s.phase="JUMP";s.index=22;s.guard=False;s.motion=True;s.driver.clear()
  s.op.turn=s.op.speed=0.;s.op.height=s.op.length=.22
  s.footing.reset();s.support=Support();s.support.airborne=True;s.support.landed=True
  s.since_launch=22;s.tilt_ticks=0
  fun=s.feedback.apply
  def apply(p,t,base,u):
   a=fun(p,t,base,u)
   if 24<=t<31 and -d.xmat[p.base,6]+.046*d.sensor('chassis_gyro').data[1]>.14:
    a+=np.array([c+e,w,c-e]*2)
   return a
  s.feedback.apply=apply
  peak=0
  for j in range(57):
   s.tick()
   peak=max(p.tilt(),peak)
   if s.footing.impact or peak>40:break
  ans.append(round(peak,1) if not s.footing.impact else -round(peak,1))
  s.feedback.apply=fun
 return i,ans
if __name__=='__main__':
 with ProcessPoolExecutor(max_workers=4) as pool:
  for i,row in pool.map(run,[0,1,6,17,32,43,46,5,7,9,18,25]):print(i,row,flush=True)
