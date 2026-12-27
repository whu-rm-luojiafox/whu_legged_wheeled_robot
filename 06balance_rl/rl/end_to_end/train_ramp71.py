"""V7.1 PPO continuation with flush run-on inclines at 14, 17, 20 degrees."""
import argparse
import copy
import math
from unittest.mock import patch
import xml.etree.ElementTree as ET
import torch
import focus6, rough6
from rough71 import BlockingTask, capture_low
from train_drive6 import train

RUN=.83
ANGLES=(14.,17.,20.)
HEIGHT=[RUN*math.tan(math.radians(a)) for a in ANGLES]


def ramp_xml(world,template,i):
    angle=math.radians(ANGLES[i-5])
    co,si=math.cos(angle),math.sin(angle)
    h=HEIGHT[i-5]
    # R_y(-theta) maps the long upper edge to (0,0)..(RUN,h).
    g=copy.deepcopy(template)
    g.set('name',f'ramp_{i}')
    g.set('quat',f'{math.cos(angle*.5)} 0 {-math.sin(angle*.5)} 0')
    g.set('size',f'{RUN/(2*co)} 1.7 .05')
    g.set('pos',f'{RUN/2+.05*si} {i*5} {h/2-.05*co}')
    world.append(g)
    g=copy.deepcopy(template)
    g.set('name',f'crest_{i}')
    g.set('size',f'3 1.7 .10')
    g.set('pos',f'{RUN+3} {i*5} {h-.10}')
    world.append(g)


def terrain(levels,risers):
    src=rough6.DEFAULT.apply_xml(ET.fromstring(rough6.spring_plant_xml()))
    world=src.find('worldbody')
    box=world.find("geom[@name='step']")
    world.remove(box)
    for i,h in enumerate(levels):
        if not i:continue
        if 5<=i<=7:
            ramp_xml(world,box,i)
            continue
        count=risers if i==rough6.REPEAT else 1
        for j in range(count):
            g=copy.deepcopy(box)
            left=-5. if h<0 else j*.35
            right=0. if h<0 else (j+1)*.35 if j+1<count else 6.
            g.set('name','step' if i==1 else f'lane_{i}_{j}')
            g.set('size',f'{(right-left)/2} 1.7 .10')
            g.set('pos',f'{(left+right)/2} {i*5} {abs(h)*(j+1)-.10}')
            world.append(g)
    return rough6.mj.MjModel.from_xml_string(ET.tostring(src,encoding='unicode'))


class RampTask(BlockingTask):
    def reset(self,ids):
        if self.defer_reset or not len(ids):return
        super().reset(ids)
        self.levels[5:8]=self.levels.new_tensor(HEIGHT)
        lane=self.lane[ids]
        choose=self.hot[ids]&(torch.rand(len(ids),device='cuda')<.47)
        lane=torch.where(choose,torch.randint(5,8,(len(ids),),device='cuda'),lane)
        selected=(lane>=5)&(lane<=7)
        ids=ids[selected]
        lane=lane[selected]
        if len(ids):
            self.lane[ids]=lane
            self.edge[ids]=self.levels[lane]
            self.finish[ids]=RUN
            self.w.data.qpos[ids,1]=lane.float()*5.
            # Give uphill approaches time to recover after a long slowdown.
            self.hot[ids]=False
            self.w.sim.forward()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',default='rough71_b')
    p.add_argument('--iters',type=int,default=40)
    p.add_argument('--seed',type=int,default=714872)
    p.set_defaults(n=256,save=20,curriculum=1,lr=.00026,std=.145,focus=True,
                   clean_landing=True,stairs=False,init='runs/rough71_a/checkpoint_20.pt',
                   blocking_task='rough71.py',low_bank=True,ramp_degrees=ANGLES,
                   ramp_run_m=RUN,ramp_height_m=HEIGHT)
    with patch.object(focus6,'FocusTask',RampTask),patch.object(focus6,'capture',capture_low),\
            patch.object(rough6,'terrain_model',terrain):
        train(p.parse_args())
