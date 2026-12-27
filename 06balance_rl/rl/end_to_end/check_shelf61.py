"""Late handover stress test. A 25 mm rise followed by a 125 mm drop."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import json
import xml.etree.ElementTree as ET
import mujoco as mj
import check_drive6 as base
from drive import ROOT
from explore6 import candidate

def run(job):
    c,path,width=job
    setup=base.setup
    spring=base.arena.spring_model
    edge=c['edge_m']
    def xml(source):
        tree=spring(source)
        world=tree.find('worldbody')
        attrs=world.find("geom[@name='step']").attrib
        ET.SubElement(world,'geom',dict(attrs,name='approach',size='3 1 .05',pos=f'{edge-3} 0 .05'))
        return tree
    class Score(base.Score):
        def __init__(self,p,name):
            super().__init__(p,name)
            self.surfaces.add(p.m.geom('approach').id)
            self.surfaces.add(p.m.geom('lip').id)
            self.target=p.floor_id
    def spring_width(src):
        # Arena compiles a box with a 4 m length from the step parameters.
        tree=xml(src)
        world=tree.find('worldbody')
        step=ET.SubElement(world,'geom',dict(world.find("geom[@name='step']").attrib,name='lip'))
        step.set('size',f'{width/2} 1 .0625')
        step.set('pos',f'{edge+width/2} 0 .0625')
        return tree
    def setup_shelf(c,model):
        with patch.object(base.arena,'spring_model',spring_width):
            s=setup(dict(c,edge_m=12.),model)
        s.p.d.qpos[2]+=.1
        mj.mj_forward(s.p.m,s.p.d)
        assert abs(s.p.m.geom('lip').pos[0]-edge-.5*width)<1.e-5
        assert s.p.m.geom('step').pos[0]>10.
        return s
    with patch.object(base,'setup',setup_shelf),patch.object(base,'Score',Score),patch.dict(base.TERRAIN,{'shelf':12.5}):
        row=base.run((dict(c,edge_m=edge+width),path))
        row['leading_edge_m']=edge
    row['length']=width
    return row

if __name__=='__main__':
    out={}
    jobs=[(dict(name='shelf',ref_cm=22,yaw_deg=0,boost=False,seed=seed,mu=1.,gas_N=100.,edge_m=2.25,wait_ticks=100),width)
          for seed in range(31,36) for width in (.20,.30,.45,.60)]
    with ProcessPoolExecutor(3) as pool:
        for tag in ('6','61'):
            model=candidate(ROOT/f'rl/drive{tag}.json')
            rows=list(pool.map(run,[(c,model,w) for c,w in jobs]))
            out[tag]=dict(summary=base.summary(rows),rows=rows)
            print(tag,out[tag]['summary'],flush=True)
    with (ROOT/'results/shelf61.json').open('x') as f:json.dump(out,f,indent=2)
