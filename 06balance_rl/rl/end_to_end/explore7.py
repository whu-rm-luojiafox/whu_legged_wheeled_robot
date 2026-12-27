"""Isolated V7 manual controls with same-seed V6.2 comparison."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
import explore
from drive import ROOT
from explore6 import STAIRS, stair_arena
from explore62 import Preview62, Trace62
from manual_v5 import Arena5
from manual7 import ManualV7
from drive6_runtime import trial_drive
from rearm7 import rearm


class Trace7(Trace62):
    def frame(self,s):
        super().frame(s)
        a=getattr(s,'stroke',None)
        self.rows[-1]['v7']=dict(stroke_tick=a.k if a else None,
            prefix=a.prefix if a else None,correction=a.trace if a else None,
            pitch_trim=a.pitch_trim if a else None,
            early_handoff=bool(a and a.early),
            wait=getattr(s,'wait7',''),burst=getattr(s.support,'from_burst',False),
            delay_ticks=getattr(s,'landing7_wait',0),descent=bool(getattr(s,'descent7_active',False)),
            rearm=getattr(s,'rearm7_tag',None))


def checked():
    spec=json.loads((ROOT/'rl/v7.json').read_bytes())
    if spec.get('status')!='simulation-only':raise ValueError('V7 is a simulation only')
    for name,digest in spec['sha256'].items():
        f=(ROOT/name).resolve()
        if not f.is_relative_to(ROOT) or sha256(f.read_bytes()).hexdigest()!=digest:
            raise ValueError(f'Version mismatch in {name}')
    return ROOT/spec['actor'],spec['gain']


class Preview7(Preview62):
    title='V7 | manual takeoff | simulation only'

    def __init__(self,reference=False,experiment=None):
        super().__init__(False)
        self.reference=self.trial
        self.h5=reference
        self.baseline=Preview62()
        self.actor,self.gain=checked() if experiment is None else experiment
        self.help=self.help.replace('V6.2 / V6.1','V7 / V6.2')

    def controller(self,course,seed,*,use_drive=True):
        if self.h5:return self.baseline.controller(course,seed,use_drive=use_drive)
        cls=ManualV7
        edge=None
        if course in self.steps:
            height=self.steps[course]
            edge=2.25-(4. if height<0. else 0.)
            class Step7(ManualV7):
                @staticmethod
                def arena_type(_height,*args,**kwargs):
                    if course in STAIRS:
                        return stair_arena(STAIRS[course],height,*args,**kwargs)
                    p=Arena5(abs(height),*args,**kwargs)
                    if height<0.:p.m.key_qpos[0,2]+=abs(height)
                    return p
            cls=Step7
        s=cls(course,seed,edge=edge,use_drive=use_drive)
        if course in STAIRS:
            s.footing.surfaces.update(s.p.m.geom(f'riser{i}').id for i in range(1,STAIRS[course]))
        if s.driver is not None:
            s.driver=trial_drive(s,self.model)
            s.driver.rearm=rearm
        s.version='preview7'
        s.preview_seed=seed
        s.model7,s.gain7=self.actor,self.gain
        return s

    def trace(self):
        folder=ROOT/'results/preview7'/('ref62' if self.h5 else 'v7_'+sha256(self.actor.read_bytes()).hexdigest()[:12])
        folder.mkdir(exist_ok=True,parents=True)
        return Trace7(folder)

    def status(self,s,info):
        text=self.baseline.status(s,info)
        if self.h5:return text.replace('V6.2 trial','V6.2 reference')
        text=text.replace('V6.2 trial','V7').replace('adjusting leg height','waiting for '+(s.wait7 or 'posture'))
        if s.phase=='JUMP' and s.stroke is not None and s.stroke.k<len(s.stroke.path):
            label='Tuck' if s.stroke.k<=s.stroke.prefix else 'Push'
            text=text.replace('Crouch / takeoff','V7 '+label)
        if s.phase=='DRIVE' and s.driver and not s.guard and not s.cooldown:
            if abs(s.op.height-.22)>=.002:
                text=text.replace('Will prepare','Adaptive takeoff')
        if s.jump_time is not None:
            text=text.replace('7 to lift','7 to 5 mm rise')
        if getattr(s,'landing7_wait',0):
            text+=f'   |   cushion {20*s.landing7_wait} ms'
        if getattr(s,'descent7_active',False):text+='   |   V7 descent'
        return text


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--course',type=str.upper,default='F',choices=[*Preview7.steps,*'012345689FJT'])
    cli.add_argument('--v62',action='store_true')
    cli.add_argument('--fpv',action='store_true')
    cli.add_argument('--smoke',action='store_true')
    args=cli.parse_args()
    preview=Preview7(args.v62)
    print('Simulation only. V7 takeoff:',preview.actor.relative_to(ROOT),flush=True)
    explore.main(args.smoke,args.course,fpv=args.fpv,preview=preview)
