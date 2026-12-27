"""V10 native, simulation-only. Frozen candidate vs V9 weights on identical geometry."""
import argparse
from contextlib import nullcontext
from deck10 import continuous
from hashlib import sha256
import json
import numpy as np
import explore
from drive import ROOT
from explore9 import Preview9
from geometry10 import geometry
from runtime9 import Model,routing
from trace9 import Trace9
from rollers10 import FILE

CONFIG=ROOT/'rl/v10.json'

def checked(reference=False):
    spec=json.loads(CONFIG.read_bytes())
    if spec['centre']!='crown' or spec['righting']!='righting10':
        raise ValueError('Unknown V10 field or recovery configuration')
    if spec['status']!='simulation-only' or spec['allowed_loads'] or spec['geometry']!='guides':
        raise ValueError('Preview has no approved body or roller loads')
    def verify(name):
        ref=spec[name]
        path=(ROOT/ref['path']).resolve()
        if not path.is_relative_to(ROOT) or sha256(path.read_bytes()).hexdigest()!=ref['sha256']:
            raise ValueError('Changed V10 file: '+name)
        return path
    if verify('rollers')!=FILE:raise ValueError('Roller configuration mismatch')
    model=Model(verify('reference' if reference else 'drive'),verify('climb'),verify('curb'))
    if routing(model.drive)!='landing62':raise ValueError('Unknown drive contract')
    return model

class Preview10(Preview9):
    title='V10 | MuJoCo | Simulation only'
    def __init__(self,reference=False,variant='guides'):
        self.variant=variant
        super().__init__(reference,checked(reference))

    def switch(self):
        self.compare=not self.compare
        self.config=checked(self.compare)
        self.trial=self.config.drive

    def controller(self,course,seed,*,use_drive=True):
        with geometry(self.variant), (continuous() if self.variant=='guides' else nullcontext()):
            s=super().controller(course,seed,use_drive=use_drive)
        assert s.p.m.nq==(29 if self.variant=='guides' else 21)
        s.version='experimental10'
        if self.variant=='guides':
            from righting10 import attach
            attach(s)
        s.trace9_models.update(geometry=self.variant,guide_spec='rl/rollers10.json' if self.variant=='guides' else '')
        if self.variant=='guides':
            s.trace9_models.update(ccd_tol=float(s.p.m.opt.ccd_tolerance),
                                   ccd_iterations=int(s.p.m.opt.ccd_iterations),
                                   centre='crown' if any(s.p.m.geom(i).name.endswith('_crown') for i in s.footing.surfaces) else '')
        # Separate guide and chassis contacts over the entire run, including brief bursts.
        s.load10={k:[0.,0.] for k in ('guide','body')}
        previous=s.tick
        def tick():
            out=previous()
            if not s.trace9.pairs:return out
            active={}
            for pair in s.trace9.pairs.values():
                key='guide' if pair['geom'].startswith('roller_') else 'body'
                active.setdefault(key,set()).update(i for i,f in enumerate(pair['normal_n']) if f>0.)
                s.load10[key][1]=max(s.load10[key][1],pair['peak_n'])
            for k,substeps in active.items():
                s.load10[k][0]+=1000*len(substeps)*s.trace9.dt
            return out
        s.tick=tick
        return s

    def trace(self):
        run='reference9' if self.compare else 'candidate'
        return Trace9(ROOT/'results'/'preview10'/self.variant/run)

    def operator_panel(self,s,lines):
        _,label,hint,enabled,visible=super().operator_panel(s,lines)
        tag=('V9 对照' if self.compare else 'V10')+(' · 八导轮' if self.variant=='guides' else ' · 无导轮')
        guide,body=s.load10['guide'],s.load10['body']
        if guide[0] or body[0]:
            visible.append(f'Run total   Rollers {guide[0]:.1f} ms, {guide[1]:.0f} N   |   Body {body[0]:.1f} ms, {body[1]:.0f} N')
        return tag,label,hint,enabled,visible

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--course',type=str.upper,default='=',choices=[*Preview10.steps,*'012345689FJT'])
    p.add_argument('--fpv',action='store_true')
    p.add_argument('--smoke',action='store_true')
    p.add_argument('--v9',action='store_true')
    p.add_argument('--split',action='store_true',help='Remove only the eight passive rollers for comparison')
    opt=p.parse_args()
    preview=Preview10(opt.v9,'split' if opt.split else 'guides')
    with geometry(preview.variant):
        explore.main(opt.smoke,opt.course,fpv=opt.fpv,preview=preview)
